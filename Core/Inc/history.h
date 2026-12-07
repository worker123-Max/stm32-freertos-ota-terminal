#ifndef __HISTORY_H__
#define __HISTORY_H__

#include <stdint.h>

/* =====================================================================
 * history.h —— 掉电不丢的历史数据（W25Q64 + RAM 双份）
 * ---------------------------------------------------------------------
 *
 * 【为什么要两份】
 *   RAM 环形缓冲：50 条，给 OLED 看、给补发用，读起来是纯内存操作
 *   Flash 日志  ：256 条（两个 4KB 扇区），掉电后能恢复出来
 *
 *   平时两条腿走路：Push 一次，RAM 和 Flash 各写一份。
 *   Flash 不在（没接线/没插模块）也不影响功能，只是不能掉电保存。
 *
 * 【为什么不能"原地改一条"】
 *   NOR Flash 只能把 1 写成 0，想把 0 改回 1 必须整扇区擦除（4KB）。
 *   如果按"50 条环形数组"原地覆盖，写满一圈之后**每来一条新数据就要
 *   擦一次 4KB**。5 秒一条 → 一天擦 1.7 万次 → 10 万次寿命的芯片
 *   6 天就废了。
 *
 *   所以这里是"顺序追加"：一个扇区从第 0 条一直写到第 127 条，
 *   写满之后才换到另一个扇区、把它整个擦掉重新写。
 *   5 秒一条 → 256 条 = 21 分钟才擦一次 → 一天 68 次
 *   → 10 万次寿命可以撑 **4 年**。
 *
 * 【为什么每条带 seq 和 crc】
 *   seq：判断哪条更新、哪条已经发过（补发靠它去重）
 *   crc：Flash 断电时可能只写了一半，读出来是乱码，靠校验丢掉
 * ===================================================================== */

#define HIST_KEEP          50      /* RAM 里保留多少条（OLED 能翻到的条数） */
#define HIST_PER_SECTOR    128     /* 每个 4KB 扇区能放 128 条 × 32 字节 */
#define HIST_SECTOR_SIZE   4096UL
#define HIST_SECTOR_CNT    2       /* 只用前两个扇区（A:0x0000, B:0x1000） */

/* 一条记录在 RAM 里的样子：20 字节 × 50 = 1000 字节 */
typedef struct {
    uint32_t seq;        /* 递增序号，跨重启连续（从 Flash 里恢复） */
    uint32_t ts;         /* 采样时刻的 Unix 秒（UTC） */
    int16_t  temp;       /* 温度 ×100 */
    int16_t  humi;       /* 湿度 ×100 */
    int16_t  pitch;      /* 俯仰 ×100 */
    int16_t  roll;       /* 横滚 ×100 */
    uint8_t  flag;       /* bit0=温湿度有效  bit1=角度有效 */
} HistItem;

#define HIST_F_TH    0x01
#define HIST_F_MPU   0x02
/* v48：这条是"断网期间采集"的（当时采集周期已降到 10 秒）。
 *
 * 为什么要存这个标志，而不是让看板靠 ts 间隔去猜：
 *   ① 短断网（几秒就恢复）可能一条 10 秒间隔都采不到，靠间隔看不出来；
 *   ② 靠间隔推断只能知道"从哪条起变成 10 秒"，而那已经是"检测到断网"
 *      之后好几秒了，不如直接标出来干净；
 *   ③ RTC 校时会让 ts 跳一下，靠间隔算会误判，标志位不受影响。
 *
 * 一个字节本来就在（flag 是 uint8_t），加这个 bit 不占额外存储，
 * 也不改 Flash 布局 —— 旧数据这个位是 0，读出来就是"在线采集"，天然兼容。 */
#define HIST_F_OFFLINE 0x04

/* 上电调一次：读 JEDEC ID → 扫两个扇区 → 把最后 50 条搬回 RAM。
 * 全程只读，不会破坏已有数据（除了"两个扇区都满了要换扇区"那种情况）。 */
void Hist_Init(void);

/* 1 = W25Q64 找到了且在正常工作；0 = 没接/接线错，此时只有 RAM 生效 */
uint8_t Hist_Ok(void);

/* v38：最后一次读到的 JEDEC ID（诊断用）。
 * 0xEF4017=W25Q64 正常，0xFFFFFF=没响应，0x000000=MISO 被拉低。 */
uint32_t Hist_LastId(void);

/* v39：Flash 诊断三件套（只在"一条记录都没有"时显示，用来定位硬件/软件） */
uint16_t Hist_TryCount(void);            /* 写尝试次数 */
uint32_t Hist_RawWord(uint32_t addr);    /* 裸读 4 字节，不校验 */
uint8_t  Hist_SelfTest(void);            /* 擦+写+读回自检，0=通过 */
uint8_t  Hist_ScanValid(void);           /* v40：上电全扫到几条有效记录 */
uint8_t  Hist_Repaired(void);            /* v40：开机有没有擦过坏扇区 */

/* 追加一条。ts 传 0 表示"时间不可知"（还没校时）。
 *
 * v28：这个函数在独立的 Hist 任务里跑（优先级最低），
 * 擦扇区卡 400ms 只卡它自己，屏幕和联网照常。
 * 但擦除期间 CPU 取不到指令（代码在 Flash 里），串口中断也进不来，
 * 所以函数内部仍然保留"ESP 正在收发就先不写 Flash"的判断。 */
void Hist_Push(uint32_t ts, int16_t temp, int16_t humi,
               int16_t pitch, int16_t roll, uint8_t flag);

/* 当前 RAM 里有多少条（0 ~ 50） */
uint8_t Hist_Count(void);

/* 取第 idx 条，idx=0 是最老的。
 * v28：改成"拷一份出来"而不是返回指针。
 *   理由：写历史和看历史现在跑在两个不同的任务里（Hist 任务写、UI/ESP 任务读），
 *   返回指针的话，调用方读那 20 个字节的过程中，这条可能刚好被新数据覆盖，
 *   读到的就是"前半条旧的 + 后半条新的"。拷一份只需要 20 字节，代价可以忽略。
 * 返回 1=取到了，0=越界。 */
uint8_t Hist_Get(uint8_t idx, HistItem *out);

/* 最老/最新一条的 seq。空的时候都返回 0。 */
uint32_t Hist_OldestSeq(void);
uint32_t Hist_LatestSeq(void);

/* 按 seq 精确查找（补发时用），同样拷一份出来。
 * 返回 1=找到，0=没这条（已经被环形缓冲挤掉了）。 */
uint8_t Hist_FindCopy(uint32_t seq, HistItem *out);

/* flash 写失败的次数（诊断用，正常应该一直是 0） */
uint16_t Hist_ErrCount(void);

#endif /* __HISTORY_H__ */
