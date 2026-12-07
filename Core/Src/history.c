/*
 * =====================================================================
 * history.c —— 掉电不丢的历史数据
 * =====================================================================
 *
 * 存储布局（只占 W25Q64 最前面 8KB，剩下的 8MB 完全没动）：
 *
 *   0x000000 ~ 0x000FFF   扇区 A，128 条 × 32 字节
 *   0x001000 ~ 0x001FFF   扇区 B，128 条 × 32 字节
 *
 * 写入是"顺序追加"，不是环形覆盖：
 *   A 从第 0 条写到第 127 条 → 写满 → 擦 B → 在 B 里从 0 开始写
 *   → B 写满 → 擦 A → 回 A 从 0 开始
 *
 * 这样每个扇区被擦的间隔是"256 条 × 5 秒 = 21 分钟"，
 * 一天 68 次，10 万次寿命能用 4 年。
 * 如果是 50 条原地环形覆盖，5 秒一条 = 一天 1.7 万次擦除，
 * 同样的芯片 6 天就报废了 —— 这是必须避开的大坑。
 * =====================================================================
 */
#include "history.h"
#include "clock.h"
#include "esp8266_mqtt.h"
#include "ota.h"           /* v50：OTA 下载期间要停掉 Flash 写入 */
#include "driver_spiflash_w25q64.h"
#include "FreeRTOS.h"      /* v28：要用临界区保护 RAM 环形缓冲 */
#include "stm32f1xx_hal.h" /* v36：HAL_Delay（等待 W25Q64 上电就绪） */
#include "task.h"
#include <string.h>

/* 记录头标记。用 "HSN1" 的 ASCII，方便拿十六进制工具看的时候认出来
 * （0x48 0x53 0x4E 0x31 → 内存里就是 "HSN1" 四个字符） */
#define HIST_MAGIC   0x314E5348UL

/* Flash 里一条记录：固定 32 字节。
 * 为什么凑 32：4096 / 32 = 128，整除，算地址不用除法。
 * rsv 那 7 个字节是留给以后加字段的（加温度补偿、电池电压之类），
 * 现在填 0，读的时候不管它。 */
typedef struct {
    uint32_t magic;      /* 0  */
    uint32_t seq;        /* 4  */
    uint32_t ts;         /* 8  */
    int16_t  temp;       /* 12 */
    int16_t  humi;       /* 14 */
    int16_t  pitch;      /* 16 */
    int16_t  roll;       /* 18 */
    uint8_t  flag;       /* 20 */
    uint8_t  rsv[7];     /* 21 */
    uint32_t crc;        /* 28 */
} HistRec;               /* 32 */

/* 结构体大小必须是 32，多一个字节整个地址算法就全错。
 * 编译期检查：如果哪天有人往结构体里加字段忘了改，
 * 这一行会直接报错，而不是到板子上才发现数据全乱。 */
typedef char HistRec_SizeCheck[(sizeof(HistRec) == 32) ? 1 : -1];

/* ---------------- 内部状态 ---------------- */

static HistItem s_ring[HIST_KEEP];   /* 最近 50 条（1000 字节） */
static uint8_t  s_cnt  = 0;          /* 现在有几条 */
static uint8_t  s_head = 0;          /* 最老那条在数组里的下标 */
static uint32_t s_seq  = 0;          /* 最新一条的 seq（跨重启连续） */

static uint8_t  s_ok        = 0;     /* 1 = Flash 可用 */
static uint8_t  s_wr_sector = 0;     /* 正在写哪个扇区 */
static uint8_t  s_wr_idx    = 0;     /* 这个扇区写到第几条了 */
static uint16_t s_err       = 0;     /* 写失败计数 */
static uint32_t s_last_id   = 0;     /* v38：最后一次读到的 JEDEC ID（诊断用） */
static uint16_t s_try       = 0;     /* v39：Hist_Push 真正去写 Flash 的次数 */
static uint8_t  s_scan_valid = 0;    /* v40：上电全扫一共找到多少条有效记录 */
static uint8_t  s_repaired   = 0;    /* v40：1=开机擦过坏扇区（残骸修复） */

/* FNV-1a 校验：代码只有 4 行，比 CRC32 省几百字节查表，
 * 检错能力对付"半条记录 / 全 FF / 全 00"这些情况完全够。 */
static uint32_t Fnv(const uint8_t *p, uint32_t n)
{
    uint32_t h = 2166136261UL;
    while (n--) {
        h ^= *p++;
        h *= 16777619UL;
    }
    return h;
}

/* 往 RAM 环形缓冲里塞一条（满了就顶掉最老的）
 *
 * v28：这段要进临界区。
 *   写的人：Hist 任务（每 5 秒一次）
 *   读的人：UI 任务（翻历史页）、ESP 任务（补发时按 seq 查）
 * 三方同时碰同一块内存，不加保护就会出现"读到半新半旧的一条"。
 * 临界区里只是拷 20 字节，1 微秒就出来了，比互斥量还快 ——
 * 这种"极短的纯内存操作"用临界区比用互斥量合适得多
 * （互斥量还要考虑优先级反转、持锁期间不能阻塞等等）。 */
static void RingPush(const HistItem *it)
{
    taskENTER_CRITICAL();
    if (s_cnt < HIST_KEEP) {
        s_ring[(uint8_t)((s_head + s_cnt) % HIST_KEEP)] = *it;
        s_cnt++;
    } else {
        s_ring[s_head] = *it;
        s_head = (uint8_t)((s_head + 1) % HIST_KEEP);
    }
    taskEXIT_CRITICAL();
}

/* 读一条并校验。返回 1=有效 */
static uint8_t ReadRec(uint8_t sector, uint8_t idx, HistRec *r)
{
    uint32_t addr = (uint32_t)sector * HIST_SECTOR_SIZE
                    + (uint32_t)idx * sizeof(HistRec);

    if (W25Q64_Read(addr, (uint8_t *)r, sizeof(HistRec)) != (int)sizeof(HistRec))
        return 0;
    if (r->magic != HIST_MAGIC)
        return 0;
    if (Fnv((uint8_t *)r, sizeof(HistRec) - 4) != r->crc)
        return 0;
    return 1;
}

/* 扫一个扇区：**整扇区 128 格全部扫一遍**，坏格跳过，不中断。
 *
 * v40：这里原来是"遇到第一条无效就 break"，埋了个致命的坑 ——
 *   只要第 0 格是坏的（比如写到一半断电，只写进了 magic 的第一个字节
 *   0x48，后面全是 00），整个扇区就被判成"空的"：
 *     · 后面 100 多条好数据一条都读不出来  → L 显示 0
 *     · 写指针每次上电都从 0 开始 → 又去写那个坏格 → 永远出不来
 *   你屏幕上 RAW:00000048 就是这半条残骸的原样（0x48 是 "HSN1" 的 'H'）。
 *
 * 现在全扫一遍，128 格 × 32 字节 = 4KB，SPI 9MHz 下约 4ms，开机一次无所谓。
 *
 * 输出：*cnt      = 有效条数
 *       *last_seq = 有效记录里最大的 seq
 *       *last_idx = 最后一条有效记录的下标（写指针接着它往后走）
 */
static void ScanSector(uint8_t sector, uint8_t *cnt, uint32_t *last_seq,
                       uint8_t *last_idx)
{
    HistRec r;

    *cnt      = 0;
    *last_seq = 0;
    *last_idx = 0;

    for (uint8_t i = 0; i < HIST_PER_SECTOR; i++) {
        if (!ReadRec(sector, i, &r)) continue;      /* 坏格跳过，不中断 */
        (*cnt)++;
        *last_seq = r.seq;
        *last_idx = i;
    }
}

/* =====================================================================
 * 初始化
 * ===================================================================== */
void Hist_Init(void)
{
    uint8_t  cntA, cntB, idxA, idxB, wridx;
    uint32_t seqA, seqB;
    uint32_t id;
    uint8_t  wr;

    s_cnt = 0; s_head = 0; s_seq = 0;
    s_wr_sector = 0; s_wr_idx = 0;
    s_err = 0;
    s_ok  = 0;
    s_scan_valid = 0;
    s_repaired   = 0;

    /* 第一步：确认芯片在不在。
     * W25Q64 的 JEDEC ID 是 0xEF4017（EF=Winbond, 4017=8MB）。
     * 读不到就当作"没插模块"，后面所有 Flash 操作全部跳过，
     * RAM 环形照常工作 —— 屏幕、补发、看历史都不受影响，只是不能掉电保存。 */
    /* v38：读 ID 失败要重试，而且每次重试前重新"叫醒"一次芯片。
     *
     * 判据：JEDEC ID 高 8 位。W25Q64 是 0xEF（Winbond）。
     *   0x00EF4017 = 正常
     *   0x00FFFFFF = MISO 一直是高：芯片没供电 / CS 没拉低 / 模块没接
     *   0x00000000 = MISO 一直是低：接线短路 / CS 一直选中
     * 这个值会显示在第 6 页，排线的时候不用再猜。
     *
     * 为什么重试 10 次 × 50ms：
     *   模块的 3.3V 若是从板子 LDO 取的，上电沿可能很慢（尤其带大电容），
     *   10ms 内没就绪很正常。总共 500ms 的上限对开机速度几乎没影响，
     *   但能把"整轮历史全丢"挡在门外。
     */
    id = W25Q64_ReadID();
    for (uint8_t k = 0; k < 10 && (id >> 16) != 0xEF; k++) {
        HAL_Delay(50);
        W25Q64_Init();               /* 重新发 0xAB 唤醒并等就绪 */
        id = W25Q64_ReadID();
    }
    s_last_id = id;

    if ((id >> 16) != 0xEF) return;
    s_ok = 1;

    ScanSector(0, &cntA, &seqA, &idxA);
    ScanSector(1, &cntB, &seqB, &idxB);
    s_scan_valid = (uint8_t)(cntA + cntB);

    /* 第二步半（v40 新增）：一个有效记录都没有，但 Flash 又明显不是空白
     * ——说明以前"写到一半断电"，把扇区写成了残骸（半条记录 + 一堆 00）。
     *
     * 这种扇区永远扫不出东西：ReadRec 校验不过，写指针又从 0 开始，
     * 下一轮又往同一格写（Flash 只能 1→0，写两次就是一团糊），
     * 于是这块 Flash 就彻底废了，而且从现象上看是"ID 正常、历史永远 0"。
     *
     * 判据：第一个字节不是 0xFF。擦干净后的 Flash 一定是 0xFF；
     *       只要不是 0xFF，就说明有东西写过（或者擦除被打断留下的 00）。
     * 处理：两个扇区一起擦，等于把这块地重新分给数据区，从 seq=0 重来。
     *       反正本来就一条有效记录都读不出来，擦掉不会有任何损失。
     */
    if (cntA == 0 && cntB == 0) {
        uint8_t probe[4];
        uint8_t dirty = 0;

        if (W25Q64_Read(0, probe, 4) == 4 && probe[0] != 0xFF) dirty = 1;
        if (W25Q64_Read(HIST_SECTOR_SIZE, probe, 4) == 4 && probe[0] != 0xFF) dirty = 1;

        if (dirty) {
            W25Q64_SectorErase(0);
            W25Q64_SectorErase(1);
            s_repaired = 1;
            seqA = seqB = 0;
            idxA = idxB = 0;
        }
    }

    /* 第三步：判断哪个扇区是"当前正在写"的。
     *   - 两边都空       → 从 A 从头开始
     *   - 只有一边有数据 → 就是那边，接在最后一条有效记录后面
     *   - 两边都有       → seq 大的那边（后写的）
     * 注意写指针用的是 last_idx + 1，不是 cnt：
     *   中间有坏格时 cnt 会比 idx 小，用 cnt 会去覆盖已有的好记录。
     */
    if (cntA == 0 && cntB == 0) {
        wr = 0; wridx = 0;
    } else if (cntB == 0) {
        wr = 0; wridx = (uint8_t)(idxA + 1);
    } else if (cntA == 0) {
        wr = 1; wridx = (uint8_t)(idxB + 1);
    } else if (seqA >= seqB) {
        wr = 0; wridx = (uint8_t)(idxA + 1);
    } else {
        wr = 1; wridx = (uint8_t)(idxB + 1);
    }

    s_seq = (seqA > seqB) ? seqA : seqB;

    if (wridx >= HIST_PER_SECTOR) {
        /* 这个扇区写满了：换到另一个，先擦干净 */
        s_wr_sector = (uint8_t)(wr ^ 1);
        W25Q64_SectorErase(s_wr_sector);
        s_wr_idx = 0;
    } else {
        s_wr_sector = wr;
        s_wr_idx    = wridx;
    }

    /* 第三步：把最后 50 条搬回 RAM。
     * 数据可能横跨两个扇区（刚换过扇区时），所以按 seq 从小到大读：
     * 老的扇区先读，新的扇区后读，读完取末尾 50 条。 */
    {
        uint8_t  old_sec, new_sec;
        uint16_t total, skip, idx;
        HistRec  r;
        HistItem it;

        if (seqA <= seqB) {
            old_sec = 0; new_sec = 1;
        } else {
            old_sec = 1; new_sec = 0;
        }

        total = (uint16_t)cntA + (uint16_t)cntB;
        skip  = (total > HIST_KEEP) ? (uint16_t)(total - HIST_KEEP) : 0;
        idx   = 0;

        /* v40：每格都试一次，有效的才 push。
         * 老代码是"从 0 数到 n"，中间有坏格就会漏读后面所有记录。 */
        for (uint8_t pass = 0; pass < 2; pass++) {
            uint8_t sec = pass ? new_sec : old_sec;

            for (uint8_t i = 0; i < HIST_PER_SECTOR; i++) {
                if (!ReadRec(sec, i, &r)) continue;
                if (idx >= skip) {
                    it.seq   = r.seq;
                    it.ts    = r.ts;
                    it.temp  = r.temp;
                    it.humi  = r.humi;
                    it.pitch = r.pitch;
                    it.roll  = r.roll;
                    it.flag  = r.flag;
                    RingPush(&it);
                }
                idx++;
            }
        }
    }
}

uint8_t Hist_Ok(void)
{
    return s_ok;
}

/* v38：最后一次读到的 JEDEC ID。
 * 屏幕拿它区分"芯片没接"(0xFFFFFF)、"MISO 被拉低"(0x000000)、
 * "正常"(0xEF4017)，比只看 OK/NO 有用得多。 */
uint32_t Hist_LastId(void)
{
    return s_last_id;
}

uint16_t Hist_ErrCount(void)
{
    return s_err;
}

/* ===================== v39：Flash 诊断三件套 =====================
 * 目的：把"到底是没写、写失败、还是写了读不回"这三件事分开，
 *       不用再靠猜。只在 n==0（一条都没有）时显示。
 * ============================================================== */

/* ① 写尝试次数：只要 Task_Hist 走到 Hist_Push 并且 s_ok=1 就 +1。
 *    = 0 说明压根没调用 Hist_Push（传感器两路都失败了，或任务没跑）；
 *    > 0 而 Flash 里没有记录，说明写了但没成功。 */
uint16_t Hist_TryCount(void)
{
    return s_try;
}

/* ①b 上电全扫找到的有效记录条数。
 *    V=0 而 L 也是 0 → Flash 里确实没有能用的记录（此时已自动擦干净重来）
 *    V>0 而 L 是 0   → 扫描/搬 RAM 那段还有问题，告诉我 */
uint8_t Hist_ScanValid(void)
{
    return s_scan_valid;
}

/* ①c 开机有没有做过"残骸修复"（擦掉写坏的扇区）。1=擦过 */
uint8_t Hist_Repaired(void)
{
    return s_repaired;
}

/* ② 直接读 4 个字节，不做任何校验。
 *    地址 0 应该是记录头 "HSN1"（小端 0x314E5348）。
 *    读到 FFFFFFFF = 这块地从来没被写过；
 *    读到 314E5348 = 写进去了（那就是读取/校验那边的问题）。 */
uint32_t Hist_RawWord(uint32_t addr)
{
    uint8_t b[4];

    if (!s_ok) return 0xAABBCCDDUL;
    if (W25Q64_Read(addr, b, 4) != 4) return 0xDEADBEEFUL;

    return (uint32_t)b[0]
         | ((uint32_t)b[1] << 8)
         | ((uint32_t)b[2] << 16)
         | ((uint32_t)b[3] << 24);
}

/* ③ 实写实读自检：在扇区 2（0x2000）擦一块、写一条、再读回来比对。
 *    这块区域数据区永远不用（只写扇区 0 和 1），所以可以随便折腾。
 *
 *    返回 0 = 一切正常（说明 Flash 能擦、能写、能读、校验也对）
 *         1 = 擦除失败
 *         2 = 写返回错误
 *         3 = 读返回错误
 *         4 = 读回的 magic 不对（写没生效，多半是写保护）
 *         5 = 读回的 seq 不对（数据错位 / 页边界问题）
 *         6 = 读回的 CRC 不对
 *         9 = Flash 没就绪（ID 都没读到）
 *
 *    判读：
 *      0   → 硬件没问题，问题在 Hist_Push 或调用链上
 *      4   → WP# 被拉低 + 状态寄存器被保护，或者芯片是假的
 *      1/2 → 供电不足（写/擦电流比读大得多，USB 供电不足很常见）
 */
uint8_t Hist_SelfTest(void)
{
    static HistRec t;
    HistRec rb;
    const uint32_t addr = 2UL * HIST_SECTOR_SIZE;

    if (!s_ok) return 9;

    if (W25Q64_SectorErase(2) != (int)HIST_SECTOR_SIZE) return 1;

    memset(&t, 0, sizeof t);
    t.magic = 0x54534554UL;         /* 小端读出来是 "TEST" */
    t.seq   = 0xA5A5UL;
    t.ts    = 0x00BC614EUL;
    t.crc   = Fnv((uint8_t *)&t, sizeof(HistRec) - 4);

    if (W25Q64_Write(addr, (uint8_t *)&t, sizeof(HistRec)) != (int)sizeof(HistRec))
        return 2;

    if (W25Q64_Read(addr, (uint8_t *)&rb, sizeof(HistRec)) != (int)sizeof(HistRec))
        return 3;

    if (rb.magic != 0x54534554UL) return 4;
    if (rb.seq   != 0xA5A5UL)     return 5;
    if (Fnv((uint8_t *)&rb, sizeof(HistRec) - 4) != rb.crc) return 6;

    return 0;
}

/* =====================================================================
 * 追加一条
 * ===================================================================== */
void Hist_Push(uint32_t ts, int16_t temp, int16_t humi,
               int16_t pitch, int16_t roll, uint8_t flag)
{
    static HistRec r;          /* 放 BSS，不占栈 */
    HistItem it;

    it.seq   = ++s_seq;
    it.ts    = ts;
    it.temp  = temp;
    it.humi  = humi;
    it.pitch = pitch;
    it.roll  = roll;
    it.flag  = flag;

    RingPush(&it);             /* RAM 那一份永远写，不受任何条件影响 */

    if (!s_ok) return;         /* 没有 Flash，到此为止 */

    /* v50：OTA 下载期间一个字都不许写 Flash。
     *
     * 为什么：SPI1 + W25Q64 驱动是"一条命令一占到底"的（拉片选 →
     * 发命令 → 发数据 → 放片选）。Task_ESP 优先级 4，Task_Hist 是 1，
     * 如果 Hist 正卡在事务中间被 ESP 抢占，ESP 那边又发起擦除，
     * 两边的片选和命令字节会串在一起 —— 结果是历史数据和固件镜像
     * 一起写坏，而且事后完全查不出原因。
     *
     * 下载期间丢的这几条只留在 RAM 里，反正升级完要重启，
     * 重启后本来也补不上，所以直接跳过最省事。 */
    if (Ota_Active()) return;

    if (s_try < 65535) s_try++;   /* v39：记下"确实尝试写了" */

    /* ★ v37 修正：原来这里有一句
     *       if (ESP8266_MQTT_Busy()) return;
     *   本意是"别在跟 ESP 收发时碰 Flash，免得擦除把串口数据丢了"。
     *
     *   但断网时 ESP 一直在重连，状态机长期停在 CIPSTART / WAIT_ACK，
     *   Busy() 几乎恒为 1 —— 于是断网期间的每一条都被丢掉，
     *   只留在 RAM 里，一关机全没。这就是"关机前的数据补不上云"的真凶。
     *
     *   现在按代价分开，不再一刀切：
     *
     *   写一条 32 字节 → 页编程 0.7~3ms。串口 115200 下 3ms 只进 34 字节，
     *                    USART1 环形缓冲有 512 字节，根本溢不出来。
     *                    所以**不等，直接写**，断网期间照样入库。
     *
     *   擦一个扇区     → 45~400ms。这段时间 CPU 取不到指令（代码本身在
     *                    Flash 里），中断进不来，串口必丢字节。
     *                    所以只在擦除前等一等。
     */
    if (s_wr_idx >= HIST_PER_SECTOR) {
        uint8_t other = (uint8_t)(s_wr_sector ^ 1);
        uint8_t k;

        /* 擦除前尽量等 ESP 空闲，最多 1.5 秒。
         * 等不到也照擦 —— 数据不能因为"ESP 正好在重连"就永远存不进去。
         * 擦除期间丢掉的几个串口字节只会让状态机超时重连一次，
         * 已经存下的记录一条都不会坏。
         * 代价：每 128 条（50 秒一条 ≈ 1.8 小时）才擦一次，可以接受。 */
        for (k = 0; k < 15 && ESP8266_MQTT_Busy(); k++)
            vTaskDelay(pdMS_TO_TICKS(100));

        W25Q64_SectorErase(other);
        s_wr_sector = other;
        s_wr_idx    = 0;
    }

    memset(&r, 0, sizeof r);
    r.magic = HIST_MAGIC;
    r.seq   = it.seq;
    r.ts    = it.ts;
    r.temp  = it.temp;
    r.humi  = it.humi;
    r.pitch = it.pitch;
    r.roll  = it.roll;
    r.flag  = it.flag;
    r.crc   = Fnv((uint8_t *)&r, sizeof(HistRec) - 4);

    {
        uint32_t addr = (uint32_t)s_wr_sector * HIST_SECTOR_SIZE
                        + (uint32_t)s_wr_idx * sizeof(HistRec);

        if (W25Q64_Write(addr, (uint8_t *)&r, sizeof(HistRec)) != (int)sizeof(HistRec)) {
            if (s_err < 65535) s_err++;
            /* 写失败也把这个位置放弃掉，绝不原地重写。
             * 原因：Flash 的写入是"把 1 变成 0"，同一个位置写第二次
             * 会变成两次数据的按位与，出来的东西既不是旧的也不是新的，
             * 而是一个谁也看不懂的混合值 —— 比空着更糟。 */
        } else {
            /* v39：写完立刻读回比对。
             *
             * 为什么必须做：页编程命令发出去以后，只要 SPI 时序没出错，
             * 驱动就会认为"写成功了" —— 但芯片可能根本没写：
             *   · WP# 被拉低且状态寄存器被保护   → 命令被忽略
             *   · 3.3V 供电不足（USB 电流不够） → 编程电压达不到，位翻不过来
             *   · 模块假货 / 擦除没干净
             * 这几种情况下 s_err 一直是 0，看起来一切正常，
             * 实际上 Flash 里全是 FF，重启后一条都读不出来。
             * 读回比对只要 30 微秒，能把这类问题当场抓出来。 */
            HistRec chk;
            if (W25Q64_Read(addr, (uint8_t *)&chk, sizeof chk) != (int)sizeof chk
                || chk.magic != HIST_MAGIC || chk.seq != r.seq) {
                if (s_err < 65535) s_err++;
                /* 这一格作废，但继续往后写：剩下的格子是干净的，
                 * 不能因为一格坏了整块扇区都不用了。 */
            }
        }
    }
    s_wr_idx++;
}

/* =====================================================================
 * 查询（全都要跨任务读，所以进临界区）
 * ===================================================================== */
uint8_t Hist_Count(void)
{
    uint8_t n;
    taskENTER_CRITICAL();
    n = s_cnt;
    taskEXIT_CRITICAL();
    return n;
}

uint8_t Hist_Get(uint8_t idx, HistItem *out)
{
    uint8_t ok = 0;

    taskENTER_CRITICAL();
    if (idx < s_cnt) {
        *out = s_ring[(uint8_t)((s_head + idx) % HIST_KEEP)];
        ok = 1;
    }
    taskEXIT_CRITICAL();

    return ok;
}

uint32_t Hist_OldestSeq(void)
{
    uint32_t v = 0;

    taskENTER_CRITICAL();
    if (s_cnt) v = s_ring[s_head].seq;
    taskEXIT_CRITICAL();

    return v;
}

uint32_t Hist_LatestSeq(void)
{
    uint32_t v = 0;

    taskENTER_CRITICAL();
    if (s_cnt) v = s_ring[(uint8_t)((s_head + s_cnt - 1) % HIST_KEEP)].seq;
    taskEXIT_CRITICAL();

    return v;
}

/* =====================================================================
 * v47：按 seq 去 Flash 里找一条
 * ---------------------------------------------------------------------
 * 【为什么需要】
 *   RAM 环形只有 50 条。断网超过 4 分钟，更老的数据会被挤出 RAM，
 *   但它们**还在 Flash 里**（256 条 = 21 分钟）。
 *   补发时如果只查 RAM，这些点会被判成"找不到"直接跳过 ——
 *   数据明明有，却发不出去。v47 就是补上这条回查路径。
 *
 * 【代价】
 *   全扫两个扇区 256 格，SPI 9MHz 下约 9ms。
 *   补发是 1 秒一条，9ms 占不到 1%，完全来得及。
 *   而且只有"RAM 里没有"的才走到这里，最近 50 条根本不进这个函数。
 *
 * 【为什么必须进临界区】
 *   Task_Hist 每 5 秒往 Flash 写一条（页编程 0.7~3ms）。
 *   如果写的途中 ESP 任务抢进来读，SPI 总线和 CS 会打架，读出来是乱码。
 *   加临界区就互斥了，两个任务不会同时碰 SPI。
 *
 *   9ms 关中断是安全的：ESP 串口缓冲 512 字节，115200 下 9ms 只进
 *   103 字节，溢不出来；驱动用的是 HAL_SPI 阻塞轮询（不是 DMA/中断），
 *   关中断不会把它卡死。
 * ===================================================================== */
static uint8_t FindInFlash(uint32_t seq, HistItem *out)
{
    HistRec r;
    uint8_t ok = 0;

    if (!s_ok) return 0;          /* 没插 Flash 模块，只能靠 RAM */

    taskENTER_CRITICAL();

    for (uint8_t s = 0; s < HIST_SECTOR_CNT && !ok; s++) {
        for (uint8_t i = 0; i < HIST_PER_SECTOR; i++) {
            if (!ReadRec(s, i, &r)) continue;   /* 坏格跳过 */
            if (r.seq != seq)       continue;

            out->seq   = r.seq;
            out->ts    = r.ts;
            out->temp  = r.temp;
            out->humi  = r.humi;
            out->pitch = r.pitch;
            out->roll  = r.roll;
            out->flag  = r.flag;
            ok = 1;
            break;
        }
    }

    taskEXIT_CRITICAL();
    return ok;
}

uint8_t Hist_FindCopy(uint32_t seq, HistItem *out)
{
    uint8_t ok = 0;

    /* 按 seq 找，不能按下标算 —— 环形缓冲绕回来之后，
     * seq 和下标不是线性对应的。50 条线性扫，几十微秒。
     *
     * v29 修正：原来写的是 s_ring[i]，漏了 s_head 偏移。
     * 目前之所以没出事，是因为"绕回来"之后 s_cnt 永远等于 50，
     * 全扫一遍总能碰到。但这个写法是错的：只要哪天出现
     * "部分覆盖"（比如环形刚满又清了几条），就会真的漏找，
     * 表现为补发莫名其妙停在中途。改成标准环形索引。 */
    taskENTER_CRITICAL();
    for (uint8_t i = 0; i < s_cnt; i++) {
        if (s_ring[(uint8_t)((s_head + i) % HIST_KEEP)].seq == seq) {
            *out = s_ring[(uint8_t)((s_head + i) % HIST_KEEP)];
            ok = 1;
            break;
        }
    }
    taskEXIT_CRITICAL();

    if (ok) return 1;

    /* v47：RAM 里没有 → 去 Flash 找。
     * 断网超过 4 分钟（50 条）的那批就在这里，以前是直接判"找不到"跳过。 */
    return FindInFlash(seq, out);
}
