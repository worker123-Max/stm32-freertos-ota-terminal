#ifndef __OTA_LAYOUT_H__
#define __OTA_LAYOUT_H__

#include <stdint.h>

/* =====================================================================
 * ota_layout.h —— OTA 的"地契"
 * ---------------------------------------------------------------------
 * 这个文件是 **Bootloader 和 App 共用的唯一一份分区定义**。
 * 两边都 include 它，改一个数字两边同时生效，不会出现
 * "Bootloader 以为 App 在 0x4000、App 却链接在 0x2000" 这种
 * 最难查的错误（表现是：能烧进去，一上电就 HardFault）。
 *
 * 【为什么 Bootloader 占 16KB 而不是经典的 8KB】
 *   8KB 也能塞下，但 Bootloader 里要带 HAL + OLED 驱动 + 字体，
 *   实测接近 12KB，8KB 会链接失败。16KB 留了余量，
 *   换来的是"能直接显示升级进度和错误码"，调试时值这个钱。
 *
 * 【为什么 App 只给 48KB】
 *   64KB 总量，16 + 48 = 64。当前 App 约 34.5KB，还剩 13.5KB（39%）
 *   给以后加功能。如果哪天 App 超过 48KB，链接器会直接报错
 *   "code exceeds region"，不会悄悄跑到 Bootloader 身上。
 * ===================================================================== */

/* ---------------- 片内 Flash（64KB） ---------------- */
#define BOOT_BASE           0x08000000UL              /* Bootloader 起点 */
#define BOOT_SIZE           (16UL * 1024UL)           /* 16KB */
#define APP_BASE            0x08004000UL              /* App 起点 = BOOT_BASE + 16KB */
#define APP_SIZE            (48UL * 1024UL)           /* 48KB */
#define FLASH_END           0x08010000UL              /* 64KB 末尾（不含） */

/* App 必须能塞进自己那块地，多一个字节都不行。
 * 编译期检查：真超了会直接报错，而不是等到运行时跑飞。 */
typedef char OtaLayout_Check[(APP_BASE + APP_SIZE == FLASH_END) ? 1 : -1];

/* ---------------- W25Q64（8MB） ---------------- */
/* 每扇区 4KB。历史数据只用前两个扇区，剩下的都空着，正好拿来放固件。 */
#define OTA_HIST_OFF        0x000000UL                /* 扇区 0~1：历史数据 */
#define OTA_TEST_OFF        0x002000UL                /* 扇区 2  ：自检擦除用 */
#define OTA_CTRL_OFF        0x003000UL                /* 扇区 3  ：控制块 */
#define OTA_IMG_OFF         0x004000UL                /* 扇区 4 起：固件镜像 */
#define OTA_IMG_MAX         APP_SIZE                  /* 镜像区最大 = App 区大小 */

/* ---------------- 控制块 ---------------- */
/* 32 字节，正好对齐，读一次就是一条记录。
 *
 * 为什么这个块必须放在 W25Q64、不能放 BKP：
 *   拷贝过程中如果掉电，控制块里的 state 必须还留着 COPYING，
 *   下次上电 Bootloader 才知道"上次没干完，得重来"。
 *   BKP 靠纽扣电池，电池没电/拔了就丢了 —— 那种情况下
 *   App 区已经被擦成半截，却没人知道要重拷，板子就废了。
 *   W25Q64 是真正的非易失，断电也在。 */
#define OTA_MAGIC           0x3141544FUL              /* "OTA1"（小端读出来） */

#define OTA_ST_IDLE         0U    /* 空闲，没有待装固件 */
#define OTA_ST_READY        1U    /* 镜像已下好、校验通过，等重启装机 */
#define OTA_ST_COPYING      2U    /* 正在往片内拷（掉电后凭这个状态重来） */
#define OTA_ST_FAILED       3U    /* 拷完但校验不过，保留现场等人工处理 */

typedef struct {
    uint32_t magic;      /* 0  = OTA_MAGIC，不匹配就整块作废 */
    uint32_t state;      /* 4  = OTA_ST_xxx */
    uint32_t size;       /* 8  = 固件字节数 */
    uint32_t crc;        /* 12 = 固件 CRC32（服务器算的，下载时核对过） */
    uint32_t ver;        /* 16 = 版本号（显示用，比如 50） */
    uint32_t retry;      /* 20 = 已经尝试拷贝几次（防无限重试） */
    uint32_t rsv[2];     /* 24 = 留空，以后加字段不动布局 */
} OtaCtrl;               /* 32 字节 */

/* 结构体必须是 32 字节，否则读写偏移全错 */
typedef char OtaCtrl_SizeCheck[(sizeof(OtaCtrl) == 32) ? 1 : -1];

#endif /* __OTA_LAYOUT_H__ */
