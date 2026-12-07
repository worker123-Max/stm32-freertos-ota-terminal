#ifndef __BOOT_H__
#define __BOOT_H__

#include <stdint.h>
#include "ota_layout.h"

/* =====================================================================
 * boot.h —— Bootloader 内部接口
 * ---------------------------------------------------------------------
 * Bootloader 只干三件事，多一件都不干：
 *   ① 看看有没有待装的固件（W25Q64 控制块 state = READY / COPYING）
 *   ② 有的话，校验 → 擦片内 → 拷贝 → 再校验
 *   ③ 跳进 App
 *
 * 它**不联网、不读传感器、不跑 FreeRTOS**。
 * 代码越少，出问题的可能性越小 —— 这是 Bootloader 唯一的设计原则。
 * ===================================================================== */

/* 片内 Flash 操作（boot_flash.c） */
int  Boot_EraseApp(void);                                  /* 擦掉整个 App 区，0=成功 */
int  Boot_Program(uint32_t addr, const uint8_t *buf, uint32_t len); /* 按半字写，0=成功 */

/* 判断 App 区里是不是一个"看起来能跑"的程序 */
uint8_t Boot_AppValid(void);

/* 跳过去，不返回 */
void Boot_JumpToApp(void) __attribute__((noreturn));

/* CRC32（crc32.c），和 App 里那份必须一模一样 */
uint32_t Crc_Begin(void);
uint32_t Crc_Feed(uint32_t c, const uint8_t *p, uint32_t n);
uint32_t Crc_End(uint32_t c);

#endif /* __BOOT_H__ */
