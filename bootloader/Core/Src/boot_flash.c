/* =====================================================================
 * boot_flash.c —— 片内 Flash 的擦、写、跳转
 * ---------------------------------------------------------------------
 * 这几件事在 App 里是绝对不做的（App 改不了自己脚下的 Flash），
 * 只有 Bootloader 干。
 *
 * 【为什么擦除要一页一页来】
 * HAL_FLASHEx_Erase() 支持一次擦很多页，但它中间不回调，
 * 也就没机会喂看门狗。48 页连着擦要 1.5 秒左右，
 * 而看门狗的宽限只有几秒 —— 一页一擦，擦完喂一口，最稳。
 *
 * 【为什么写完要读回比对】
 * 和 W25Q64 那套一个道理：HAL 返回 HAL_OK 只代表"命令发出去了"，
 * 不代表电荷真的写进去了（供电不足、Flash 老化都可能失败）。
 * 拷完整个区算一遍 CRC 比对，才是最硬的证据。
 * ===================================================================== */

#include "boot.h"
#include "stm32f1xx_hal.h"

/* 看门狗喂一口。Bootloader 用的是"长超时"配置（约 26 秒），
 * 这里喂得勤一点没关系，反正只是写个寄存器。 */
static void wdg_feed(void)
{
    IWDG->KR = 0xAAAA;
}

/* 擦掉整个 App 区（48 页 × 1KB）。返回 0=成功 */
int Boot_EraseApp(void)
{
    FLASH_EraseInitTypeDef e;
    uint32_t page_err = 0;
    uint32_t addr;

    if (HAL_FLASH_Unlock() != HAL_OK) return -1;

    for (addr = APP_BASE; addr < APP_BASE + APP_SIZE; addr += 1024U) {
        e.TypeErase    = FLASH_TYPEERASE_PAGES;
        e.PageAddress  = addr;
        e.NbPages      = 1;
        e.Banks        = 0;

        if (HAL_FLASHEx_Erase(&e, &page_err) != HAL_OK) {
            HAL_FLASH_Lock();
            return -1;
        }
        wdg_feed();          /* 一页擦完喂一口 */
    }

    HAL_FLASH_Lock();
    return 0;
}

/* 往片内 Flash 写一段。地址必须已经擦过（全 0xFF），
 * 长度可以是奇数（最后半个字补 0xFF）。返回 0=成功 */
int Boot_Program(uint32_t addr, const uint8_t *buf, uint32_t len)
{
    uint32_t i;
    uint16_t hw;
    uint32_t n = 0;

    if (HAL_FLASH_Unlock() != HAL_OK) return -1;

    for (i = 0; i < len; i += 2) {
        /* 拼一个半字。注意 STM32 是小端：低字节在前 */
        hw = (uint16_t)buf[i];
        if ((i + 1) < len) hw |= (uint16_t)((uint16_t)buf[i + 1] << 8);
        else               hw |= 0xFF00U;      /* 落单的最后一个字节，高位补 FF */

        if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_HALFWORD, addr + i, (uint64_t)hw) != HAL_OK) {
            HAL_FLASH_Lock();
            return -1;
        }

        /* 每 512 个半字（1KB）喂一次狗 */
        if ((++n & 0x1FFU) == 0) wdg_feed();
    }

    HAL_FLASH_Lock();
    return 0;
}

/* App 区里是不是一个"看起来能跑"的程序？
 *
 * 只做最基本的合理性检查，不做 CRC（那太慢，每次开机都算 27ms 不值）。
 * 判据是向量表前两个字：
 *   [0] 初始栈顶 MSP   —— 必须落在 RAM（0x20000000 ~ 0x20005000）里
 *   [1] 复位入口 PC    —— 必须在 App 区内，而且最低位必须是 1（Thumb 模式）
 *
 * 这三条里任何一条不满足，跳过去必然 HardFault。
 * 空片读出来是 0xFFFFFFFF，正好被这三条全挡掉。 */
uint8_t Boot_AppValid(void)
{
    uint32_t sp = *(volatile uint32_t *)(APP_BASE);
    uint32_t pc = *(volatile uint32_t *)(APP_BASE + 4);

    if (sp < 0x20000000UL || sp > 0x20005000UL) return 0;
    if (pc < APP_BASE || pc >= (APP_BASE + APP_SIZE)) return 0;
    if ((pc & 1U) == 0) return 0;      /* Cortex-M 的入口地址必须是奇数（Thumb） */

    return 1;
}

/* 跳到 App，不返回 */
void Boot_JumpToApp(void)
{
    uint32_t sp = *(volatile uint32_t *)(APP_BASE);
    uint32_t pc = *(volatile uint32_t *)(APP_BASE + 4);
    void (*app)(void) = (void (*)(void))pc;
    uint8_t i;

    /* 跳之前必须把现场打扫干净，少做一步都可能让 App 一开机就死：
     *   ① 关全局中断 —— 否则 Bootloader 的定时器中断会在 App 里乱跳
     *   ② 停 SysTick
     *   ③ 关掉所有 NVIC 中断、清掉所有挂起位
     *   ④ 向量表指向 App
     *   ⑤ 设好栈指针
     *   ⑥ 再开中断，跳过去
     *
     * 顺序不能乱：栈指针要在开中断之前设好，向量表要在跳之前设好。 */
    __disable_irq();

    SysTick->CTRL = 0;
    SysTick->LOAD = 0;
    SysTick->VAL  = 0;

    for (i = 0; i < 8; i++) {
        NVIC->ICER[i] = 0xFFFFFFFFUL;
        NVIC->ICPR[i] = 0xFFFFFFFFUL;
    }

    SCB->VTOR = APP_BASE;
    __set_MSP(sp);
    __enable_irq();

    app();

    /* 正常不会回来；真回来了就死等，等看门狗咬 */
    for (;;) { }
}
