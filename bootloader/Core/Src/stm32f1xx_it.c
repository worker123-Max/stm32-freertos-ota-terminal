/* =====================================================================
 * stm32f1xx_it.c —— Bootloader 版
 * ---------------------------------------------------------------------
 * 只保留三个：
 *   SysTick        → HAL_IncTick()，HAL_Delay 靠它
 *   HardFault 等   → 死循环（真出事了让看门狗复位）
 *
 * App 里那些 TIM4、USART1 中断这里一个都不要 ——
 * Bootloader 不跑 FreeRTOS，也不需要串口。
 * ===================================================================== */

#include "main.h"

void SysTick_Handler(void)
{
    HAL_IncTick();
}

void NMI_Handler(void)
{
    for (;;) { }
}

void HardFault_Handler(void)
{
    /* 真跑到这儿说明有严重 bug（比如跳到 App 时栈指针没设对）。
     * 不重启，死等看门狗 —— 至少还能在调试器里看到现场。 */
    for (;;) { }
}

void MemManage_Handler(void)
{
    for (;;) { }
}

void BusFault_Handler(void)
{
    for (;;) { }
}

void UsageFault_Handler(void)
{
    for (;;) { }
}

void SVC_Handler(void)
{
    for (;;) { }
}

void DebugMon_Handler(void)
{
    for (;;) { }
}

void PendSV_Handler(void)
{
    for (;;) { }
}
