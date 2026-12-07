/* =====================================================================
 * stm32f1xx_hal_msp.c —— Bootloader 版
 * ---------------------------------------------------------------------
 * 只有 HAL_MspInit()，内容和 App 那份一样。
 * App 里那些外设级的 MspInit（串口、定时器）这里一个都不需要。
 * ===================================================================== */

#include "main.h"

void HAL_MspInit(void)
{
    __HAL_RCC_AFIO_CLK_ENABLE();
    __HAL_RCC_PWR_CLK_ENABLE();

    HAL_NVIC_SetPriority(PendSV_IRQn, 15, 0);

    /* 保留 SWD 调试口，关掉 JTAG。
     * 这一句很重要：关错了（比如把 SWD 也关了）就没法再用 ST-Link 烧录，
     * 只能靠上电瞬间抢连。 */
    __HAL_AFIO_REMAP_SWJ_NOJTAG();
}
