/* =====================================================================
 * main.c —— Bootloader
 * ---------------------------------------------------------------------
 * 上电后干这些事，然后就跳进 App：
 *
 *   ① 起时钟、配 SPI/I2C、点亮屏
 *   ② 读 W25Q64 里的 OTA 控制块
 *   ③ 如果 state = READY 或 COPYING → 校验镜像 → 擦 App 区 → 拷贝 → 再校验
 *   ④ 跳进 App
 *
 * 【为什么它必须能独立存活】
 *   装机过程中 App 区是被擦掉的。这时候如果 Bootloader 也坏了，
 *   板子就彻底变砖，只能上 ST-Link。
 *   所以这个文件里不联网、不读传感器、不用 FreeRTOS ——
 *   代码越少，能坏的地方越少。整个 Bootloader 编译出来约 12KB。
 *
 * 【掉电了会怎样】
 *   控制块里 state 会先写成 COPYING 再动 Flash。
 *   拷贝途中断电 → 下次上电还是 COPYING → 重新拷一遍。
 *   W25Q64 里那份镜像原封不动，可以重试无数次。
 *   只要 Bootloader 自己没被写坏，就永远不会砖。
 * ===================================================================== */

#include "boot.h"
#include "main.h"
#include "gpio.h"
#include "spi.h"
#include "i2c.h"
#include "driver_lcd.h"
#include "driver_spiflash_w25q64.h"

#include <string.h>
#include <stdio.h>      /* snprintf */

void SystemClock_Config(void);
void Error_Handler(void);

/* =====================================================================
 * 一、看门狗
 * ---------------------------------------------------------------------
 * 和 App 不一样：这里故意用**长超时**（约 26 秒）。
 *
 * 为什么：擦 48 页 Flash + 拷 48KB 要 2~3 秒，中间虽然会喂狗，
 * 但万一时序抖一下，4 秒的短超时会把正常升级打断，
 * 变成"每次都升一半就重启"的死循环。
 *
 * 26 秒足够走完整个装机流程，真卡死了也会自己重启。
 * 跳进 App 之后，App 自己的 Wdg_Start() 会把超时改回 4 秒。
 * ===================================================================== */
static void Wdg_Init(void)
{
    IWDG->KR  = 0xCCCC;      /* 启动 */
    IWDG->KR  = 0x5555;      /* 允许改 PR / RLR */
    IWDG->PR  = 6;           /* 预分频 256 → LSI 40kHz / 256 = 156Hz */
    IWDG->RLR = 4095;        /* 4095 / 156 ≈ 26 秒 */
    while (IWDG->SR != 0) { }
    IWDG->KR  = 0xAAAA;      /* 先喂一口，正式开跑 */
}

static void wdg_feed(void)
{
    IWDG->KR = 0xAAAA;
}

/* =====================================================================
 * 二、控制块读写
 * ===================================================================== */

static uint8_t ctrl_read(OtaCtrl *c)
{
    if (W25Q64_Read(OTA_CTRL_OFF, (uint8_t *)c, sizeof *c) != (int)sizeof *c)
        return 0;
    return (c->magic == OTA_MAGIC) ? 1 : 0;
}

/* 写控制块：先擦扇区 3，再写 32 字节。
 * 扇区擦除约 150ms，这里一天也调不了几次，可以接受。 */
static uint8_t ctrl_save(const OtaCtrl *c)
{
    if (W25Q64_SectorErase(OTA_CTRL_OFF / 4096UL) != 4096) return 0;
    if (W25Q64_Write(OTA_CTRL_OFF, (uint8_t *)c, sizeof *c) != (int)sizeof *c) return 0;
    return 1;
}

/* =====================================================================
 * 三、装机（核心）
 * ---------------------------------------------------------------------
 * 返回：
 *    0  装好了（或者本来就是好的），可以跳 App
 *    1  镜像本身是坏的，已经清掉标记，跳旧 App
 *   -1  拷贝失败，App 区已经毁了，调用方决定重试还是停下
 * ===================================================================== */
static int do_copy(OtaCtrl *c)
{
    static uint8_t buf[512];       /* 放静态区，别占栈 */
    uint32_t off, n, crc, prog;
    char line[17];

    /* ---------- ① 先校验 W25Q64 里的镜像 ---------- */
    LCD_PrintString(0, 1, "VERIFY IMAGE");

    crc = Crc_Begin();
    for (off = 0; off < c->size; ) {
        n = c->size - off;
        if (n > sizeof buf) n = sizeof buf;
        if (W25Q64_Read(OTA_IMG_OFF + off, buf, n) != (int)n) {
            LCD_PrintString(0, 2, "READ FAIL");
            return -1;
        }
        crc = Crc_Feed(crc, buf, n);
        off += n;
        wdg_feed();
    }

    if (Crc_End(crc) != c->crc) {
        /* 镜像坏了。这时候 App 区还是好的，清掉标记就当没这回事。 */
        c->state = OTA_ST_IDLE;
        ctrl_save(c);
        LCD_PrintString(0, 2, "IMAGE CRC BAD");
        HAL_Delay(1200);
        return 1;
    }

    /* ---------- ② 打上"正在装"的记号，再动 Flash ---------- *
     * 顺序很关键：先写 COPYING 再擦 App 区。
     * 反过来的话，擦完断电就没人知道要重装了。 */
    c->state = OTA_ST_COPYING;
    if (!ctrl_save(c)) {
        LCD_PrintString(0, 2, "CTRL SAVE NG");
        return -1;
    }

    /* ---------- ③ 擦 App 区 ---------- */
    LCD_PrintString(0, 1, "ERASE APP");
    if (Boot_EraseApp() != 0) {
        LCD_PrintString(0, 2, "ERASE FAIL");
        return -1;
    }

    /* ---------- ④ 拷贝 ---------- */
    LCD_PrintString(0, 1, "COPY 0%");

    prog = 0;
    for (off = 0; off < c->size; ) {
        n = c->size - off;
        if (n > sizeof buf) n = sizeof buf;

        if (W25Q64_Read(OTA_IMG_OFF + off, buf, n) != (int)n) {
            LCD_PrintString(0, 2, "READ FAIL");
            return -1;
        }
        if (Boot_Program(APP_BASE + off, buf, n) != 0) {
            LCD_PrintString(0, 2, "WRITE FAIL");
            return -1;
        }

        off += n;

        /* 每 10% 刷一次屏。刷太勤 I2C 会拖慢拷贝，太懒又看不出在动。 */
        if (prog != (off * 10UL) / c->size) {
            prog = (off * 10UL) / c->size;
            snprintf(line, sizeof line, "COPY %lu%%", (unsigned long)(prog * 10UL));
            LCD_PrintString(0, 1, line);
        }
        wdg_feed();
    }

    /* ---------- ⑤ 读回校验 ---------- *
     * 这一步才是真正的证据：Flash 里现在的内容和 W25Q64 里那份
     * 是不是同一个东西。对不上就说明写坏了。 */
    LCD_PrintString(0, 1, "VERIFY FLASH");

    crc = Crc_Begin();
    for (off = 0; off < c->size; ) {
        n = c->size - off;
        if (n > sizeof buf) n = sizeof buf;
        crc = Crc_Feed(crc, (const uint8_t *)(APP_BASE + off), n);
        off += n;
        wdg_feed();
    }

    if (Crc_End(crc) != c->crc) {
        LCD_PrintString(0, 2, "FLASH CRC BAD");
        return -1;
    }

    /* ---------- ⑥ 成功，把标记清掉 ---------- */
    c->state = OTA_ST_IDLE;
    c->retry = 0;
    ctrl_save(c);

    LCD_PrintString(0, 2, "COPY OK");
    HAL_Delay(600);
    return 0;
}

/* =====================================================================
 * 四、主流程
 * ===================================================================== */

int main(void)
{
    OtaCtrl c;

    HAL_Init();
    SystemClock_Config();

    MX_GPIO_Init();
    MX_SPI1_Init();
    MX_I2C1_Init();

    Wdg_Init();

    LCD_Init();
    LCD_PrintString(0, 0, "BOOTLOADER v1.0");
    LCD_PrintString(0, 1, "CHECK...");

    /* W25Q64 上电要 5ms 才认命令，Init 里已经等过了 */
    W25Q64_Init();

    /* ---- 有没有待装的固件？ ---- */
    if (ctrl_read(&c)
        && (c.state == OTA_ST_READY || c.state == OTA_ST_COPYING)) {

        char line[17];
        snprintf(line, sizeof line, "OTA v%lu %luB",
                 (unsigned long)c.ver, (unsigned long)c.size);
        LCD_PrintString(0, 2, line);
        HAL_Delay(300);

        {
            int r = do_copy(&c);

            if (r < 0) {
                /* 拷贝失败：App 区已经是半截了，不能跳。
                 * 前两次自动重启重来（镜像还在 W25Q64 里），
                 * 连续三次都不行就停下来，等人用 ST-Link 救。 */
                c.retry++;
                if (c.retry < 3) {
                    c.state = OTA_ST_COPYING;
                    ctrl_save(&c);
                    LCD_PrintString(0, 3, "RETRY...");
                    HAL_Delay(500);
                    NVIC_SystemReset();
                } else {
                    c.state = OTA_ST_FAILED;
                    ctrl_save(&c);
                    LCD_PrintString(0, 2, "COPY FAILED");
                    LCD_PrintString(0, 3, "USE ST-LINK");
                    for (;;) { wdg_feed(); HAL_Delay(200); }
                }
            }
        }
    }

    /* ---- App 区到底有没有程序？ ---- */
    if (!Boot_AppValid()) {
        LCD_PrintString(0, 1, "NO APP FOUND");
        LCD_PrintString(0, 2, "FLASH APP FIRST");
        LCD_PrintString(0, 3, "AT 0x08004000");
        /* 这里死等是对的：没有 App 可跳，重启一万次也一样。
         * 留个屏幕提示，比反复重启有用得多。 */
        for (;;) { wdg_feed(); HAL_Delay(200); }
    }

    LCD_PrintString(0, 1, "START APP");
    HAL_Delay(150);

    Boot_JumpToApp();
    return 0;
}

/* =====================================================================
 * 五、时钟（和 App 完全一致，HSE 8MHz × 9 = 72MHz）
 * ===================================================================== */
void SystemClock_Config(void)
{
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    RCC_OscInitStruct.HSEState = RCC_HSE_ON;
    RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
    RCC_OscInitStruct.HSIState = RCC_HSI_ON;
    RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
    RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) Error_Handler();

    RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
                                | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
        Error_Handler();
}

void Error_Handler(void)
{
    __disable_irq();
    for (;;) { }
}
