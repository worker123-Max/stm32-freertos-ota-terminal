/*
 * 手写 Modbus RTU 主站
 * 轮询两个从站：
 *   地址1 = 风禾云象温湿度变送器（0000=温度 int16÷100, 0001=湿度 uint16÷100）
 *   地址2 = MPU6050 从机（0000~0002=AccX/Y/Z, 0003~0005=GyroX/Y/Z 原始值）
 * 串口：USART2 PA2=TX / PA3=RX，方向脚 PB0（高=发送，低=接收）
 *
 * v28：整个模块跑在独立的 Modbus 任务里。等应答的那个 while 循环最长 500ms，
 *      但它不会把系统拖死 —— SysTick 每 1ms 打断一次，
 *      调度器发现有更高优先级的任务（ESP）就切过去，屏幕和联网照常。
 *      这就是"一个任务卡住只卡自己"最直接的例子。
 */
#include "modbus_master.h"
#include "main.h"       /* huart2 */
#include "usart.h"
#include "FreeRTOS.h"
#include "task.h"

/* v28：换向后的 2ms 用 vTaskDelay 而不是 HAL_Delay。
 * 两者都等 2ms，区别是 HAL_Delay 在这儿空转烧 CPU，
 * vTaskDelay 把这 2ms 让给别的任务用（顺手省电）。 */
#define MB_DELAY_MS(ms)   vTaskDelay(pdMS_TO_TICKS(ms))

/* =====================================================================
 * v28 的关键改动：收数据从"任务里死等"改成"中断收 + 缓冲"
 * ---------------------------------------------------------------------
 * v27 是这样收的：
 *     while (1) { if (RXNE 置位) 读一个字节; if (超时) break; }
 * 这个循环 500ms 里一刻不停地占着 CPU。裸机时无所谓（反正只有主循环），
 * 但在 RTOS 里它是"优先级 3 的任务在空转"，比它低的屏幕任务整整 500ms
 * 抢不到 CPU —— 表现就是"拔掉从机以后，按键要按好几下才有反应"。
 *
 * 改成中断收之后：
 *   字节一进来就被中断存进 s_rx[]，任务只需要"看一眼有没有"，
 *   可以安安心心 vTaskDelay(1)。既不丢字节，也不占 CPU。
 *
 * 为什么不在任务里 1ms 查一次 RXNE？因为 9600 波特率下一个字节约 1.04ms，
 * 查的间隔稍微一抖就可能两个字节挤进同一个时间窗，
 * 硬件只有一个数据寄存器，后一个把前一个顶掉 —— 直接丢字节。
 * 让中断去存，就没有这个问题。
 * ===================================================================== */
#define MB_RX_BUF   40

static volatile uint8_t  s_rx[MB_RX_BUF];
static volatile uint8_t  s_rx_cnt  = 0;   /* 已经收到几个字节 */
static volatile uint32_t s_rx_last = 0;   /* 最后一个字节是什么时候到的 */

/* USART2 中断：只做"把字节搬进缓冲"这一件事，越快越好。
 * 优先级 3，和 v27 的 USART1（优先级 2）一样，都高于 FreeRTOS 的
 * configMAX_SYSCALL_INTERRUPT_PRIORITY，所以**绝对不能在里调 RTOS 的 API**
 * （调 vTaskNotifyGiveFromISR 之类会触发断言）。这里只碰普通变量，安全。 */
void USART2_IRQHandler(void)
{
    /* 读 SR 再读 DR 是标准套路：DR 一读，RXNE 和 ORE 就一起清了。
     * 万一之前有过 ORE（上一个字节没被及时读走），这一下也顺手清掉，
     * 不然会一直卡在"溢出"状态收不到新数据。 */
    if (USART2->SR & (USART_SR_RXNE | USART_SR_ORE)) {
        uint8_t ch = (uint8_t)(USART2->DR & 0xFF);
        if (s_rx_cnt < MB_RX_BUF) s_rx[s_rx_cnt++] = ch;
        s_rx_last = HAL_GetTick();
    }
}

/* Debug info for OLED */
uint8_t g_mb_rx_cnt = 0;
uint8_t g_mb_rx[8]  = {0};

/* RS485 方向脚 PB0：高=发送，低=接收（PA2 已作为 USART2_TX） */
#define RS485_TX()  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_SET)
#define RS485_RX()  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_RESET)

/* 超时（毫秒） */
#define WAIT_FIRST_BYTE 500
#define WAIT_FRAME_GAP  20
#define TX_SWITCH_DELAY 2

/* CRC16-Modbus：低位在前 */
static uint16_t Modbus_CRC16(uint8_t *buf, uint16_t len)
{
    uint16_t crc = 0xFFFF;
    for (uint16_t i = 0; i < len; i++) {
        crc ^= buf[i];
        for (int j = 0; j < 8; j++) {
            if (crc & 0x0001) crc = (crc >> 1) ^ 0xA001;
            else              crc >>= 1;
        }
    }
    return crc;
}

void Modbus_RS485_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    __HAL_RCC_GPIOB_CLK_ENABLE();
    GPIO_InitStruct.Pin   = GPIO_PIN_0;
    GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull  = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
    RS485_RX();             /* 平时保持接收状态 */

    /* ★★★ v28.1 补丁：打开 USART2 的接收中断开关 ★★★
     *
     * 这里有两个"闸门"，必须都打开，中断才会真的进来：
     *   ① NVIC 那边：HAL_NVIC_EnableIRQ(USART2_IRQn)   —— 写在 usart.c 里
     *   ② USART2 自己：CR1 寄存器的 RXNEIE 位          —— 就是下面这句
     *
     * 打个比方：① 是小区大门允许快递员进，② 是你家门口的门铃。
     * 只开大门、不按门铃，快递员进得来，但你不知道他来了。
     *
     * v28 第一版就漏了 ②：HAL_UART_Init() 只配波特率、格式，
     * 它**不会**帮你开 RXNEIE（那是 HAL_UART_Receive_IT 干的事）。
     * 结果 USART2_IRQHandler 一次都没被调用过，s_rx_cnt 永远是 0，
     * 于是温湿度和角度全判成"读失败"，屏幕上就是 -- 。
     */
    __HAL_UART_CLEAR_FLAG(&huart2, UART_FLAG_RXNE | UART_FLAG_ORE |
                                  UART_FLAG_FE   | UART_FLAG_NE | UART_FLAG_PE);
    SET_BIT(USART2->CR1, USART_CR1_RXNEIE);
}

/* 通用：读某个从站的一段保持寄存器 */
uint8_t Modbus_ReadRegs(uint8_t addr, uint16_t reg, uint8_t num, uint16_t *regs)
{
    uint8_t  tx[8], rx[32], cnt = 0;
    uint16_t crc;
    uint32_t tick_start;

    g_mb_rx_cnt = 0;
    for (uint8_t i = 0; i < 8; i++) g_mb_rx[i] = 0;

    /* 1. 组问询帧：addr 03 regH regL 00 num CRC_L CRC_H */
    tx[0] = addr;
    tx[1] = 0x03;
    tx[2] = (uint8_t)((reg >> 8) & 0xFF);
    tx[3] = (uint8_t)(reg & 0xFF);
    tx[4] = 0;
    tx[5] = num;
    crc = Modbus_CRC16(tx, 6);
    tx[6] = (uint8_t)(crc & 0xFF);         /* Modbus约定：CRC低字节先发 */
    tx[7] = (uint8_t)((crc >> 8) & 0xFF);

    /* 2. 清掉上一轮残留字节（也清掉可能挂着的 ORE） */
    __HAL_UART_CLEAR_FLAG(&huart2, UART_FLAG_RXNE | UART_FLAG_ORE);
    while (__HAL_UART_GET_FLAG(&huart2, UART_FLAG_RXNE)) {
        (void)(huart2.Instance->DR);
    }
    s_rx_cnt = 0;

    /* 3. 发问句 */
    RS485_TX();
    HAL_UART_Transmit(&huart2, tx, 8, 1000);
    MB_DELAY_MS(TX_SWITCH_DELAY);     /* 等最后一个字节真的移出去，再换向 */
    RS485_RX();

    /* 4. 等应答。
     *    第一个字节之前是"干等"，用 1ms 一次的延时去等，不占 CPU；
     *    第一帧结束靠"最后一个字节之后静默 20ms"判断。 */
    tick_start = HAL_GetTick();
    while (s_rx_cnt == 0
           && (HAL_GetTick() - tick_start) < WAIT_FIRST_BYTE) {
        MB_DELAY_MS(1);
    }

    if (s_rx_cnt) {
        /* 加一个总时长上限：万一线上有干扰、字节一直零星地来，
         * 光看"静默 20ms"会永远等下去。 */
        while ((HAL_GetTick() - s_rx_last) < WAIT_FRAME_GAP
               && (HAL_GetTick() - tick_start) < (WAIT_FIRST_BYTE + 200)) {
            MB_DELAY_MS(1);
        }
    }

    cnt = s_rx_cnt;
    if (cnt > sizeof(rx)) cnt = sizeof(rx);
    for (uint8_t i = 0; i < cnt; i++) rx[i] = s_rx[i];

    g_mb_rx_cnt = cnt;
    for (uint8_t i = 0; i < 8 && i < cnt; i++) g_mb_rx[i] = rx[i];

    /* 5. 校验：长度 + 地址 + 功能码 + CRC */
    if (cnt >= 5) {
        uint8_t data_len = rx[2];
        if (cnt == (3 + data_len + 2) &&
            data_len == num * 2 &&
            rx[0] == addr && rx[1] == 0x03) {
            crc = Modbus_CRC16(rx, cnt - 2);
            if (rx[cnt-2] == (crc & 0xFF) && rx[cnt-1] == ((crc >> 8) & 0xFF)) {
                /* 6. 拆数据：每寄存器高字节在前 */
                for (uint8_t i = 0; i < num; i++) {
                    regs[i] = (uint16_t)((rx[3 + i*2] << 8) | rx[4 + i*2]);
                }
                return 1;
            }
        }
    }
    return 0;
}

/* 读地址1温湿度变送器 */
uint8_t Modbus_ReadTempHumi(TH_Data *data)
{
    uint16_t regs[2];
    data->valid = 0;
    if (Modbus_ReadRegs(1, 0x0000, 2, regs)) {
        data->temperature = (int16_t)regs[0];   /* 温度有符号 */
        data->humidity    = regs[1];            /* 湿度无符号 */
        data->valid = 1;
        return 1;
    }
    return 0;
}

/* 读地址2 从机算好的倾角（只读前两个寄存器，帧更短） */
uint8_t Modbus_ReadAngle(Angle_Data *data)
{
    uint16_t regs[2];
    data->valid = 0;
    if (Modbus_ReadRegs(2, 0x0000, 2, regs)) {
        data->pitch = (int16_t)regs[0];   /* 放大100度的有符号角度 */
        data->roll  = (int16_t)regs[1];
        data->valid = 1;
        return 1;
    }
    return 0;
}
