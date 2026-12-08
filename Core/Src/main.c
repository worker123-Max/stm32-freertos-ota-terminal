/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "cmsis_os.h"
#include "i2c.h"
#include "spi.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "modbus_master.h"
#include "driver_lcd.h"
#include "esp8266_mqtt.h"
#include "esp8266_config.h"
#include "clock.h"
#include "history.h"
#include "ota.h"           /* v50：OTA 下载客户端 */
#include "ota_layout.h"    /* v50：分区表（和 Bootloader 共用同一份） */
#include "driver_spiflash_w25q64.h"
#include "FreeRTOS.h"      /* v28：任务、临界区、vTaskDelay */
#include "task.h"
#include <stdio.h>
#include <string.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
void MX_FREERTOS_Init(void);
/* USER CODE BEGIN PFP */
/* 4 个应用任务都在 main.c 里实现，由 App_CreateTasks() 统一创建 */
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* =====================================================================
 * v28：FreeRTOS 版
 * ---------------------------------------------------------------------
 * v27 是"一个 while(1) 里排四件事"，靠 HAL_GetTick 差值分工。
 * 那种写法只有一个毛病，但很致命：**谁卡住，全体停**。
 *
 *     Modbus 等从站应答    最多 500ms
 *     W25Q64 擦一个扇区    45~400ms
 *
 * 这两下里屏幕不刷、按键不灵、ESP 的串口应答没人收
 * （USART1 环形缓冲只有 512 字节，115200 下 44ms 就满），
 * 表现就是"偶尔卡一下""偶尔发着发着就掉线"。
 *
 * v28 把它们拆成 4 个独立任务，各卡各的：
 *
 *   任务       优先级   节拍     干什么
 *   --------   ------   ------   ------------------------------------
 *   ESP          4      10ms     推进 AT 状态机、补发历史、变化上报
 *   Modbus       3      300ms    轮流读两个从站
 *   按键+屏       2      按需      v52：中断唤醒，按住时 20ms 采，空闲时睡
 *   存历史        1      5000ms   写 Flash（擦扇区卡 400ms 也只卡自己）
 *
 * 优先级怎么定的：
 *   ESP 最高 —— 串口缓冲小，必须一有机会就把数据抽干；
 *   存历史最低 —— 5 秒才动一次，晚 200ms 无所谓，谁都能抢它。
 *
 * 三个任务之间要共享数据（Modbus 写、屏和 ESP 读），用临界区保护。
 * 为什么不用互斥量：这里只是拷几个 16 位变量，临界区 1~2 微秒就出来，
 * 比互斥量的开销还小，也不存在优先级反转的问题。
 * 只有"持锁时间长、可能阻塞"的时候才值得用互斥量。
 * ===================================================================== */

/* ---------------- 各个任务的节拍（毫秒） ---------------- */
#define ESP_TASK_MS        10      /* 状态机轮询，越快越不容易丢串口数据 */
#define MB_TASK_MS         300     /* 每 300ms 问一个从站，两站各 600ms */
#define UI_TASK_MS         20      /* 按住键时的采样间隔（空闲时任务在睡，不走这个值） */
#define UI_REFRESH_MS      250     /* 屏幕自动刷新 */
#define UI_BOOT_HOLD_MS    1200    /* 开机版本号停留时间 */

/* 任务函数原型（创建任务时要用到） */
static void Task_ESP   (void *arg);
static void Task_Modbus(void *arg);
static void Task_UI    (void *arg);
static void Task_Hist  (void *arg);
static void Task_WDG   (void *arg);   /* v49：看门狗 */

/* =====================================================================
 * v49：看门狗的"公共零件"（详细说明见下面"四点五"那一节）
 * ---------------------------------------------------------------------
 * 变量必须声明在这里，不能跟函数一起放在后面 ——
 * UI 刷新函数（第 7 页）要读 s_wdg_rst 显示复位次数，
 * 而它在文件里排在前面，看不到后面的定义。
 * ===================================================================== */
#define WDG_RELOAD      2500U    /* 预分频 64 时的重装值，约 4 秒（LSI 40kHz） */
#define WDG_TASK_MS     200U     /* 看门狗任务轮询周期 */

/* 心跳编号：数组下标，顺序不能乱改 */
#define HB_ESP    0
#define HB_MB     1
#define HB_UI     2
#define HB_HIST   3
#define HB_NUM    4

/* 每个任务的"我还活着"计数。volatile：两个任务读写，不能被优化进寄存器 */
static volatile uint32_t s_hb[HB_NUM];

/* 0 = 看门狗还没启动。Wdg_Start 里会把它置 1，Wdg_Feed 见 0 就什么都不做 ——
 * 这样"还没启动就有人喂"这种情况不会误写寄存器，也方便以后在别处调用。 */
static volatile uint8_t  s_wdg_on = 0;

/* 看门狗复位次数，存在 BKP DR6（有纽扣电池就不会丢）。
 * 这个数很有用：如果它一直涨，说明系统在反复自己重启，得查根因。 */
static uint8_t s_wdg_rst = 0;

/* =====================================================================
 * 一、采集到的数据：Modbus 任务写，其它任务读
 * ===================================================================== */
typedef struct {
    int16_t temp;       /* 温度 ×100 */
    int16_t humi;       /* 湿度 ×100 */
    int16_t pitch;      /* 俯仰 ×100 */
    int16_t roll;       /* 横滚 ×100 */
    uint8_t th_ok;      /* 1=温湿度这一路这次读成功了 */
    uint8_t mpu_ok;     /* 1=倾角这一路这次读成功了 */
} SensorSnap;

static TH_Data    g_th    = {0, 0, 0};
static Angle_Data g_angle = {0, 0, 0};
static uint8_t    g_th_ok = 0, g_mpu_ok = 0;
static uint8_t    g_turn  = 0;        /* 0=下轮问地址1，1=问地址2 */

/* 写一份温湿度（读失败时把 ok 清零，屏幕就显示 --） */
static void Sensor_PutTH(uint8_t ok, const TH_Data *d)
{
    taskENTER_CRITICAL();
    g_th_ok = ok;
    if (ok) g_th = *d;
    taskEXIT_CRITICAL();
}

/* 写一份倾角 */
static void Sensor_PutAngle(uint8_t ok, const Angle_Data *d)
{
    taskENTER_CRITICAL();
    g_mpu_ok = ok;
    if (ok) g_angle = *d;
    taskEXIT_CRITICAL();
}

/* 拷一份完整快照出来。
 * 为什么必须"一次拷完"：如果分四次读 g_th.temperature / g_th.humidity，
 * 中间刚好被 Modbus 任务更新了一次，就会拼出"新温度 + 旧湿度"这种
 * 从来没存在过的组合。临界区里一次拷完就不会。 */
static void Sensor_Get(SensorSnap *s)
{
    taskENTER_CRITICAL();
    s->th_ok  = g_th_ok;
    s->mpu_ok = g_mpu_ok;
    s->temp   = g_th_ok  ? g_th.temperature : 0;
    s->humi   = g_th_ok  ? (int16_t)g_th.humidity : 0;
    s->pitch  = g_mpu_ok ? g_angle.pitch : 0;
    s->roll   = g_mpu_ok ? g_angle.roll  : 0;
    taskEXIT_CRITICAL();
}

/* =====================================================================
 * 二、上报状态（只在 ESP 任务里动，不用保护）
 * ---------------------------------------------------------------------
 * v29：不再有"实时上报"和"离线补发"两条路，只剩一条队列：
 *
 *       历史存一条 (HIST 任务, 每 10 秒)
 *              ↓  RAM 环形 + Flash
 *       上报发一条 (ESP 任务, 有未发的就发)
 *              ↓  等 SEND OK
 *       确认了才推进 g_sent_seq
 *
 * 为什么旧的写法会丢数据（这是 v28 的真 bug）：
 *   旧代码发完一条实时值后执行  g_sent_seq = Hist_LatestSeq();
 *   意思是"我发的这条就是最新的，中间那些都算发过了"。
 *   断网瞬间 ESP 还没察觉（要靠 60 秒心跳才能发现），
 *   这期间 MQTT_Publish() 仍然返回 1（只是塞进了状态机），
 *   于是一次就吞掉几十条积压 —— 之后再也不会补。
 *   云端上看就是"断网这段只补回来零星几条"。
 * ===================================================================== */
static char     g_json[160];

/* v48：当前采集周期（毫秒）。联网 5000，断网 10000。
 *
 * 定义放在这里（而不是 Hist_WaitSlot 旁边）是因为 UI 任务要读它，
 * 在第 6 页标题后面显示 "5s / 10s" —— 一眼就能看出降频有没有生效。
 *
 * 为什么是 volatile：Hist 任务写、UI 任务读，编译器不能把它缓存进寄存器。 */
static volatile uint32_t s_period_ms = HIST_PERIOD_MS;

/* 队列游标：g_sent_seq 之前的都已经确认发送成功，
 * 下一条要发的是 g_sent_seq + 1 */
static uint32_t g_sent_seq  = 0;
static uint32_t g_pub_seq   = 0;     /* 在途那一包的 seq */
static uint8_t  g_pub_wait  = 0;     /* 1 = 有一包在等 SEND OK */
static uint32_t g_pub_tick  = 0;     /* 什么时候发出去的（用于超时） */
static uint32_t g_pub_next  = 0;     /* 下一包最早什么时候可以发 */
static uint8_t  g_was_online = 0;    /* 抓"刚连上"那一瞬间 */

/* v30：这一轮补发还剩几条。
 *
 * 为什么需要它：判断"这条算补发还是算正常上报"不能用"发的时候还剩几条"，
 * 因为发到最后一条时 pending 正好等于 1，和第 1 页那条"刚存进来的新数据"
 * 长得一模一样 —— 于是补发的最后一条会被算进 REP，屏幕上就成了
 * "BF=3、REP+1"，跟实际对不上。
 *
 * 改成在"刚连上"那一刻把积压条数拍下来，每确认成功一条减一，
 * 减到 0 之后才是真正的正常上报。 */
static uint16_t g_bf_left   = 0;

/* v33：本轮要补发哪几条（v47 改成"Flash 现存最近 N 条"，不再抽样）。
 *
 * 刚连上那一刻，按 Plan_Backfill() 把要发的绝对 seq 填进 g_bf_seq[]，
 * 然后 1 秒发一条。发完 g_bf_i == g_bf_n，水位跳到本轮终点。
 *
 * ★ v47 必改：g_bf_n / g_bf_i 从 uint8_t 提到 uint16_t。
 *   PUB_SAMPLE_N 现在是 256，而 uint8_t 最大只能到 255 ——
 *   填到第 256 个点时 g_bf_n 会溢出回 0，清单直接被判成"空的"，
 *   表现就是"断网很久重连后一条都不补"。这种溢出编译器不报警告，
 *   只能靠人盯住类型。
 */
static uint32_t g_bf_seq[PUB_SAMPLE_N];
static uint16_t g_bf_n      = 0;      /* 表里有几个点（0 ~ 256） */
static uint16_t g_bf_i      = 0;      /* 发到第几个了 */
static uint32_t g_bf_end    = 0;      /* 本轮的终点 seq（补完就跳到这儿） */
static uint8_t  g_bf_on     = 0;      /* v33：1=正在执行重连补发计划 */

/* v35：上电那一刻读到的水位快照，只给屏幕看，不参与逻辑。
 *
 * 为什么要存快照：BKP 里的值随后会被不断覆盖（每发成功一条就写一次），
 * 事后翻屏幕根本看不出"上电时到底是什么"。存下来才能判断
 * "重启后 Q 归零"到底是 BKP 没保住，还是本来就欠 0 条。 */
static uint32_t g_boot_wm     = 0;    /* 上电时 BKP 里读到的时间水位 */
static uint32_t g_boot_latest = 0;    /* 上电时 Flash/RAM 里的最新 seq */
static uint8_t  g_boot_wm_ok  = 0;    /* 0=BKP 里没有有效标记（等于没保住） */
static uint8_t  g_boot_flash_ok = 0;  /* 0=上电时 W25Q64 没读到（L 显示 --） */
static uint8_t  g_flash_test    = 0xFF; /* v39：上电自检结果，0=通过 */

/* =====================================================================
 * 三、显示：7 页 + 两个按键
 * ---------------------------------------------------------------------
 * 硬件：KEY1 接 PB13，KEY2 接 PA8，另一脚都接 VCC，内部下拉（按下读到高电平）。
 *       松开=高电平，按下=低电平。
 *
 * 屏幕 0.96 寸 OLED（128×64），驱动用 8x16 英文字体，物理限制：
 *       每行最多 16 个字符，最多 4 行（y = 0 / 2 / 4 / 6）。
 *
 *   第1页  温湿度 + MPU 倾角        ← 平时就看这页
 *   第2页  联网总览（四道关卡）
 *   第3页  WiFi 细节（名字/错误码/收发字节）
 *   第4页  上报细节（服务器/返回码/条数）
 *   第5页  深度诊断（状态机号/重试/最近应答/扫描）
 *   第6页  最近 50 条历史（KEY2 翻条，带时间）
 *   第7页  时间与 Flash 状态
 *   第8页  波形图（最近 50 条折线，KEY2 切温度/湿度）
 *
 * KEY1：按一下翻一页，第 8 页再按回第 1 页
 * KEY2：在历史页 = 下一条（按住 0.5 秒后连续快翻）
 *       在波形页 = 切换温度 / 湿度
 *       在其他页 = 一键跳回第 1 页
 * ===================================================================== */

/* v32：按键换到 PB13 / PA8，两脚都接 VCC（按下 = 高电平），
 * 所以 GPIO 配成内部下拉，按下读到 1。
 * v27 之前是 PB10 / PA4 接 GND + 内部上拉，按下读到 0 —— 逻辑正好反过来。 */
#define KEY1_PORT   GPIOB
#define KEY1_PIN    GPIO_PIN_13
#define KEY2_PORT   GPIOA
#define KEY2_PIN    GPIO_PIN_8

#define KEY_PRESSED 1        /* 按下的电平（接 VCC → 1；若哪天改回接 GND 就填 0） */

#define PAGE_DATA   0
#define PAGE_LINK   1
#define PAGE_WIFI   2
#define PAGE_PUB    3
#define PAGE_DIAG   4
#define PAGE_HIST   5
#define PAGE_TIME   6
#define PAGE_WAVE   7
#define PAGE_OTA    8     /* v50：固件升级页 */
#define PAGE_RTOS   9     /* v53：系统诊断页（CPU 空闲率 / 栈水位 / 堆） */
#define PAGE_CFG    10    /* v56：配置自检页（RAM / Flash / 编译期三份地址） */
#define UI_PAGES    11

#define UI_LINES    4
#define LINE_CHARS  16

static uint8_t g_page       = 0;
static uint8_t g_shown_page = 0xFF;
static uint8_t g_hist_view  = 0;
static uint32_t g_disp_tick = 0;

/* v56：云端要求把屏幕切到某一页。
 *
 * 为什么需要：收到 ota 命令后，OTA 在后台跑，状态只写在第 9 页。
 * 而人这时候多半停在第 11 页（正在看改 IP 的效果），屏幕上一点变化都没有 ——
 * 表现就是"发了 ota，板子没反应"，可实际上服务器那边已经收到下载请求了。
 * 让屏幕自己跳过去，就不用人猜。
 *
 * 单字节写是原子的，ESP 任务写、UI 任务读，不加锁也安全。 */
static volatile uint8_t g_force_page = 0xFF;

/* v56：收到 ota，但地址还没落盘 —— 挂起等落盘完成自动开始。
 * 早期做法是直接拒收（回 WAIT SAVE），要人再发一遍，实际用起来就是"发一次没反应"。 */
static volatile uint8_t s_ota_req;
static uint32_t         s_ota_req_tick;
static char    g_line [UI_LINES][LINE_CHARS + 1];
static char    g_cache[UI_LINES][LINE_CHARS + 1];

/* 显示用的两份快照：拼页之前先拷一份，避免一边画一边被改 */
static SensorSnap s_snap;
static ESP_Diag   s_diag;

/* ---------- 按键（中断唤醒 + 按住期间轮询，带消抖、KEY2 支持按住连发） ----------
 * v52 的分工：
 *   中断    只负责"有人按了"这一声通知，电平判断一概不做；
 *   任务    被叫醒后每 20ms 采一次，直到键松开为止。
 *
 * 为什么不能全交给中断：
 *   ① 消抖至少连采 25ms，中断处理函数里不能睡，做不到；
 *   ② "按住连翻"要知道"现在是否还按着"，中断只知道"刚变了一下"。
 *
 * 所以中断只当门铃：门铃响才起床，没人按时任务在睡。
 * v51 之前是"每 20ms 醒一次问一句按了吗"，250 次里有 249 次是白醒。 */
typedef struct {
    uint8_t  stable;    /* 消抖后的电平（1=高电平，不一定等于"按下"） */
    uint8_t  last;      /* 上次读到的原始电平 */
    uint8_t  held;      /* 1=正按着 */
    uint32_t t_edge;    /* 电平刚变化的时刻 */
    uint32_t t_rep;     /* 上次连发的时刻 */
} KeyCtx;

/* 初始值 = "松开时的电平"：接 VCC 方案松开是 0，接 GND 方案松开是 1。
 * 这里写 !KEY_PRESSED，改接线时只动上面那个宏就行。 */
static KeyCtx g_key1 = {!KEY_PRESSED, !KEY_PRESSED, 0, 0, 0};
static KeyCtx g_key2 = {!KEY_PRESSED, !KEY_PRESSED, 0, 0, 0};

/* =====================================================================
 * v53：诊断页的取数表
 * ---------------------------------------------------------------------
 * 五个任务的句柄必须在 xTaskCreate 时回填 —— 没有句柄就没法查它还剩多少栈。
 * 下标顺序固定，跟下面的常量表一一对应，不能乱改：
 *     0=ESP  1=MB(Modbus)  2=UI  3=HIST  4=WDG
 *
 * 这套编号跟看门狗那边的 HB_* 是两回事（HB_* 只有四个、且只管心跳），
 * 故意不复用：那边将来增删任务，不会连带把诊断页的数字错位。
 * ===================================================================== */
#define DT_ESP    0
#define DT_MB     1
#define DT_UI     2
#define DT_HIST   3
#define DT_WDG    4
#define DT_NUM    5

static TaskHandle_t s_task_h[DT_NUM];

/* 各任务的栈大小（单位 word，×4 得字节）。这里是唯一定义处 ——
 * xTaskCreate 直接从这里取值，所以不会再出现"表和实际不一致"。
 * 顺序必须跟上面的 DT_* 下标一一对应，增删任务时一起改。
 *
 * v54：按第 10 页实测的"还剩多少"重新定过（单位 word）：
 *      ESP 223 / UI 224 / MB 132 / HIST 106 / WDG 90
 *   反推峰值 = 原大小 − 剩余：
 *      ESP 161 / UI 96 / MB 60 / HIST 70 / WDG 38
 *   新值 = 峰值 + 余量（至少 40%；ESP 放宽到 80%，因为 OTA 那条下载路径
 *   平时不走，真实峰值可能比稳态更高）：
 *      ESP 288 / UI 192 / MB 128 / HIST 112 / WDG 128（不动）
 *   合计 1200 → 848 word，省出 1408 字节堆。 */
static const uint16_t s_task_words[DT_NUM] = { 288, 128, 192, 112, 128 };

/* UI 任务的句柄单独起个名字：中断回调里用的就是它。
 * 实际上就是 s_task_h[2]，写个短名字让回调那几行好读。 */
#define s_ui_task   (s_task_h[DT_UI])

/* UI 任务的"从睡到醒"次数。
 * 改造前是 vTaskDelay(20)，恒为 50 次/秒；改造后空闲时约 4 次/秒，
 * 按键那一刻才会冲上去 —— 这两个数一比，就是对改造效果最直接的证明。 */
static volatile uint32_t s_ui_wake;

/* 每秒采样一次的结果。UI 只读这一份，不直接读计数器，
 * 免得读到"算了一半"的中间值。 */
typedef struct {
    uint8_t  idle_pct;      /* 空闲任务占比 %（100 = CPU 全闲） */
    uint8_t  wake_ps;       /* UI 每秒唤醒次数 */
    uint16_t stk[DT_NUM];   /* 各任务历史最少剩余栈（word） */
    uint16_t heap_now;      /* 当前堆剩余（字节） */
    uint16_t heap_min;      /* 上电以来堆的最低值（字节） */
} SysStat;
static SysStat s_sys = { 0, 0, { 0, 0, 0, 0, 0 }, 0, 0 };

/* 返回 0=没动作 1=刚按下 2=按住连发（只有 allow_repeat=1 才会返回 2） */
static uint8_t Key_Read(KeyCtx *k, GPIO_TypeDef *port, uint16_t pin, uint8_t allow_repeat)
{
    uint8_t raw = (HAL_GPIO_ReadPin(port, pin) == GPIO_PIN_RESET) ? 0 : 1;

    if (raw != k->last) {                 /* 电平在跳：先记时刻，等它稳 25ms */
        k->last   = raw;
        k->t_edge = HAL_GetTick();
        return 0;
    }
    if ((HAL_GetTick() - k->t_edge) < 25) return 0;   /* 还在消抖窗口里 */

    if (raw != k->stable) {               /* 稳定地变了 */
        k->stable = raw;
        if (k->stable == KEY_PRESSED) {   /* 电平等于"按下电平" = 真按下 */
            k->held   = 1;
            k->t_rep  = HAL_GetTick();
            return 1;
        }
        k->held = 0;                      /* 松开 */
        return 0;
    }

    /* 一直按着：超过 0.5 秒开始连发，每 180ms 一次 */
    if (allow_repeat && k->held && k->stable == KEY_PRESSED
        && (HAL_GetTick() - k->t_edge) >= 500
        && (HAL_GetTick() - k->t_rep)  >= 180) {
        k->t_rep = HAL_GetTick();
        return 2;
    }
    return 0;
}

/* v52：这个键还"有事"吗 —— 按着，或者刚刚松开（电平还在抖）。
 * UI 任务靠它决定要不要继续 20ms 采下去：
 *   有事 → 继续采，把消抖、连发、松开都读干净
 *   没事 → 回去睡，不再空转
 * 注意松开后还要再采 40ms：以免"稳定地松开"那一次没读到，
 * 下一个键按下时 ctx 里还留着"按着"的旧状态。 */
static uint8_t Key_Busy(KeyCtx *k, GPIO_TypeDef *port, uint16_t pin)
{
    uint8_t raw = (HAL_GPIO_ReadPin(port, pin) == GPIO_PIN_RESET) ? 0 : 1;

    if (raw == KEY_PRESSED)                return 1;   /* 正按着 */
    if ((HAL_GetTick() - k->t_edge) < 40)  return 1;   /* 刚松手，再稳一会儿 */
    return 0;
}

/* =====================================================================
 * v52：按键中断回调（由 stm32f1xx_it.c 的 EXTI 处理函数转进来）
 * ---------------------------------------------------------------------
 * 中断里只做一件事：叫醒 UI 任务。不解析、不消抖、不刷屏 ——
 * 那些都在任务上下文里做，中断待得越短，系统越稳。
 *
 * 为什么用任务通知而不是信号量：
 *   每个任务自带一个 4 字节的通知值，用它是零额外内存；
 *   而创建一个二值信号量要 80 多字节控制块，还得从 7KB 堆里分。
 * ===================================================================== */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    BaseType_t woken = pdFALSE;

    /* 只认这两个键；别的引脚万一也开了中断，别乱叫醒 UI 任务 */
    if (GPIO_Pin != KEY1_PIN && GPIO_Pin != KEY2_PIN) return;

    if (s_ui_task != NULL) {
        vTaskNotifyGiveFromISR(s_ui_task, &woken);
        portYIELD_FROM_ISR(woken);     /* 如果 UI 优先级比当前高，立刻切过去 */
    }
}

/* 把 ×100 的整数拼成 "23.5" / "-5.2"，固定 1 位小数，四舍五入。
 * 不用 printf 的 %f：F103 没硬件浮点，浮点格式化要吃掉好几 KB flash。 */
static void Fmt1(char *buf, int size, int v)
{
    int a  = (v < 0) ? -v : v;
    int ip = a % 100;
    int d  = (ip + 5) / 10;          /* 四舍五入到十分位：75 → 8 */
    int i  = a / 100;

    if (d >= 10) { d -= 10; i += 1; }  /* 进位：0.99 → 1.0 */

    if (v < 0) snprintf(buf, size, "-%d.%d", i, d);
    else       snprintf(buf, size, "%d.%d",  i, d);
}

/* v52：把"编译那一刻"写进固件 —— 用来辨认板上到底跑的是哪一版。
 *
 * __DATE__ / __TIME__ 是编译器在编译时填进去的字符串，格式由标准定死：
 *     __DATE__ = "Dec  8 2026"   日是个位时前面补空格（"Dec  8"）
 *     __TIME__ = "12:25:30"
 * 它们不可能出现在旧固件里 —— 屏幕上出现这个时间，就说明板上跑的
 * 正是这次编译出来的二进制。判断 OTA 到底成没成功，看它就够了，
 * 不用去猜"是不是还停在老程序上"。
 *
 * 输出 "B12-08 12:25"（12 字符），一行 16 格放得下。
 * 不用 sscanf 解析：格式是编译器定死的，按下标取字符比通用解析省 flash。 */
static void BootStamp(char *buf, int size)
{
    static const char mon[] = "JANFEBMARAPRMAYJUNJULAUGSEPOCTNOVDEC";
    const char *d = __DATE__;
    const char *t = __TIME__;
    char     dd[3];
    unsigned m = 1;

    while (m < 12 && strncmp(d, mon + (m - 1) * 3, 3) != 0) m++;

    dd[0] = d[4];
    dd[1] = d[5];
    dd[2] = 0;
    if (dd[0] == ' ') dd[0] = '0';                  /* " 8" → "08" */

    snprintf(buf, size, "B%02u-%s %.5s", m, dd, t); /* %.5s = "12:25" */
}

/* =====================================================================
 * v54：系统诊断的测量代码
 *
 * v53 用的是"数空闲钩子被调了多少次"的土办法，屏幕上是 IDLE 20%，
 * 那个数是错的。原因：vApplicationIdleHook 是空闲任务 for(;;) 循环里
 * 每圈调一次，一秒能跑几十万次，跟 tick 一点比例关系都没有；而且算出来
 * 几十万塞进 uint8_t 又对 256 取模，剩下一个看着很像真的的 20。
 *
 * 现在改成 FreeRTOS 官方的运行时统计，见下。
 * ===================================================================== */

/* ---------- ① 时基：DWT 周期计数器 ----------
 *
 * Cortex-M3 里有个 DWT（Data Watchpoint and Trace）模块，它的 CYCCNT
 * 寄存器就是一个跟着内核时钟一直加的 32 位计数器，72MHz 下约 59.6 秒回绕。
 *
 * 内核（tasks.c 的 vTaskSwitchContext）每次任务切换都会读一次它，把
 * "这段跑了多少周期"记到刚被切下去的任务头上。所以每个任务、包括 IDLE，
 * 都有一份自己的 ulRunTimeCounter —— 不需要额外中断，不需要定时器。
 *
 * 一个容易踩的点：CYCCNT 需要先置 TRCENA 和 CYCCNTENA 才会走。这两个位
 * 是我们自己置的，不依赖接不接调试器；但接调试器、程序被暂停时它会停，
 * 所以暂停期间的统计不准 —— 这对测功耗没影响，忽略即可。 */
void RunTime_Init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL  |= DWT_CTRL_CYCCNTENA_Msk;
}

uint32_t RunTime_GetCounter(void)
{
    return DWT->CYCCNT;
}

/* ---------- ② 每秒采一次样：算好诊断页要的五个数 ----------
 *
 * 为什么用"实际 tick 差"当分母，而不是硬按 1000ms 算：
 *   调用它的看门狗任务是优先级 0（最低），随时会被别人抢占，
 *   实际间隔可能是 1000~1200ms。按 1000 算会把空闲率算虚高，
 *   用真实差值算就与抖动无关。
 *
 * 栈水位单位是 word（4 字节）：屏幕上的数 ×4 才是字节。
 * 屏幕上不乘 4，是为了能用 3 位数字塞进那 16 格。 */
static void Diag_Sample(void)
{
    /* 实际任务数 6 个（5 个自建 + IDLE）。这里给到 8 —— 多出来的两格是
     * 给"以后打开 configUSE_TIMERS 会多一个 Tmr Svc"和别的零碎留的。
     * 容量给小了 uxTaskGetSystemState 会直接返回 0（什么都不填），
     * 屏幕上就成了 IDLE 0%，那种"看着像坏了"的假数据最难查。
     *
     * 数组放 static：每个 TaskStatus_t 32 字节，放栈上会顶穿看门狗任务。 */
    static TaskStatus_t s_tstat[8];

    static uint32_t t_last      = 0;
    static uint32_t rt_tot_last = 0;
    static uint32_t rt_idl_last = 0;
    static uint32_t wake_last   = 0;

    uint32_t now  = HAL_GetTick();
    uint32_t dt, wake, i;
    uint32_t rt_total = 0, rt_idle = 0;
    UBaseType_t n, k;

    /* 还没到一秒就走人。这个函数每 200ms 被叫一次，其中 4 次是空跑，
     * 空跑代价就是比一次 tick —— 可以忽略。 */
    if ((now - t_last) < 1000U) return;

    dt     = now - t_last;
    t_last = now;

    /* ---- 空闲率：IDLE 任务这段时间占了多少周期 ÷ 这段时间总周期 ----
     *
     * 必须先取系统状态才能拿到 IDLE 的累计计数，顺便把"总计数"取回来。
     * 返回 0 表示数组给小了，此时保持上一次的值，不显示假的 0。 */
    n = uxTaskGetSystemState(s_tstat, 8, &rt_total);
    if (n > 0) {
        for (k = 0; k < n; k++) {
            if (s_tstat[k].pcTaskName[0] == 'I' && s_tstat[k].pcTaskName[1] == 'D') {
                rt_idle = s_tstat[k].ulRunTimeCounter;
                break;
            }
        }

        /* 两个增量都是"同一把尺子"量出来的，商就是真实占比。
         * 先除后乘是为了避免 d_idle×100 溢出：一秒钟在 72MHz 下约 7.2e7
         * 个周期，乘 100 就爆 uint32 了。 */
        if (rt_total != rt_tot_last) {
            uint32_t d_tot  = rt_total - rt_tot_last;
            uint32_t d_idle = rt_idle  - rt_idl_last;

            /* 正常情况下 d_tot 应该在 72e6 上下。超出这个范围说明中途
             * 正好撞上 CYCCNT 回绕（59.6 秒一次），这一拍丢掉不算，
             * 免得屏幕上一秒 99% 下一秒 0%。 */
            if (d_tot > 30000000UL && d_tot < 200000000UL && d_idle <= d_tot) {
                uint32_t pct = d_idle / (d_tot / 100U);
                s_sys.idle_pct = (uint8_t)(pct > 100U ? 100U : pct);
            }
            rt_tot_last = rt_total;
            rt_idl_last = rt_idle;
        }
    }

    /* 每秒唤醒次数。加半个 dt 做四舍五入 —— 不然 4 次/1.001s 会被截成 3，
     * 屏幕上看着像"少醒了一次"。 */
    wake = s_ui_wake - wake_last;   wake_last = s_ui_wake;
    s_sys.wake_ps = (uint8_t)((wake * 1000U + dt / 2U) / dt);
    if (s_sys.wake_ps > 99U) s_sys.wake_ps = 99U;

    /* 各任务历史最少剩余栈。返回值单位 word；任务还没建出来（句柄空）
     * 就跳过，保持上一次的值，免得屏幕上突然冒个 0 让人以为溢出了。 */
    for (i = 0; i < DT_NUM; i++) {
        if (s_task_h[i] != NULL) {
            s_sys.stk[i] = (uint16_t)uxTaskGetStackHighWaterMark(s_task_h[i]);
        }
    }

    /* 堆：当前剩余 / 上电以来最低。最低值一路逼近 0 说明 xTaskCreate
     * 随时会静默失败 —— 那正是最该提前发现、又最难现场复现的隐患。 */
    s_sys.heap_now = (uint16_t)xPortGetFreeHeapSize();
    s_sys.heap_min = (uint16_t)xPortGetMinimumEverFreeHeapSize();
}

/* 湿度：×100 的整数四舍五入成整数百分比 */
static int HumiInt(int16_t h)
{
    return (int)(((uint16_t)h + 50) / 100);
}

/* 拼 4 行内容。进来之前 s_snap / s_diag 已经拷好快照了。 */
static void UI_BuildPage(void)
{
    char a[10], b[10];

    switch (g_page) {

    /* ================= 第 1 页：温湿度 + 倾角 ================= */
    case PAGE_DATA:
        if (s_snap.th_ok) {
            Fmt1(a, sizeof a, s_snap.temp);
            /* 湿度只留整数：一行 16 格要装下 "T:-40.0C H:100.0%"
             * 是 17 个字符，会被截掉尾巴。湿度差 0.1% 没人在意。 */
            snprintf(g_line[0], LINE_CHARS + 1, "T:%sC H:%d%%",
                     a, HumiInt(s_snap.humi));
        } else {
            snprintf(g_line[0], LINE_CHARS + 1, "T:--.-C H:--%%");
        }

        if (s_snap.mpu_ok) {
            Fmt1(a, sizeof a, s_snap.pitch);
            Fmt1(b, sizeof b, s_snap.roll);
            snprintf(g_line[1], LINE_CHARS + 1, "P:%s R:%s", a, b);
        } else {
            snprintf(g_line[1], LINE_CHARS + 1, "P:--.-  R:--.-");
        }

        snprintf(g_line[2], LINE_CHARS + 1, "TH:%s MPU:%s",
                 s_snap.th_ok ? "OK" : "NG", s_snap.mpu_ok ? "OK" : "NG");
        snprintf(g_line[3], LINE_CHARS + 1, "[1/%d] KEY:NEXT", UI_PAGES);
        break;

    /* ================= 第 2 页：联网四道关卡 ================= */
    case PAGE_LINK:
        snprintf(g_line[0], LINE_CHARS + 1, "ESP8266 LINK");
        snprintf(g_line[1], LINE_CHARS + 1, "Cloud:%s",
                 g_mqtt_connected ? "ONLINE" : "OFF");
        snprintf(g_line[2], LINE_CHARS + 1, "WiFi:%s TCP:%s",
                 s_diag.wifi_ok ? "OK" : "--",
                 s_diag.tcp_ok  ? "OK" : "--");
        snprintf(g_line[3], LINE_CHARS + 1, "[2/%d] MQTT:%s", UI_PAGES,
                 s_diag.mqtt_ok ? "OK" : "--");
        break;

    /* ================= 第 3 页：WiFi 细节 ================= */
    case PAGE_WIFI:
        snprintf(g_line[0], LINE_CHARS + 1, "SSID:%.10s", WIFI_SSID);
        /* wifi_err 是 +CWJAP:n 里的 n：1=超时 2=密码错 3=找不到AP 4=连接失败 */
        if (s_diag.wifi_err)
            snprintf(g_line[1], LINE_CHARS + 1, "JOIN:NG ERR:%d", s_diag.wifi_err);
        else
            snprintf(g_line[1], LINE_CHARS + 1, "JOIN:OK ERR:--");
        /* RX 一直是 0 = 线和供电的问题；RX 有数但认不出 OK = 波特率不对 */
        snprintf(g_line[2], LINE_CHARS + 1, "RX:%u", (unsigned)s_diag.rx_bytes);
        snprintf(g_line[3], LINE_CHARS + 1, "TX:%u [3/%d]",
                 (unsigned)s_diag.tx_bytes, UI_PAGES);
        break;

    /* ================= 第 4 页：上报细节 ================= */
    case PAGE_PUB:
        /* 先确认固件里编进去的到底是哪个服务器，排"改了配置没生效"的坑 */
        snprintf(g_line[0], LINE_CHARS + 1, "SRV:%.12s", MQTT_SERVER);

        /* v35：上电快照 —— 判断"重启后 Q 归零"就靠这一行。
         *   W = 上电时 BKP 里读到的水位；显示 W-- 表示没有效标记
         *   L = 上电时 Flash / RAM 里的最新 seq
         * 例：W1200 L:1205 → BKP 保住了，欠 5 条（正常）
         *     W--   L:1205 → 没有效标记：电池没电/拔过/首次上电
         *     W0    L:1205 → 标记有效但值是 0（BKP 被清过）
         */
        {
            char ls[8];
            /* Flash 没读到就显示 --，一眼分清"真的 0 条"和"芯片没读到" */
            if (g_boot_flash_ok)
                snprintf(ls, sizeof ls, "%lu", (unsigned long)g_boot_latest);
            else
                snprintf(ls, sizeof ls, "--");

            if (!g_boot_wm_ok)
                snprintf(g_line[1], LINE_CHARS + 1, "W-- L:%s", ls);
            else
                snprintf(g_line[1], LINE_CHARS + 1, "W%lu L:%s",
                         (unsigned long)g_boot_wm, ls);
        }

        /* Q=还压着几条没发（补发时看着它往下掉）
         * BF=离线补发累计  REP=正常上报累计 */
        snprintf(g_line[2], LINE_CHARS + 1, "Q:%u BF:%u",
                 (unsigned)s_diag.q_pending, (unsigned)s_diag.pub_bf);
        snprintf(g_line[3], LINE_CHARS + 1, "[4/%d] REP:%u",
                 UI_PAGES, (unsigned)s_diag.pub_rep);
        break;

    /* ================= 第 5 页：深度诊断 ================= */
    case PAGE_DIAG:
        snprintf(g_line[0], LINE_CHARS + 1, "ST:%d R:%u",
                 s_diag.cur_state, (unsigned)s_diag.retry_cnt);
        snprintf(g_line[1], LINE_CHARS + 1, "A%d W%d T%d M%d",
                 s_diag.at_ok, s_diag.wifi_ok, s_diag.tcp_ok, s_diag.mqtt_ok);
        /* v55：前面加 S（SUBACK）—— "命令发了没反应"时第一件事就看它：
         * S0 说明压根没订上，云端发什么都到不了板子。 */
        snprintf(g_line[2], LINE_CHARS + 1, "S%d RSP:%.8s",
                 s_diag.sub_ok, s_diag.last_resp);
        /* v35：RC（CONNACK 返回码）从第 4 页挪到这儿，给水位快照腾地方。
         * 0=连上，4=密码错，5=未授权，-1=还没收到 */
        if (s_diag.scan_done == 0)
            snprintf(g_line[3], LINE_CHARS + 1, "[5/%d]RC:%d --", UI_PAGES,
                     (s_diag.mqtt_rc == 0xFF) ? -1 : s_diag.mqtt_rc);
        else
            snprintf(g_line[3], LINE_CHARS + 1, "[5/%d]RC:%d AP:%d", UI_PAGES,
                     (s_diag.mqtt_rc == 0xFF) ? -1 : s_diag.mqtt_rc,
                     s_diag.scan_cnt);
        break;

    /* ================= 第 6 页：最近 50 条历史 ================= */
    case PAGE_HIST: {
        HistItem it;
        uint8_t  n = Hist_Count();
        int Y, MO, D, H, MI, S;

        if (n == 0) {
            /* v39：一条记录都没有时，这一页专门用来定位"为什么没有"。
             *
             * 第 0 行 T:  写尝试次数（Hist_Push 真去写了几次）
             *              T:0   → 压根没调用（传感器两路都失败 / 任务没跑）
             *              T>0   → 调了，那就是写本身没成
             * 第 1 行 ID  芯片身份，EF4017=正常
             * 第 2 行 RAW 地址 0 的原始 4 字节，不做任何校验
             *              FFFFFFFF → 这块地从来没被写过
             *              314E5348 → 写进去了（"HSN1"），问题在读/校验
             * 第 3 行 TST 自检结果，E 写失败次数
             *              0=通过 1=擦失败 2=写失败 3=读失败
             *              4=写保护 5=数据错位 6=校验错
             */
            /* v40：T=本次上电写了几次  V=上电全扫找到几条有效记录
             *     T>0 且 V=0 → 写了没进去（看 E）
             *     V>0 且 L 还是 0 → 扫描/搬 RAM 那段还有问题 */
            snprintf(g_line[0], LINE_CHARS + 1, "HIST0 T:%u V:%u",
                     (unsigned)Hist_TryCount(), (unsigned)Hist_ScanValid());
            /* RP=开机做过残骸修复（擦掉写坏的扇区） */
            snprintf(g_line[1], LINE_CHARS + 1, "ID:%06lX%s",
                     (unsigned long)(Hist_LastId() & 0xFFFFFFUL),
                     Hist_Repaired() ? " RP" : "");
            snprintf(g_line[2], LINE_CHARS + 1, "RAW:%08lX",
                     (unsigned long)Hist_RawWord(0));
            snprintf(g_line[3], LINE_CHARS + 1, "TST:%u E:%u",
                     (unsigned)g_flash_test, (unsigned)Hist_ErrCount());
            break;
        }

        if (g_hist_view >= n) g_hist_view = (uint8_t)(n - 1);

        if (!Hist_Get(g_hist_view, &it)) break;

        /* ts 存的是 UTC，显示要 +8 小时变北京时间。
         * 加的只是"显示用"的偏移，存进 Flash 和发给云端的永远是 UTC。 */
        Clock_ToDateTime(it.ts ? (it.ts + 8 * 3600UL) : 0,
                         &Y, &MO, &D, &H, &MI, &S);

        /* S=已经上过云  -=还在等补发
         * v48：末尾多显示当前采集周期（5s 在线 / 10s 断网），
         *      断网降频有没有生效，看这个字符最直接。
         *      "HIST 50/50 S 10s" = 16 字符，正好占满一行。 */
        snprintf(g_line[0], LINE_CHARS + 1, "HIST %u/%u %c%us",
                 (unsigned)(g_hist_view + 1), (unsigned)n,
                 (it.seq <= g_sent_seq) ? 'S' : '-',
                 (unsigned)(s_period_ms / 1000U));

        if (it.ts)
            snprintf(g_line[1], LINE_CHARS + 1, "%02d-%02d %02d:%02d:%02d",
                     MO, D, H, MI, S);
        else
            snprintf(g_line[1], LINE_CHARS + 1, "NO TIME SYNCED");

        if (it.flag & HIST_F_TH) {
            Fmt1(a, sizeof a, it.temp);
            snprintf(g_line[2], LINE_CHARS + 1, "T:%sC H:%d%%",
                     a, HumiInt(it.humi));
        } else {
            snprintf(g_line[2], LINE_CHARS + 1, "T:--.-C H:--%%");
        }

        if (it.flag & HIST_F_MPU) {
            Fmt1(a, sizeof a, it.pitch);
            Fmt1(b, sizeof b, it.roll);
            snprintf(g_line[3], LINE_CHARS + 1, "P:%s R:%s", a, b);
        } else {
            snprintf(g_line[3], LINE_CHARS + 1, "P:--.-  R:--.-");
        }
        break;
    }

    /* ================= 第 8 页：波形 =================
     * 这一页不用 g_line 那套文字缓冲，由 UI_DrawWave() 直接画位图，
     * 这里什么都不用拼（留个 case 只是别掉进 default 去算时间）。 */
    case PAGE_WAVE:
        break;

    /* ================= 第 9 页：固件升级（v50） ================= */
    case PAGE_OTA: {
        uint8_t st = Ota_State();

        if (st == OTA_S_BUSY || st == OTA_S_VERIFY) {
            /* 升级中：第一行显示"卡在哪一步 + 百分比"。
             * 擦除和连接阶段进度一直是 0%，光看百分比会以为死机了，
             * 所以把 ERASE / CONNECT / DOWN 这几个词也显示出来。 */
            snprintf(g_line[0], LINE_CHARS + 1, "OTA %s %3u%%",
                     Ota_Phase(), (unsigned)Ota_Progress());
            snprintf(g_line[1], LINE_CHARS + 1, "%lu/%lu B",
                     (unsigned long)Ota_RecvBytes(),
                     (unsigned long)Ota_TotalBytes());
            snprintf(g_line[2], LINE_CHARS + 1, "K2=CANCEL");
            snprintf(g_line[3], LINE_CHARS + 1, "%s", Ota_ServerIp());

        } else if (st == OTA_S_OK) {
            snprintf(g_line[0], LINE_CHARS + 1, "OTA OK 100%%");
            snprintf(g_line[1], LINE_CHARS + 1, "VER %lu",
                     (unsigned long)Ota_PendingVersion());
            snprintf(g_line[2], LINE_CHARS + 1, "REBOOTING...");
            g_line[3][0] = 0;

        } else if (st == OTA_S_FAIL) {
            const char *echo = Ota_HdrEcho();

            snprintf(g_line[0], LINE_CHARS + 1, "OTA FAIL");
            snprintf(g_line[1], LINE_CHARS + 1, "%.15s", Ota_ErrText(Ota_Error()));
            snprintf(g_line[2], LINE_CHARS + 1, "K2=RETRY %u",
                     (unsigned)Ota_ServerPort());

            /* 第 4 行：优先显示服务器真正回了什么。
             * 以前这里固定显示 IP:端口，而且格式串是 "%.11s:%u" ——
             * 10.20.148.66 有 13 个字符，被硬截成 "10.20.148.6"，
             * 屏幕上看着就像 IP 填错了，白白浪费排查时间。
             * 现在改成：HTTP 失败就显示头开头（如 HTTP/1.1 404），
             * 其他失败才显示完整 IP（13 字符放得下，端口挪到第 3 行）。 */
            if (echo[0]) {
                snprintf(g_line[3], LINE_CHARS + 1, "%.15s", echo);
            } else {
                snprintf(g_line[3], LINE_CHARS + 1, "%s", Ota_ServerIp());
            }

        } else {
            /* v52：把版本号挂在"待机"行上 —— 板上是不是新程序，翻到这页
             * 不用按键就能看出来（旧版只显示 "OTA READY"，没有 v52）。 */
            snprintf(g_line[0], LINE_CHARS + 1, "OTA READY v56");
            snprintf(g_line[1], LINE_CHARS + 1, "LAST VER %lu",
                     (unsigned long)Ota_PendingVersion());
            snprintf(g_line[2], LINE_CHARS + 1, "K2=START %u",
                     (unsigned)Ota_ServerPort());
            snprintf(g_line[3], LINE_CHARS + 1, "%s", Ota_ServerIp());
        }
        break;
    }

    /* ================= 第 10 页：系统诊断（v53） =================
     * 这一页不看传感器，看"系统自己有多累"。四行四个主题：
     *
     *   IDLE  空闲任务占比。100% = CPU 全闲；掉到 70 以下要留意谁在吃时间
     *   W     UI 任务每秒从"睡"到"醒"的次数。这是 v52 改造的验收指标 ——
     *         改造前 vTaskDelay(20) 恒定 50；改造后应有 4，
     *         按住键不放时会冲到几十，松手又掉回来
     *   STK   各任务历史最少剩余栈（word，×4 才是字节）。
     *         ESP / UI / MB(Modbus) / HS(Hist) / G(WDG，G 是 Guard)
     *         哪个数最小，哪个就是下一个可以砍栈的对象
     *   HP    堆：当前剩余 / 上电以来最低（字节）。
     *         最低值一路逼近 0 说明 xTaskCreate 随时会静默失败
     *
     * 屏幕只有 16 格 × 4 行，所以用了缩写；对应关系就写在上面。
     * 所有数字由 Diag_Sample() 每秒更新一次，这里只负责摆上去。 */
    case PAGE_RTOS:
        snprintf(g_line[0], LINE_CHARS + 1, "IDLE%3u%% W%2u/s",
                 (unsigned)s_sys.idle_pct, (unsigned)s_sys.wake_ps);
        snprintf(g_line[1], LINE_CHARS + 1, "STK ESP%u UI%u",
                 (unsigned)s_sys.stk[DT_ESP], (unsigned)s_sys.stk[DT_UI]);
        /* HI = 历史任务，WD = 看门狗。v53 时写成 HS / G，看的人要猜，
         * v54 改成这两个能对上任务名的缩写（正好 16 格）。 */
        snprintf(g_line[2], LINE_CHARS + 1, "MB%u HI%u WD%u",
                 (unsigned)s_sys.stk[DT_MB], (unsigned)s_sys.stk[DT_HIST],
                 (unsigned)s_sys.stk[DT_WDG]);
        snprintf(g_line[3], LINE_CHARS + 1, "HP%4u/%4u V56",
                 (unsigned)s_sys.heap_now, (unsigned)s_sys.heap_min);
        break;

    /* ================= 第 11 页：配置自检（v56） =================
     * 这一页只为回答一个问题："云端改的地址，到底改到哪一步了？"
     *
     *   R 行 = RAM 里当前生效的地址 —— OTA 真正拿去连的就是这个
     *   F 行 = Flash 里存住的那份   —— 重启后还能回来的那个
     *   D 行 = 编译期默认            —— esp8266_config.h 里写死的那个
     *
     * 判读（四行连起来看，比单看一个 IP 有用得多）：
     *   R=D，且发过 ip= 命令 → 命令没进来（查第 5 页订阅状态 S1/S0）
     *   R 变、F 没变、行0 显示 W → 新地址在 RAM 生效但还没落盘
     *   行0 显示 S 后重启，R 又回到 D → 落盘没成功（配置区被擦坏）
     *   R=F=新地址 且 OTA 还是连不上 → 不是配置的事，去查网络/服务器
     *
     * 行 0 的末尾那个字母就是落盘状态：S=已存好，W=还在等写（最多一个采集周期）。
     * 上面四个接口读的都是 RAM 快照，刷屏不会碰 SPI，理由见 ota.c 里的快照注释。 */
    case PAGE_CFG: {
        uint8_t     st = Ota_CfgStatus();
        const char *fs = (st == OTA_CFG_OK)    ? "OK"  :
                         (st == OTA_CFG_EMPTY) ? "NEW" :
                         (st == OTA_CFG_SUM)   ? "SUM" : "MAG";

        /* "CFG F:OK S V56"（15 格）/ "CFG F:NEW S V56"（16 格，刚好塞满） */
        snprintf(g_line[0], LINE_CHARS + 1, "CFG F:%s %c V56", fs,
                 Ota_CfgDirty() ? 'W' : 'S');
        snprintf(g_line[1], LINE_CHARS + 1, "R %s", Ota_ServerIp());
        snprintf(g_line[2], LINE_CHARS + 1, "F %s", Ota_CfgIp());
        snprintf(g_line[3], LINE_CHARS + 1, "D %s", Ota_ServerIpDef());
        break;
    }

    /* ================= 第 7 页：时间与 Flash ================= */
    default: {
        int Y, MO, D, H, MI, S;

        /* v49：末尾加 W:看门狗累计复位次数。
         * 这个数只在"系统真的卡死过"时才涨，看到它不是 0 就说明有隐患要查。 */
        snprintf(g_line[0], LINE_CHARS + 1, "RTC:%s T:%s W:%u",
                 g_clock_rtc_ok ? "OK" : "NO",
                 g_clock_valid  ? "OK" : "--",
                 (unsigned)(s_wdg_rst > 9 ? 9 : s_wdg_rst));

        if (g_clock_valid) {
            Clock_ToDateTime(Clock_Unix() + 8 * 3600UL, &Y, &MO, &D, &H, &MI, &S);
            snprintf(g_line[1], LINE_CHARS + 1, "%04d-%02d-%02d", Y, MO, D);
            snprintf(g_line[2], LINE_CHARS + 1, "%02d:%02d:%02d BJT", H, MI, S);
        } else {
            snprintf(g_line[1], LINE_CHARS + 1, "---- -- --");
            snprintf(g_line[2], LINE_CHARS + 1, "--:--:--");
        }

        snprintf(g_line[3], LINE_CHARS + 1, "SNT:%s FLH:%s",
                 (g_clock_sntp_ok == 1) ? "OK" :
                 (g_clock_sntp_ok == 2) ? "NG" : "--",
                 Hist_Ok() ? "OK" : "NO");
        break;
    }
    }
}

/* =====================================================================
 * 四、波形页：把最近 50 条历史画成折线（不依赖 LVGL）
 * ---------------------------------------------------------------------
 * 屏是 128×64 单色，显存按"页"组织（1 页 = 8 像素高）。
 * 波形区用第 0~5 页（48 像素高），最后一行留文字。
 *
 * 为什么自己写、不用 LVGL：
 *   LVGL 8 最小配置也要 ~60KB Flash + 8KB RAM，而这块芯片总共
 *   64KB Flash / 20KB RAM，光搬进去就没了。这里只需要一条折线，
 *   Bresenham 算法 20 行就够，编译进去不到 400 字节。
 *
 * 为什么不去读 Flash：
 *   历史数据在 RAM 环形缓冲里已经有一份（Hist_Get 就是读这份）。
 *   读 RAM 是几十纳秒，读 W25Q64 要走 SPI 时序；而且擦除扇区那
 *   45~400ms 里 CPU 连指令都取不到 —— 屏幕会当场卡死。
 * ===================================================================== */
#define WAVE_PAGES   6                              /* 占用第 0~5 页 */
#define WAVE_W       128
#define WAVE_H       (WAVE_PAGES * 8)               /* 48 像素高 */

/* 768 字节。放静态区不放栈上：UI 任务栈只有 1280 字节，
 * 这么大一块放栈里必溢出（第 320 个字的位置就是栈底）。 */
static uint8_t  s_wave[WAVE_PAGES * WAVE_W];
static int16_t  s_wv[HIST_KEEP];                    /* 每条的值，50 × 2 = 100 字节 */
static uint8_t  s_wave_which = 0;                   /* 0=温度 1=湿度，KEY2 切换 */
static uint32_t s_wave_sig   = 0;                   /* 数据指纹：没变就不重画 */

#define WV_BAD  0x7FFF                              /* 这个点无效（那一路读失败） */

/* 点一个像素：y 的第 3~5 位选页，低 3 位选页内行 */
static void Wave_Pixel(uint8_t x, uint8_t y)
{
    if (x >= WAVE_W || y >= WAVE_H) return;
    s_wave[(y >> 3) * WAVE_W + x] |= (uint8_t)(1u << (y & 7));
}

/* Bresenham 画线：只用整数加减，没有除法、没有浮点。
 * 屏幕上任意两点之间画直线，这就是最经典的算法。 */
static void Wave_Line(int x0, int y0, int x1, int y1)
{
    int dx = (x1 > x0) ? (x1 - x0) : (x0 - x1);
    int dy = (y1 > y0) ? (y1 - y0) : (y0 - y1);
    int sx = (x0 < x1) ? 1 : -1;
    int sy = (y0 < y1) ? 1 : -1;
    int err = dx - dy;

    for (;;) {
        Wave_Pixel((uint8_t)x0, (uint8_t)y0);
        if (x0 == x1 && y0 == y1) break;
        {
            int e2 = err * 2;
            if (e2 > -dy) { err -= dy; x0 += sx; }
            if (e2 <  dx) { err += dx; y0 += sy; }
        }
    }
}

/* 画波形页。数据没变就直接返回，省掉 6 次 I2C 大块传输（约 17ms）。 */
static void UI_DrawWave(void)
{
    uint8_t  n = Hist_Count();
    uint8_t  i, p;
    int16_t  vmin = 0x7FFF, vmax = -0x7FFF;
    uint32_t sig;
    char     a[10], b[10], info[LINE_CHARS + 1];

    /* 指纹：最新序号 + 显示的是哪条曲线。
     * 换页时外面会把 s_wave_sig 清零，强制重画一次。 */
    sig = Hist_LatestSeq() * 31u + (uint32_t)s_wave_which + n;
    if (sig == s_wave_sig) return;
    s_wave_sig = sig;

    memset(s_wave, 0, sizeof s_wave);

    /* 先取一遍数据，算出这张图的上下限（自动缩放） */
    for (i = 0; i < n && i < HIST_KEEP; i++) {
        HistItem it;

        if (!Hist_Get(i, &it) || !(it.flag & HIST_F_TH)) {
            s_wv[i] = WV_BAD;                       /* 这一条没采到温湿度 */
            continue;
        }
        s_wv[i] = (s_wave_which == 0) ? it.temp : (int16_t)it.humi;

        if (s_wv[i] < vmin) vmin = s_wv[i];
        if (s_wv[i] > vmax) vmax = s_wv[i];
    }

    LCD_ClearLine(0, 6);                            /* 先擦掉旧的说明行 */

    if (n < 2 || vmin == 0x7FFF) {
        LCD_PrintString(0, 6, "NEED 2+ DATA");
        return;
    }

    /* 所有点都一样高（比如传感器卡死）时，撑开 ±0.5℃，避免除零 */
    if (vmax - vmin < 10) {
        vmin = (int16_t)(vmin - 5);
        vmax = (int16_t)(vmax + 5);
    }

    /* 逐段画线：x 按条数均分到 0~127，y 按 (值-最小)/(最大-最小) 映射到 0~47。
     * 注意 y 要翻转：屏幕 y 越大越靠下，数值越大应该越靠上。 */
    for (i = 1; i < n && i < HIST_KEEP; i++) {
        int x0, x1, y0, y1;

        if (s_wv[i - 1] == WV_BAD || s_wv[i] == WV_BAD) continue;  /* 断点不连线 */

        x0 = ((int)(i - 1) * (WAVE_W - 1)) / (n - 1);
        x1 = ((int)i       * (WAVE_W - 1)) / (n - 1);
        y0 = (WAVE_H - 1) - ((int)(s_wv[i - 1] - vmin) * (WAVE_H - 1)) / (vmax - vmin);
        y1 = (WAVE_H - 1) - ((int)(s_wv[i]     - vmin) * (WAVE_H - 1)) / (vmax - vmin);

        Wave_Line(x0, y0, x1, y1);
    }

    /* 一页一页刷（OLED 页地址模式不能跨页连续写） */
    for (p = 0; p < WAVE_PAGES; p++)
        LCD_Blit(p, 0, &s_wave[p * WAVE_W], WAVE_W);

    /* 底部说明：T=温度 H=湿度，后面是这张图的上下限 */
    Fmt1(a, sizeof a, vmin);
    Fmt1(b, sizeof b, vmax);
    snprintf(info, sizeof info, "%c%s-%s %up",
             (s_wave_which == 0) ? 'T' : 'H', a, b, (unsigned)n);
    LCD_PrintString(0, 6, info);
}

/* ---------- 把 g_line 画到屏上 ----------
 * 只有"这一行内容变了"才重画。0.96 寸屏是 I2C 的，画 16 个字符
 * 要走 32 次 I2C 传输；数据变化很慢，大部分行每一帧都一样，
 * 跳过它们能省掉 80% 的总线时间，翻页更跟手。 */
static void UI_Draw(void)
{
    static const uint8_t ytab[UI_LINES] = {0, 2, 4, 6};
    uint8_t i;

    if (g_page != g_shown_page) {          /* 换页：整屏清一次，清掉残字 */
        LCD_Clear();
        for (i = 0; i < UI_LINES; i++) g_cache[i][0] = '\0';
        g_shown_page = g_page;
        s_wave_sig   = 0;                  /* 强制波形页重画一次 */
    }

    /* 波形页不走"4 行文字"那套，单独画 */
    if (g_page == PAGE_WAVE) {
        UI_DrawWave();
        return;
    }

    for (i = 0; i < UI_LINES; i++) {
        if (strcmp(g_line[i], g_cache[i]) != 0) {
            LCD_ClearLine(0, ytab[i]);     /* 先补空格，防止新内容比旧的短 */
            LCD_PrintString(0, ytab[i], g_line[i]);
            strncpy(g_cache[i], g_line[i], LINE_CHARS);
            g_cache[i][LINE_CHARS] = '\0';
        }
    }
}

static void UI_Refresh(void)
{
    Sensor_Get(&s_snap);                   /* 先拷快照，拼页时不再碰共享变量 */

    /* g_esp_diag 由 ESP 任务在写，这里整体拷一份再画，
     * 免得画到一半被改成"半个字符串"。60 字节，1 微秒的事。 */
    taskENTER_CRITICAL();
    memcpy(&s_diag, (const void *)&g_esp_diag, sizeof(ESP_Diag));
    taskEXIT_CRITICAL();

    UI_BuildPage();
    UI_Draw();
}

/* =====================================================================
 * 四、上报：一条历史 = 一次上报
 * ---------------------------------------------------------------------
 * v29 的核心变化：只有一条队列，不再分"实时/补发"两种模式。
 *
 *   seq ≤ g_sent_seq   → 云端已经确认收下（等到 SEND OK 才推进）
 *   seq = g_sent_seq+1 → 下一条要发的
 *   Hist_LatestSeq()   → 最新存下来的
 *
 * 在线时是"存一条报一条"（v33：50 秒一次，不管值变没变），
 * 断网积压后重连是"10 秒一条"追平 —— 两者用的是同一段代码。
 * ===================================================================== */

/* v30：上报速率整形（60 秒滑动窗口）
 *
 * 为什么非要有这一层：平台流控是会"关禁闭"的 —— 一旦判你上报过快，
 * 整台设备 30 分钟连不上，比丢几条数据严重得多。
 * 光靠 BACKFILL_GAP_MS 只能约束"补发"，万一队列算法哪天算错、
 * 一次冒出几百条待发，还是会把设备送进去。
 *
 * 这里卡在最后一关：任意 60 秒内最多放行 PUB_BUDGET_PER_MIN 条。
 * 正常上报 50 秒一条，连零头都用不到；补发时 10 秒一条，6 条/分也远低于 30。 */
static uint32_t g_win_start = 0;
static uint16_t g_win_cnt   = 0;

static uint8_t Rate_Allow(void)
{
    uint32_t now = HAL_GetTick();

    if ((now - g_win_start) >= 60000UL) {   /* 窗口翻篇，重新计数 */
        g_win_start = now;
        g_win_cnt   = 0;
    }
    if (g_win_cnt >= PUB_BUDGET_PER_MIN) return 0;   /* 这一分钟先停手 */

    g_win_cnt++;
    return 1;
}

/* =====================================================================
 * v47：生成"本轮补发哪几条"的清单（取 Flash 里现存的最近 N 条）
 * ---------------------------------------------------------------------
 * 输入 latest = 当前最新那条的 seq（不是欠账条数！）
 *
 * 【为什么推倒重写】
 *   v33 那套是"从最老的欠账开始，等步长抽 5 个点"。在 ThingsCloud
 *   时代积压最多几十条、RAM 和 Flash 都装得下，所以没问题。但现在：
 *     · 补发全量（PUB_SAMPLE_N = 256），不再抽稀；
 *     · Flash 只有 256 格，断网超过 21 分 20 秒就会滚动覆盖。
 *
 *   老算法在超长断网时会"两头都亏"。举例：断网 30 分钟攒 360 条，
 *   欠账起点 = 101，latest = 460，而 Flash 里只剩 205~460：
 *       step = 360/256 = 1 → 清单是 101,102,...,356
 *       101~204 早被覆盖 → 找不到，跳过（104 个空号）
 *       357~460 压根没进清单 → 最新 8.7 分钟的数据不发
 *       补发完 g_sent_seq 跳到 460 → 357~460 被标成"已发"，永久丢失
 *   结果云端只拿到中间一段，尾巴反而缺了。
 *
 * 【现在的规则】
 *   起点 = latest - (Flash 深度 - 1)，即"Flash 里还能查到的第一条"。
 *   清单范围永远和 Flash 的 256 格对齐，一个空号都不会数到。
 *   断网再久，保证发的是"最近 256 条"，而不是"最老的 256 条"。
 *
 *   断网不足 256 条时，latest-255 会小于欠账起点，这时用欠账起点
 *   （已经确认过的绝不能重发）。
 *
 * 【还抽稀吗】
 *   不抽了。256 条 × 1 秒 = 4 分 16 秒，巴法云不限流，全发更简单。
 *   PUB_SAMPLE_N = 256 就是"全发"，分段抽稀代码已删除。
 * ===================================================================== */
static void Plan_Backfill(uint32_t latest)
{
    uint32_t depth = (uint32_t)HIST_SECTOR_CNT * HIST_PER_SECTOR;  /* 256 */
    uint32_t start, s;

    g_bf_n = 0;
    g_bf_i = 0;
    if (latest <= g_sent_seq) return;

    /* Flash 里现存最老的那条（覆盖之后就是 latest-255） */
    start = (latest > depth - 1) ? (latest - (depth - 1)) : 1;

    /* 不能越过已经确认过的水位，否则会重发 */
    if (start <= g_sent_seq) start = g_sent_seq + 1;

    for (s = start; s <= latest && g_bf_n < PUB_SAMPLE_N; s++)
        g_bf_seq[g_bf_n++] = s;
}

/* ts 是"这条数据是哪一秒采的"，跟数值一起走。
 * 云端按"收到时刻"打点，补发时网页上会看到一串挤在一起的点，
 * 但导出 CSV 后按 ts 列排序，时间轴就是准的 —— 这就是选 B 方案的原因。
 *
 * v48 增加 off 字段：1 = 这条是断网期间采的（当时周期已降到 10 秒）。
 * 看板靠它直接标出"哪一段是断网期"，不用再拿 ts 间隔去猜。
 * 报文从 76 字节涨到约 84 字节，g_json 有 160，余量足够。 */
static void BuildJson(char *out, int n, int32_t t, int32_t h,
                      int32_t p, int32_t r, uint32_t ts, uint8_t flag)
{
    snprintf(out, n,
             "{\"temperature\":%.1f,\"humidity\":%.1f,"
             "\"pitch\":%.1f,\"roll\":%.1f,\"ts\":%lu,\"off\":%u}",
             t / 100.0f, h / 100.0f, p / 100.0f, r / 100.0f,
             (unsigned long)ts,
             (unsigned)((flag & HIST_F_OFFLINE) ? 1U : 0U));
}

/* 每次 ESP 任务跑一趟就调一次（10ms）。整段非阻塞：
 * 发出去就返回，下一趟再来收结果。
 *
 * ---------- v33 状态约定（看代码前先记住这四条） ----------
 *   g_sent_seq   云端已确认收到的最后一条（没收到 SEND OK 绝不推进）
 *   pending      latest - g_sent_seq，还欠多少条
 *   g_bf_on=1    正在执行"重连补发计划"，此刻 Q 显示剩余点数、计数记 BF
 *   g_bf_on=0    正常上报，Q 显示 pending、计数记 REP
 *
 * v31 的 Q/BF 乱跳，根子是三个：
 *   ① 掉线时把计划清零，重连又重排 → Q 从 3 跳回 5，BF 从头再数；
 *   ② 5 条全发完才一次性推进 g_sent_seq → 中途掉线已发的点会重发，BF 重复计；
 *   ③ 推进 g_sent_seq 之后没重算 pending → 补完最后一条还按"还欠 50 条"处理，
 *      多发一条、gap 也算错。
 * 这一版三条都改掉了，对应下面标了 v33 的三处。 */
static void Report_Service(void)
{
    HistItem it;
    uint32_t now, latest, oldest, pending, gap;
    uint8_t  res;

    now    = HAL_GetTick();
    latest = Hist_LatestSeq();
    oldest = Hist_OldestSeq();

    /* ---------- ① 还欠多少条 ---------- */
    pending = (latest > g_sent_seq) ? (latest - g_sent_seq) : 0;

    /* ---------- ② 收上一包的结果 ---------- */
    if (g_pub_wait) {
        res = MQTT_TakePubResult();

        if (res == 1) {
            g_pub_wait = 0;

            /* v33：成功一条就把水位推进到这一条，不再等 5 条全发完。
             * 中途掉线、重连续发时不会重发已经上云的点，BF 也不会重复计数。 */
            if (g_bf_on && g_bf_i < g_bf_n) {
                g_sent_seq = g_bf_seq[g_bf_i];
                g_bf_i++;
                if (g_bf_i >= g_bf_n) {
                    /* 5 个点发完 → 水位跳到本轮终点。
                     * 41~50 里没抽中的那几条不再补，但它们在 RAM/Flash 里，
                     * OLED 第 6 页照样翻得到。 */
                    g_sent_seq = g_bf_end;
                    g_bf_on    = 0;
                    g_bf_n     = 0;
                    g_bf_i     = 0;
                }
            } else {
                g_sent_seq = g_pub_seq;        /* 顺序模式 */
            }

            if (g_bf_left) {
                g_bf_left--;
                if (g_esp_diag.pub_bf < 9999) g_esp_diag.pub_bf++;
            } else {
                if (g_esp_diag.pub_rep < 9999) g_esp_diag.pub_rep++;
            }

            /* v34：水位一变就写进 BKP（吃 VBAT，掉电不丢）。
             * 写在 pending 重算之前，保证"发成功了就记住"，掉电最多重发一条。 */
            Clock_BkpSaveWm(g_sent_seq);

            /* v33：g_sent_seq 变了，pending 必须立刻重算。
             * 旧代码一直用 ① 那份旧值（还是 50），所以补完最后一条时
             * "还有没有要发"和 gap 全判断错，会凭空多发一条。 */
            pending = (latest > g_sent_seq) ? (latest - g_sent_seq) : 0;

        } else if (res == 2 || (now - g_pub_tick) >= PUB_TIMEOUT_MS) {
            /* 失败：水位一步不动，2 秒后重发同一条 —— 断网不丢数据全靠这句 */
            g_pub_wait = 0;
            g_pub_next = now + PUB_RETRY_MS;
        } else {
            return;                        /* 还在发，等下一趟 */
        }
    }

    /* ---------- ③ 掉线：**保留**补发计划 ---------- */
    if (!g_mqtt_connected) {
        g_was_online = 0;
        /* v33：不清 g_bf_n / g_bf_i / g_bf_left。
         * 旧代码一掉线就清零，重连后又重新规划 —— Q 从 3 跳回 5、
         * BF 从头再数一遍，这就是"联网后 Q 和 BF 乱跳"的根。
         * 计划留着，重连后从 g_bf_i 接着发。 */
        if (g_bf_on && g_bf_i < g_bf_n)
            g_esp_diag.q_pending = (uint16_t)(g_bf_n - g_bf_i);
        else
            g_esp_diag.q_pending = (pending > 9999) ? 9999 : (uint16_t)pending;
        return;
    }

    /* ---------- ④ 刚连上：排补发计划 ---------- */
    if (!g_was_online) {
        g_was_online = 1;
        g_pub_next   = now;            /* 第一条立刻发，不等 10 秒 */

        /* v47：判断"上一轮的计划还能不能接着用"。
         *
         * 老逻辑只看 g_bf_i < g_bf_n 就接着发。但掉线期间数据还在采、
         * 还在往 Flash 写，计划里的 seq 可能已经被覆盖掉了。
         * 如果闷头接着发，每个点都会"找不到 → 跳过"，一路跳完，
         * 水位跳到终点 —— 整批白丢，而且看不出任何异常。
         *
         * 所以先拿当前这个点去查一下：查得到就接着发，查不到就重排。
         * 只在"计划未完成时重连"才会查这一次（9ms），不频繁。 */
        {
            uint8_t keep = 0;

            if (g_bf_on && g_bf_i < g_bf_n) {
                HistItem probe;
                keep = Hist_FindCopy(g_bf_seq[g_bf_i], &probe);
            }

            if (!keep) {
                g_bf_end  = latest;    /* 本轮终点 = 此刻最新那条 */
                /* v47：传 latest 而不是 pending —— 清单要按"Flash 现存范围"
                 * 取点，不能按"欠账条数"从头数（详见 Plan_Backfill 注释）。 */
                Plan_Backfill(latest);
                g_bf_on   = (g_bf_n > 0) ? 1 : 0;
                g_bf_left = g_bf_n;
            }
            /* keep=1：上一轮计划还有效，从 g_bf_i 接着发，绝不重排 */
        }
    }

    /* ---------- ⑤ 屏幕上 Q 显示什么 ---------- */
    if (g_bf_on && g_bf_i < g_bf_n)
        g_esp_diag.q_pending = (uint16_t)(g_bf_n - g_bf_i);   /* 还剩几个点 */
    else
        g_esp_diag.q_pending = (pending > 9999) ? 9999 : (uint16_t)pending;

    /* ---------- ⑥ 还有没发的吗 ---------- */
    if (!(g_bf_on && g_bf_i < g_bf_n) && pending == 0) return;

    /* 补发计划内 → 10 秒一条；顺序追平且积压 >1 → 也 10 秒；
     * 只有"刚存进来的那一条"才立刻发（做到存一条报一条）。 */
    if (g_bf_on && g_bf_i < g_bf_n) gap = BACKFILL_GAP_MS;
    else                            gap = (pending > 1) ? BACKFILL_GAP_MS : 0;

    if ((int32_t)(now - g_pub_next) < 0) return;

    /* ---------- ⑦ 取一条发出去 ---------- */
    {
        uint32_t want = (g_bf_on && g_bf_i < g_bf_n)
                        ? g_bf_seq[g_bf_i]
                        : (g_sent_seq + 1);

        if (!Hist_FindCopy(want, &it)) {
            if (g_bf_on && g_bf_i < g_bf_n) {
                /* 这个点被环形缓冲挤掉了（离线太久）：跳过，绝不卡死 */
                g_bf_i++;
                if (g_bf_i >= g_bf_n) {
                    g_sent_seq = g_bf_end;
                    g_bf_on    = 0;
                    g_bf_n     = 0;
                    g_bf_i     = 0;
                }
                return;
            }

            /* 顺序模式：这一条被挤掉了，跳到最老的一条继续 */
            if (oldest == 0 || oldest > latest) return;
            g_sent_seq = oldest - 1;
            return;
        }
    }

    BuildJson(g_json, sizeof g_json,
              it.temp, it.humi, it.pitch, it.roll, it.ts, it.flag);

    /* 最后一道闸门：这一分钟额度用完了先停手，数据不会丢 */
    if (!Rate_Allow()) {
        g_pub_next = now + BACKFILL_GAP_MS;
        return;
    }

    if (MQTT_Publish(g_json)) {
        g_pub_seq  = it.seq;
        g_pub_wait = 1;
        g_pub_tick = now;
        g_pub_next = now + gap;            /* 预约下一包的允许时刻 */
    } else {
        g_pub_next = now + 50;             /* 状态机忙，50ms 后再来 */
    }
}

/* =====================================================================
 * 四点五、独立看门狗（v49 新增）
 * =====================================================================
 *
 * 【为什么要装看门狗】
 *   现在四个任务互相配合：Modbus 采数据、ESP 发数据、HIST 存 Flash。
 *   只要有一个卡死（I2C 总线被拉死、ESP 模块不回话、Flash 忙等超时），
 *   整个系统就"活着但不动了" —— 屏幕还在、灯还亮，数据却再也不涨。
 *   这种状态现场很难发现，往往要等到第二天看云端没数据才知道。
 *   看门狗的作用就是：卡住超过几秒，硬件直接把自己重启一遍。
 *
 * 【为什么用 IWDG 而不是 WWDG】
 *   IWDG 靠内部 LSI（约 40kHz）独立振荡，就算主时钟跑飞、PLL 失锁、
 *   时钟配置写错，它照样在数数，是"最后一道保险"。
 *   WWDG 用的是 APB1 时钟，主时钟挂了它自己也挂了，等于白装。
 *   代价：IWDG 一旦启动就停不下来（只能复位），所以喂狗节奏必须可靠。
 *
 * 【为什么不用 HAL_IWDG_Init】
 *   这个工程的 Drivers 目录里没有 stm32f1xx_hal_iwdg.c（CubeMX 当初没勾
 *   HAL_IWDG_MODULE_ENABLED），为了 15 行初始化去改 Keil 工程加文件不划算。
 *   直接写寄存器，就三句：KR 写 0xCCCC 启动、0x5555 解锁、0xAAAA 喂狗。
 *
 * 【超时算账】
 *   LSI 手册只保证 30~60kHz，实际按 40kHz 算，但三种情况都要能活：
 *     预分频 64（PR=4）→ 计数频率 = LSI / 64
 *       LSI 30kHz → 468Hz  → 1 格 2.13ms → 2500 格 = 5.3 秒
 *       LSI 40kHz → 625Hz  → 1 格 1.60ms → 2500 格 = 4.0 秒
 *       LSI 60kHz → 937Hz  → 1 格 1.07ms → 2500 格 = 2.7 秒
 *   最坏 2.7 秒就复位，所以喂狗间隔取 200ms，留 13 倍余量。
 *   （反过来看：真卡死了，2.7~5.3 秒内一定会重启，够快。）
 *
 * 【喂狗策略 —— 这一条最关键】
 *   不是"哪个任务闲着就喂一口"，而是"四个任务都还在动才喂"。
 *   每个任务在自己的循环里把 s_hb[id] 加一；看门狗任务每 200ms 检查一遍，
 *   四个计数全都变过才喂一次。只要有一个任务卡死，立刻停止喂狗。
 *
 *   为什么不能"随便找个任务喂"：
 *     如果让 ESP 任务喂，ESP 自己活着、HIST 死了，看门狗永远不动作；
 *     反过来 ESP 死了 HIST 活着也一样。必须交叉检查才有意义。
 *
 * 【为什么看门狗任务优先级最低（0）】
 *   它是"最后才有资格跑"的那个。如果高优先级任务疯狂空转不让出 CPU，
 *   看门狗任务根本轮不到，自然也喂不上 —— 这恰恰是我们要的结果：
 *   CPU 被霸占 = 系统不正常 = 应该复位。
 *
 * 【什么时候启动】
 *   在"看门狗任务"内部启动（Wdg_Start 在 Task_WDG 的第一句），不在 main 里。
 *   两个原因：
 *     ① 任务万一没建出来（堆不够，xTaskCreate 静默失败），就没有人喂狗，
 *        板子会 4 秒重启一次无限循环，而且屏幕上毫无线索 —— 那是最坏的结果。
 *        放在任务内部，建不出来就干脆没有看门狗，系统退化成 v48 照常跑。
 *     ② 早启动的那零点几秒本来也没意义，开机流程里有 3 秒等晶振的空窗，
 *        那段时间反正设不了防（见下一条）。
 *
 * 【开机那几秒为什么不设防】
 *   Clock_Init 里等 32.768kHz 晶振起振最多要 3 秒，而 LSI 偏快时
 *   看门狗 2.7 秒就咬人了，要是在最开头就启动，会变成"开机就无限重启"。
 *   那 3 秒它内部有超时兜底，不会真卡死，不设防可以接受。
 * ===================================================================== */

/* 喂一口。就一句寄存器写，几个时钟周期，随时可以调。 */
static void Wdg_Feed(void)
{
    if (s_wdg_on) IWDG->KR = 0xAAAA;
}

/* 启动看门狗。只允许调一次，重复调直接返回（IWDG 启动后再写 PR/RLR
 * 必须先解锁，重复初始化没有意义）。 */
static void Wdg_Start(void)
{
    if (s_wdg_on) return;

    /* 调试器一暂停就让 IWDG 也停住。
     * 不设这一位的话，在 Keil 里打个断点、或者单步停住，2.7~5.3 秒后
     * 板子就自己复位了，根本没法调 —— 这是新手装看门狗后最常踩的坑。
     * 注意：只在"调试器接管"时有效，脱机运行照样正常计时。 */
    DBGMCU->CR |= DBGMCU_CR_DBG_IWDG_STOP;

    IWDG->KR  = 0xCCCC;      /* 0xCCCC = 启动 IWDG（LSI 同时被强制打开） */
    IWDG->KR  = 0x5555;      /* 0x5555 = 允许修改 PR / RLR */
    IWDG->PR  = 4;           /* 预分频 64（0=/4 1=/8 2=/16 3=/32 4=/64 …） */
    IWDG->RLR = WDG_RELOAD;
    while (IWDG->SR != 0) { }/* 等 PVU / RVU 清零，新参数才算生效 */
    s_wdg_on = 1;
    Wdg_Feed();
}

/* 开机查一次"上次是不是被看门狗咬的"，顺便把计数加一。
 *
 * 必须在 Clock_Init 之后调：读 BKP->DR6 要先开 PWR/BKP 时钟，
 * 那是 Clock_Init 里做的。放在前面读出来是 0。
 * RCC->CSR 的复位标志读一次就清（RMVF），否则下次开机还会看到旧标志。 */
static void Wdg_CheckReset(void)
{
    if (RCC->CSR & RCC_CSR_IWDGRSTF) {          /* bit29：上次是 IWDG 复位 */
        s_wdg_rst = (uint8_t)(BKP->DR6 + 1U);
        if (s_wdg_rst == 0) s_wdg_rst = 1;      /* 255 再加一就回 0，别显示 0 次 */
        BKP->DR6  = s_wdg_rst;
    } else {
        s_wdg_rst = (uint8_t)BKP->DR6;
    }
    RCC->CSR |= RCC_CSR_RMVF;                   /* 清掉所有复位标志 */
}

/* ---- 任务 5：看门狗（优先级 0，200ms 一轮） ----
 * 逐个检查四个任务的心跳有没有在动，全都在动才喂狗。
 * 每个任务给不同的宽限时间，按它"最慢多久一定会心跳一次"来定：
 *   ESP  10ms 一轮          → 500ms 足够
 *   MB   300ms 一轮，但读从站失败时内部最多耗 500ms → 给 2500ms
 *   UI   250ms 刷屏          → 3000ms
 *   HIST 采集周期 5/10 秒，但 Hist_WaitSlot 每秒醒一次 → 3000ms
 * 宽限时间宁可给大一点：误复位比晚复位更讨厌。 */
static void Task_WDG(void *arg)
{
    /* v50：ESP 的宽限从 500ms 放宽到 1500ms。
     *
     * 原因是 OTA：擦一个 W25Q64 扇区要 45~400ms，这段时间整个任务
     * 卡在 SPI 等待里，心跳自然就晚了。500ms 的门限会把正常升级
     * 误判成"任务死了"，升到一半被看门狗打断。
     *
     * 1500ms 依然足够灵敏 —— 平时这个任务 10ms 就转一圈，
     * 真卡死了一秒半内照样会被抓到。 */
    const uint32_t limit[HB_NUM] = { 1500U, 2500U, 3000U, 3000U };
    uint32_t last_cnt [HB_NUM];
    uint32_t last_seen[HB_NUM];
    uint32_t now;
    uint8_t  i, all_alive;

    (void)arg;

    /* 看门狗在这里启动，而不是在 main 里 —— 这一点很关键。
     *
     * 如果放在 main 里启动，万一这个任务因为堆不够没建出来（xTaskCreate
     * 失败是静默返回的，不会报错），那就没人喂狗，板子会"4 秒重启一次"
     * 无限循环，而且屏幕上什么线索都没有，非常难查。
     *
     * 放在任务内部：任务建出来了才开始计时，建不出来就干脆没有看门狗，
     * 系统照常跑（退化成 v48 的行为），属于"坏也坏得轻"。
     * 代价是开机那零点几秒不设防，可以接受。 */
    Wdg_Start();

    for (i = 0; i < HB_NUM; i++) {
        last_cnt [i] = s_hb[i];
        last_seen[i] = HAL_GetTick();
    }

    for (;;) {
        now = HAL_GetTick();
        all_alive = 1;

        for (i = 0; i < HB_NUM; i++) {
            if (s_hb[i] != last_cnt[i]) {        /* 心跳动了 → 记下时刻 */
                last_cnt[i]  = s_hb[i];
                last_seen[i] = now;
            }
            if ((now - last_seen[i]) > limit[i]) {
                all_alive = 0;                   /* 这个任务超时没动静 */
            }
        }

        if (all_alive) Wdg_Feed();               /* 有一个没动静就不喂，等它复位 */

        /* v53：借这个 200ms 的固定节拍采一次诊断数据。
         * 为什么放这里而不是 UI 任务里：UI 现在被按键左右，醒来时刻不规律，
         * 拿它当计时基准算百分比会飘。看门狗是雷打不动的 200ms，最稳。
         * Diag_Sample 内部不满 1 秒就直接返回，不阻塞，不影响喂狗。 */
        Diag_Sample();

        vTaskDelay(pdMS_TO_TICKS(WDG_TASK_MS));
    }
}

/* =====================================================================
 * 五、四个任务
 * ===================================================================== */
/* ---- 任务 1：ESP 联网（优先级 4，10ms 一轮） ----
 * 状态机本身不阻塞，每次只推进一小步：发一条指令，或者看看应答到了没。
 * 放最高优先级是因为串口那 512 字节缓冲区太小，必须及时抽干。 */
/* =====================================================================
 * v55：执行云端下发的命令
 * ---------------------------------------------------------------------
 * 命令的"收"发生在 esp8266_mqtt.c 的字节解析里（只登记，不执行），
 * 这里负责"做"。分开的理由很实在：
 *
 *   ① 改 IP 要擦 W25Q64，最长卡 400ms。在收包现场做，那 400ms 里
 *      串口中断还在往环形缓冲里灌数据，一满就丢字节、数据流错位。
 *   ② 重启更不能在半截解析里做。
 *
 * 所以判断顺序是"先问忙不忙，再把命令取走"：
 * 反过来写就把命令吞了 —— 取出来一检查发现忙，又不执行，
 * 那条命令就永久消失了，用户还以为设备没反应。
 * ===================================================================== */
static void Esp_HandleCmd(void)
{
    char    arg[20];
    uint8_t cmd;

    /* 正在跟 ESP 收发（等 '>' / 等 SEND OK / 等 CONNACK）就先不动。
     * 命令躺在单槽里，下一轮 10ms 后再来 —— 不会丢。 */
    if (ESP8266_MQTT_Busy()) return;

    cmd = MQTT_TakeCmd(arg, sizeof arg);

    switch (cmd) {
    case MQTT_CMD_REBOOT:
        /* 先让串口把最后几字节吐完再复位。
         * 115200 下 320 字节的发送缓冲约需 28ms，给 40ms 足够；
         * 否则"重启"这条命令的应答还没出去，人就以为它没收到。 */
        ESP_Diag_SetResp("CMD REBOOT");
        vTaskDelay(pdMS_TO_TICKS(40));
        NVIC_SystemReset();
        break;                                  /* 不会走到 */

    case MQTT_CMD_OTA:
        /* v56：先把屏幕切到升级页。
         * 命令是通过公网 MQTT 进来的，人可能正停在第 1 页或配置页上，
         * 不切页就完全看不见 OTA 在跑 —— 板子明明在下载，看起来却是"没反应"。 */
        g_force_page = PAGE_OTA;

        /* 地址还没落盘就先挂起，等 Task_Hist 写完自动开始（见 Task_ESP 里那段）。
         * 为什么不当场落盘：这个任务不能碰 W25Q64，理由见 ota.c 的注释。
         *
         * 这个坑很隐蔽，但一测就中：
         *   ip=新地址 → 只改 RAM（dirty=1）
         *   → 立刻 ota → 下载期间 Task_Hist 不写 Flash
         *   → 升级成功重启 → 新地址没落盘 → 设备退回旧地址
         * 屏幕上的表现是"OTA OK，但重启后 IP 又变回去了"。 */
        if (Ota_CfgDirty()) {
            s_ota_req      = 1;
            s_ota_req_tick = HAL_GetTick();
            ESP_Diag_SetResp("OTA WAIT");
            break;
        }
        s_ota_req = 0;
        /* 和第 9 页按 K2 完全同一条路，不另开分支 ——
         * 两条路各写一遍，迟早有一边被改漏。 */
        ESP_Diag_SetResp("CMD OTA");
        Ota_Start();
        break;

    case MQTT_CMD_SETIP:
        /* 立刻校验并生效（RAM），擦 Flash 落盘这一步交给 Task_Hist ——
         * 这个任务不能碰 W25Q64，原因见 ota.c 里 Ota_SetServerIp 的注释。
         * 所以屏幕上第 9 页的地址立刻就是新的，掉电前最多有 5~10 秒
         * 还没写入 Flash（这段时间里升级照常能用，只是下次开机会退回旧值）。 */
        if (!strcmp(arg, "default")) {
            /* ip=default：恢复头文件里写死的地址，顺手把配置区擦掉。
             * 走的是同一条命令通道（MQTT 走公网，和局域网地址无关），
             * 所以就算把地址改成了一个根本不存在的地方，也还能救回来。 */
            Ota_CfgReset();
            ESP_Diag_SetResp("IP DEFAULT");
        } else if (Ota_SetServerIp(arg)) {
            ESP_Diag_SetResp("IP SET OK");
        } else {
            /* IP 格式不对（如 "1.2.3" / "256.1.1.1"）：保持原地址不动，
             * 第 9 页还是老 IP —— 这就是"没生效"的现场证据。 */
            ESP_Diag_SetResp("IP BAD");
        }
        break;

    default:
        break;
    }
}

static void Task_ESP(void *arg)
{
    (void)arg;
    for (;;) {
        s_hb[HB_ESP]++;          /* v49：告诉看门狗"我还活着" */

        /* v50：OTA 下载期间，串口交给 Ota_Poll() 独占。
         *
         * 为什么不能两个都跑：ESP8266_MQTT_Task() 会按行解析串口数据，
         * 而固件包是二进制，被它啃一遍就全毁了。同一时刻只能有一个
         * "读串口的人"，这里做个二选一。
         *
         * 下载期间也不上报 —— 连接都被拿去做 HTTP 了，
         * Report_Service 再往里塞数据只会互相打架。 */
        if (Ota_Active()) {
            Ota_Poll();
        } else {
            ESP8266_MQTT_Task();
            Esp_HandleCmd();     /* v55：执行云端下发的一条命令（没有就立刻返回） */

            /* v56：挂起的 ota —— 地址一落盘完就自动开始。
             * 于是"改 IP + 立刻发 ota"只要发一次，不用盯着屏幕上那个 W 等成 S。
             * 20 秒还没落盘成功就不再等了：那说明 W25Q64 擦写真有问题，
             * 屏幕上留一句 CFG SAVE NG，比无限期挂着好查。 */
            if (s_ota_req) {
                if (!Ota_CfgDirty()) {
                    s_ota_req = 0;
                    ESP_Diag_SetResp("CMD OTA");
                    Ota_Start();
                } else if ((HAL_GetTick() - s_ota_req_tick) > 20000UL) {
                    s_ota_req = 0;
                    ESP_Diag_SetResp("CFG SAVE NG");
                }
            }

            Report_Service();
        }

        vTaskDelay(pdMS_TO_TICKS(ESP_TASK_MS));
    }
}

/* ---- 任务 2：Modbus 采集（优先级 3，300ms 读一个从站） ----
 * 从站掉线时最多等 500ms，但这 500ms 里任务是用 vTaskDelay(1) 在睡的，
 * 不是空转 —— 所以屏幕、按键、ESP 全都照常。
 *
 * 这一点正是 v28 相比 v27 最实在的收获：
 * v27 那 500ms 是"CPU 被一个 while 循环占着"，屏幕整整卡半秒；
 * 现在同样的 500ms，别的任务该干嘛干嘛。 */
static void Task_Modbus(void *arg)
{
    TH_Data    th;
    Angle_Data ang;

    (void)arg;
    for (;;) {
        s_hb[HB_MB]++;           /* v49：心跳。读从站失败时内部会阻塞 500ms，
                                  * 心跳就晚一拍，所以看门狗给它的宽限是 2500ms */
        if (g_turn == 0) {
            Sensor_PutTH(Modbus_ReadTempHumi(&th), &th);
            g_turn = 1;
        } else {
            Sensor_PutAngle(Modbus_ReadAngle(&ang), &ang);
            g_turn = 0;
        }
        vTaskDelay(pdMS_TO_TICKS(MB_TASK_MS));
    }
}

/* ---- 任务 3：按键 + 显示（优先级 2，v52：中断唤醒，空闲时不占 CPU） ---- */
static void Task_UI(void *arg)
{
    (void)arg;

    /* 开机先让版本号在屏幕上停 1.2 秒，方便确认烧进去的是哪一版。
     * v27 是用 g_boot_tick 算差值，这里直接 vTaskDelay —— 让出 CPU，
     * 这 1.2 秒里 ESP 和 Modbus 已经在正常干活了。 */
    s_hb[HB_UI]++;               /* v49：这 1.2 秒也算活着，先报一次到 */
    vTaskDelay(pdMS_TO_TICKS(UI_BOOT_HOLD_MS));
    g_disp_tick = HAL_GetTick();

    for (;;) {
        /* ★ 平时就睡在这行上。
         *   - 按键中断 → 立刻醒（返回值 > 0）
         *   - 没人按   → 睡满 250ms 醒来刷屏（返回值 == 0）
         * 这一步替换掉了原来的 vTaskDelay(20)，任务不再空转。
         * 真实的收益是"唤醒次数从 50/s 降到 4/s"（第 10 页的 W 就是它），
         * 而不是空闲率大涨 —— 20ms 轮询一次只花几微秒，
         * 删掉它对 CPU 占用的影响本来就在千分之一量级。 */
        (void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(UI_REFRESH_MS));
        s_hb[HB_UI]++;
        s_ui_wake++;                 /* v53：诊断页的唤醒计数（第 10 页 W） */

        /* v56：云端点了"升级"，屏幕就切到升级页。
         * 放在扫键之前 —— 让人先看到进度，按键逻辑一个字没动。
         * 最多晚 250ms（这次唤醒本来就要到了），相对几秒的擦除+下载可以忽略。 */
        if (g_force_page != 0xFF) {
            g_page = g_force_page;
            g_force_page = 0xFF;
            g_disp_tick  = HAL_GetTick();
            UI_Refresh();
        }

        /* 醒来不一定真有键按着（也可能只是刷屏到点），所以先扫一次；
         * 只要键还在动作就继续 20ms 采一次 ——
         * 消抖（要连采 25ms）和 KEY2 按住连发（要读到"还按着"）
         * 都靠这一段，界面逻辑本身一个字没改。 */
        for (;;) {
            uint8_t k1 = Key_Read(&g_key1, KEY1_PORT, KEY1_PIN, 0);   /* 不允许连发 */
            uint8_t k2 = Key_Read(&g_key2, KEY2_PORT, KEY2_PIN, 1);   /* 允许按住连翻 */

            if (k1) {
                /* KEY1：翻页，9 页循环 */
                g_page = (uint8_t)((g_page + 1) % UI_PAGES);
                if (g_page == PAGE_HIST) {
                    /* 刚进历史页时先显示最新那条，符合"我想看刚才的数据"的直觉 */
                    uint8_t n = Hist_Count();
                    g_hist_view = n ? (uint8_t)(n - 1) : 0;
                }
                g_disp_tick = HAL_GetTick();
                UI_Refresh();                    /* 按下立刻换页，不等 250ms */
            } else if (k2) {
                if (g_page == PAGE_HIST) {
                    /* KEY2 在历史页：翻下一条，到底绕回第一条 */
                    uint8_t n = Hist_Count();
                    if (n) g_hist_view = (uint8_t)((g_hist_view + 1) % n);
                } else if (g_page == PAGE_WAVE) {
                    /* KEY2 在波形页：温度 / 湿度 两条曲线来回切。
                     * 单色屏没法用颜色区分两条线，索性一次只画一条。 */
                    s_wave_which = (uint8_t)(s_wave_which ^ 1u);
                } else if (g_page == PAGE_OTA) {
                    /* v50：KEY2 在升级页 = 开始 / 取消 / 重试。
                     *
                     * 这里直接调 Ota_Start()，没有转手给 ESP 任务。
                     * 它只做三件事：清标志、清串口缓冲、发一条 AT+CIPCLOSE，
                     * 都是原子操作。万一正好打断 ESP 任务的一次解析，
                     * 最坏结果是它超时重连一次，不影响升级本身。 */
                    uint8_t st = Ota_State();
                    if (st == OTA_S_BUSY) {
                        Ota_Abort();                 /* 下载中：取消 */
                    } else if (st == OTA_S_IDLE || st == OTA_S_FAIL) {
                        Ota_Start();                 /* 待机/失败：开始或重试 */
                    }
                    /* OTA_S_OK 阶段正在等重启，按键不理 */
                } else {
                    /* KEY2 在其他页：一键跳回第 1 页，演示时不用一路按过去 */
                    g_page = PAGE_DATA;
                }
                g_disp_tick = HAL_GetTick();
                UI_Refresh();
            }

            /* 250ms 刷屏节拍：按住键不放的时候，屏幕也不能停住不刷 */
            if ((HAL_GetTick() - g_disp_tick) >= UI_REFRESH_MS) {
                g_disp_tick = HAL_GetTick();
                UI_Refresh();
            }

            /* 键松开了（并且电平已稳）就回去睡，不再 20ms 空转 */
            if (!Key_Busy(&g_key1, KEY1_PORT, KEY1_PIN) &&
                !Key_Busy(&g_key2, KEY2_PORT, KEY2_PIN)) break;

            s_hb[HB_UI]++;
            vTaskDelay(pdMS_TO_TICKS(UI_TASK_MS));
        }
    }
}

/* ---- 任务 4：存历史（优先级 1，v33：50 秒一条） ----
 * 写一页 Flash（256 字节）大约 0.7~3ms，这点时间会被更高优先级的任务
 * 随时抢占，别人照常跑。
 *
 * ⚠️ 但"擦一个 4KB 扇区"（45~400ms）不一样：那段时间 CPU 根本取不到指令
 *    （代码就放在 Flash 里，Flash 忙着擦，取指只能等），连中断都进不来 ——
 *    这跟有没有 RTOS 一点关系都没有，是硬件层面的限制。
 *    所以下面那句"ESP 忙就等一等"必须保留，不能因为上了 RTOS 就删掉。
 *
 * 它不急：50 秒才存一条，被抢占、被推迟 400ms 都无所谓。
 *
 * v33：采集和上报都是 50 秒一次，所以这里一定跟着 50 秒走。
 *   Flash 一个扇区 128 条 → 128 × 50 秒 ≈ 1.8 小时擦一次，
 *   十万次擦写寿命够跑十几年，完全不用担心。
 * 代价是 50 条历史只覆盖约 41 分钟，断网超过这个时间，
 * 最老的会被环形缓冲挤掉（补发时自动跳过，不会卡死）。 */
/* =====================================================================
 * v43：采集节拍 —— 以上电时刻为锚点，先等满一个周期再采
 * ---------------------------------------------------------------------
 * 背景（v41 的毛病）：
 *   任务一启动就先采一条、再睡 50 秒。于是每次断电重启，除了正常的
 *   50 秒那条，还会多出一条"开机瞬间"的数据：
 *     · 时间戳离上一个采样点只有几十秒，云端能看到 23 秒这种怪间隔；
 *     · 传感器刚上电还没稳定，roll 常常读成 0，曲线上扎一根到底的针；
 *     · 它照样占一个 seq，所以 Q 一开机就 +1。
 *
 * v42 试过"对齐 Unix 整 50 秒"，网格很整齐，但副作用是重启后可能只等
 * 9 秒、甚至 1 秒就采了 —— 不是"等满 50 秒"，而且极端情况下传感器还没稳。
 *
 * v43（本版）改成"以上电时刻为锚"：
 *   · 第一拍：now + 50     （上电 RTC=…141 → 第一条 ts=…191）
 *   · 之后  ：上一拍 + 50  （严格 50 一步，不累积漂移）
 *
 * 为什么不用纯 vTaskDelay(50s) 了事：
 *   那样每一拍都会把"采集耗时"（几十毫秒）叠进去，一天下来能漂几十秒，
 *   ts 差会变成 50、50、51…。用"上一拍 + 50"算绝对目标，采集耗时自动
 *   从睡眠里扣掉，长期不漂。
 *
 * 边界：RTC 还不可信（电池拔了 / 首次上电，g_clock_valid=0）时，
 *   退回"睡一个周期"，保证这种情况下照样能采集。
 * ===================================================================== */
static uint32_t s_slot_next = 0;     /* 下一拍的目标时刻(Unix 秒)，0=还没定过 */

/* v48：把"网络状态"翻译成"采集周期"，带迟滞防抖。
 *
 * 每调一次代表过去了 1 秒（由 Hist_WaitSlot 的每秒醒循环驱动），
 * 所以计数器直接用秒当单位，不用再算时间差。
 *
 * 只在"确认状态真的变了"时才改 s_period_ms，而且改的是下一拍要用的值 ——
 * 当前这一拍的目标时刻 s_slot_next 已经定死了，不受影响。
 * 这正是用户要的"完成这次采样后，采样时间才会变"。 */
static void UpdatePeriod(void)
{
    static uint8_t off_s = 0;    /* 连续看到"离线"多少秒 */
    static uint8_t on_s  = 0;    /* 连续看到"在线"多少秒 */
    uint32_t want = s_period_ms;

    if (!g_mqtt_connected) {
        on_s = 0;
        if (off_s < HIST_OFFLINE_CONFIRM_S) off_s++;
        if (off_s >= HIST_OFFLINE_CONFIRM_S) want = HIST_PERIOD_OFFLINE_MS;
    } else {
        off_s = 0;
        if (on_s < HIST_ONLINE_CONFIRM_S) on_s++;
        if (on_s >= HIST_ONLINE_CONFIRM_S) want = HIST_PERIOD_MS;
    }

    s_period_ms = want;
}

static void Hist_WaitSlot(void)
{
    uint32_t period = s_period_ms / 1000U;   /* v48：联网 5 秒 / 断网 10 秒 */
    uint32_t now_s, ms;

    if (!g_clock_valid || period == 0) {
        /* 时钟不可信时退回"睡一个周期"。
         * v49：改成分段睡、每秒报一次心跳 —— 直接 vTaskDelay(10 秒) 的话，
         * 看门狗会以为 HIST 卡死了（它只等 3 秒），直接复位，那就成死循环了。 */
        uint32_t left = s_period_ms;
        while (left > 0U) {
            uint32_t step = (left > 1000U) ? 1000U : left;
            vTaskDelay(pdMS_TO_TICKS(step));
            left -= step;
            s_hb[HB_HIST]++;
        }
        return;
    }

    now_s = Clock_Unix();

    if (s_slot_next == 0) {
        s_slot_next = now_s + period;          /* 开机第一拍：等满一个周期 */
    } else {
        s_slot_next += period;                 /* 往后推一拍，严格一个周期 */
        /* 万一某拍严重超时（比如擦扇区 + 多次重试拖过一整拍），
         * 就跳过已经过去的那几拍，直接对齐到最近的一个未来拍，
         * 免得连发一串 ts 在过去的数据。 */
        while ((int32_t)(s_slot_next - now_s) <= 0) s_slot_next += period;
    }

    /* 分段睡、每秒醒一次：SNTP 校时把时间往前拨了也只是多睡一会儿，
     * 不会一觉醒来发现已经错过整拍。本任务优先级最低，睡多久都不碍事。
     *
     * v48：每秒醒的这一次顺便更新周期 —— 目标时刻已经定了，改周期只
     * 影响"下一拍"，所以这里改是安全的，也正好实现"这拍采完才变"。 */
    for (;;) {
        UpdatePeriod();
        s_hb[HB_HIST]++;      /* v49：心跳。这个循环最多睡 1 秒，所以 3 秒宽限够用 */

        now_s = Clock_Unix();
        if (now_s >= s_slot_next) return;
        ms = (s_slot_next - now_s) * 1000U;
        if (ms > 1000U) ms = 1000U;
        vTaskDelay(pdMS_TO_TICKS(ms));
    }
}

static void Task_Hist(void *arg)
{
    SensorSnap s;
    uint8_t    flag;
    uint32_t   ts;

    (void)arg;

    /* v41：Flash 自检放到任务里跑，开机第一次进这个任务时做一次。
     * 擦扇区 2 → 写一条 TEST → 读回比对，全程约 60ms。
     * 放在这儿的好处：万一某次芯片状态不对导致长时间等待，
     * 卡住的只是优先级最低的这个任务，屏幕和联网不受影响 —— 
     * 而放在 main 里就会整个系统停在标题页。 */
    g_flash_test = Hist_SelfTest();

    /* v43：开机先等满一个周期再采，不采"开机瞬间"那一条。
     * 自检放在等待之前，是为了让它一上电就尽快跑完，诊断才好用。 */
    Hist_WaitSlot();

    for (;;) {
        s_hb[HB_HIST]++;         /* v49：心跳（这一轮开始干活了） */

        /* v55：把云端改过的 OTA 服务器地址落盘。
         *
         * 放这里而不是 ESP 任务：整个系统只有本任务和 OTA 下载会碰 W25Q64，
         * 而 OTA 下载期间本任务本来就不写 Flash —— 两个"写手"天然错开。
         * 若让 ESP 任务（优先级 4）去擦扇区，很可能正好插在本任务写页的
         * 中途，两个任务同时驱动 SPI，那一页会悄悄坏掉，且没有返回值可查。
         * 没有待写内容时这个调用只做一次布尔判断，代价可以忽略。 */
        (void)Ota_SaveCfg();

        /* v43：先定时间戳、再采集，这样 ts 就是"这一拍的目标时刻"，
         * 采集本身花掉的时间不会算进下一条。 */
        ts = g_clock_valid ? Clock_Unix() : 0;

        Sensor_Get(&s);

        /* 两路都读失败（从机全掉线）时不存，免得往 Flash 里灌一堆 0。
         * 这种"无效数据"存进去最坑人 —— 云端曲线上会出现一排 0，
         * 看起来像"温度突然掉到 0 度"。 */
        if (s.th_ok || s.mpu_ok) {

            /* v37：这里原来有一段"等 ESP 空闲最多 1 秒，等不到就放弃"。
             * 断网时 ESP 长期忙于重连，等于每次都放弃 —— 数据全留在 RAM，
             * 一关机就没了。现在把"等不等"交给 Hist_Push 内部判断：
             * 写一条只需要几毫秒，不值得等；只有擦扇区才需要避让。 */

            flag = 0;
            if (s.th_ok)  flag |= HIST_F_TH;
            if (s.mpu_ok) flag |= HIST_F_MPU;

            /* v48：这条是断网期间采的。
             * 用 s_period_ms 判断而不是直接读 g_mqtt_connected ——
             * 周期是"防抖之后"的结论，和实际采集节奏一致。
             * 边界上会差几秒（防抖窗口内），但看板识别断网段本来
             * 就按拍级误差算，不影响。 */
            if (s_period_ms == HIST_PERIOD_OFFLINE_MS)
                flag |= HIST_F_OFFLINE;

            Hist_Push(ts, s.temp, s.humi, s.pitch, s.roll, flag);
        }

        Hist_WaitSlot();     /* v42：等下一个整点，而不是睡死 50 秒 */
    }
}

/* ---- 建任务 ----
 * 栈的单位是"字"（4 字节），不是字节：
 *   ESP    384 字 = 1536 字节（里面要放 192 字节的 MQTT 报文 + printf）
 *   Modbus 192 字 =  768 字节
 *   UI     320 字 = 1280 字节（OLED_Clear 里有 128 字节的局部数组）
 *   Hist   176 字 =  704 字节
 * 合计约 4.3KB，FreeRTOS 的堆给了 6KB，还有余量。
 * 如果哪天栈给小了，configCHECK_FOR_STACK_OVERFLOW=2 会抓到并跳到
 * vApplicationStackOverflowHook()，屏幕会直接显示是哪个任务溢出的。 */
static void App_CreateTasks(void)
{
    /* v53：栈大小统一从 s_task_words 取，句柄回填到 s_task_h。
     * 这样栈大小只有一处定义，不会出现"表里写 320、建任务时给 384"的错位 ——
     * 那种错位会让诊断页的百分比算错，而且极难发现。 */
    xTaskCreate(Task_ESP,    "ESP",  s_task_words[DT_ESP],  NULL, 4, &s_task_h[DT_ESP]);
    xTaskCreate(Task_Modbus, "MB",   s_task_words[DT_MB],   NULL, 3, &s_task_h[DT_MB]);
    xTaskCreate(Task_UI,     "UI",   s_task_words[DT_UI],   NULL, 2, &s_task_h[DT_UI]);
    xTaskCreate(Task_Hist,   "HIST", s_task_words[DT_HIST], NULL, 1, &s_task_h[DT_HIST]);
    /* v49：看门狗任务，优先级 0（最低）。
     * 栈 128 字 = 512 字节：只做几次减法比较 + 一秒一次的系统状态采样。
     * v54 起它还要调 uxTaskGetSystemState()，所以那 6 个 TaskStatus_t
     * 放在函数内的 static 区（占 RAM 不占栈），栈才够。 */
    xTaskCreate(Task_WDG,    "WDG",  s_task_words[DT_WDG],  NULL, 0, &s_task_h[DT_WDG]);
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
/* v41：开机分段标记。
 *
 * 上一版屏幕只停在标题上就死住，说明卡在"标题之后、调度器之前"这一段。
 * 这一段有 5 个可能卡住的点，靠猜要烧好几次；所以每次走完一步就在屏幕上
 * 打一个 S<n> 加当前秒数，烧一次就知道死在哪一步：
 *
 *   S0  刚打完标题（说明 LCD 和 I2C 正常）
 *   S1  Clock_Init 返回（RTC/软件时钟就绪）
 *   S2  W25Q64_Init 返回（芯片唤醒 + 上电等待）
 *   S3  Hist_Init 返回（ID 判定 + 全扇区扫描 + 搬 RAM）
 *   S4  Flash 自检返回（擦/写/读/校验，只在第一次跑或出问题时才慢）
 *   S5  BKP 水位读取完成
 *   S6  FreeRTOS 任务创建完成（下一句就是启动调度器）
 *
 * 这里刻意不用 snprintf：它在调度器启动前会吃掉一百多字节栈，
 * 而此刻用的正是容量有限的启动栈，能省就省。
 */
static void BootMark(char c)
{
    char     b[6];
    uint32_t sec;

    /* v41：启动阶段先确保中断是开的。
     * FreeRTOS 的 uxCriticalNesting 在调度器启动前是 0xAAAAAAAA，
     * 这时只要调用一次 taskENTER_CRITICAL（Hist_LatestSeq 内部就用了），
     * 计数会 0xAAAAAAAA → 0xAAAAAAAB → 退出又回到 0xAAAAAAAA，
     * 而 port 只在"回到 0"时才重新开中断 —— 结果中断被永久关掉。
     * 中断一关，uwTick 不再增加，HAL_Delay 会一直等下去（死循环），
     * 所有 I2C/SPI 的超时判断也失效。屏幕上就是"停在标题页不动"。 */
    __enable_irq();

    sec = HAL_GetTick() / 1000U;

    b[0] = 'S';
    b[1] = c;
    b[2] = ' ';
    b[3] = (char)('0' + (char)((sec / 10U) % 10U));
    b[4] = (char)('0' + (char)(sec % 10U));
    b[5] = 0;

    LCD_PrintString(0, 2, b);      /* 第 3 行，UI 起来后会被覆盖 */
}

int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_I2C1_Init();
  MX_SPI1_Init();
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */
  Modbus_RS485_Init();               /* PB0 方向脚，平时保持接收 */
  LCD_Init();
  LCD_Clear();
  LCD_PrintString(0, 0, "TH+MPU+ESP v56");   /* 15 字符：正式版，含第 11 页配置自检 */
  /* v52：第 2 行报编译时刻（__DATE__/__TIME__）。
   * 这是判断"OTA 到底有没有装上新程序"最硬的证据：旧固件里没有这串字符。
   * 只显示 1.2 秒（UI_BOOT_HOLD_MS），想看清可以按住复位键多看几眼。 */
  {
      char bs[17];
      BootStamp(bs, sizeof bs);
      LCD_PrintString(0, 1, bs);
  }
  BootMark('0');

  /* 先起"板子自己的表"。
   * 板上焊了 32.768kHz 晶振就走 RTC，走得准、还能给历史数据打时间戳；
   * 万一晶振没起振也不会死，退回用 HAL_GetTick 累加的软件时钟，
   * 等连上 WiFi 再用 SNTP 校一次。
   * 这一步内部最多等 3 秒（等晶振起振），放在调度器启动之前也没关系，
   * 屏幕上一直停着版本号，看起来不像死机。 */
  Clock_Init();
  BootMark('1');

  /* v49：查一下上次是不是被看门狗咬的，顺便把次数加一。
   *
   * 为什么必须放在 Clock_Init 之后：读 BKP->DR6 要先有 Clock_Init 里
   * 打开的 PWR/BKP 时钟，放前面读出来永远是 0。
   *
   * 看门狗本身不在这里启动 —— 它在看门狗任务里启动，
   * 这样万一任务没建出来，也不会变成"4 秒重启一次"的死循环。 */
  Wdg_CheckReset();
  if (s_wdg_rst) {
      char wb[17];
      /* 放第 4 行（row 3）：BootMark 只用第 3 行，所以这行不会被它盖掉，
       * 能一直显示到 UI 任务第一次刷屏（1.2 秒后）。 */
      snprintf(wb, sizeof wb, "WDG RESET x%u", (unsigned)s_wdg_rst);
      LCD_PrintString(0, 3, wb);
  }

  /* 挂上 W25Q64 历史存储。
   * 先读 JEDEC ID 判断芯片在不在（正常 EF 40 17），
   * 读不到就降级成"纯 RAM 模式"—— 屏幕、补发都照常，只是不能掉电保存。 */
  /* v36：先把 Flash 芯片"叫醒"再读历史。
   * W25Q64_Init 里有上电等待 + 释放掉电模式，
   * 冷启动时不做这一步，ReadID 会失败，历史全丢、Q 归零。 */
  W25Q64_Init();
  BootMark('2');

  Hist_Init();
  __enable_irq();          /* Hist_Init 内部搬 RAM 时会用临界区关中断 */
  BootMark('3');

  /* v50：读一下 W25Q64 里的 OTA 控制块，知道"上次装的是哪一版"。
   * 必须放在 Hist_Init 之后 —— 那时 W25Q64 已经确认能用了。 */
  Ota_Init();

  /* v39：实写实读自检（擦扇区 2 → 写一条 → 读回比对）。
   * 扇区 2 永远不做数据区，随便折腾；耗时约 60ms，只在开机时跑一次。
   * 结果 0 表示"擦/写/读/校验"全都正常，那就只剩调用链的问题了。 */
  /* v41：自检挪到"历史任务"里跑（见 Task_Hist）。
   * 它要擦扇区 + 写 + 读回，虽然只有 60ms 左右，但万一芯片状态不对
   * （比如写保护让 WaitReady 一直等），放在开机路径上就会把整个系统卡死。
   * 挪进任务后，最坏情况只是历史任务卡住，屏幕、联网、按键都照常。 */
  BootMark('4');

  /* v35：上电水位（g_sent_seq）从 BKP 备份寄存器恢复。
   *
   * 目的：把"关机前没发出去的"和"开机后到联网前攒的"合在一起算，
   *      重连后一次补完，而不是把关机前那批永久当成"已发"。
   *
   * 四条分支，顺序不能换：
   *   ① Flash 没读到（模块没插/坏/上电没准备好）
   *        → 水位一个字节都不许动。这里最忌讳把 latest(=0) 写回 BKP，
   *          那等于把欠账永久抹掉，下次模块好了也救不回来。
   *   ② BKP 没有效标记（首次上电 / 电池拔过 / 电池没电）
   *        → 没得参考，认 Flash 最新为已发，并写个基准供下次用。
   *   ③ 水位比 Flash 最新还大出一圈以上（> HIST_KEEP）
   *        → 换过 Flash 或被擦过，seq 从头开始，旧水位作废。
   *   ④ 其余（含"水位比 latest 大 1~2 条"）
   *        → 认水位。差 1~2 条是因为最后几条"ESP 正忙没写进 Flash"，
   *          属于正常现象，绝不能因此把水位退回去。
   */
  {
      uint8_t  wm_ok  = 0;
      uint32_t wm     = Clock_BkpLoadWm(&wm_ok);
      uint32_t latest = Hist_LatestSeq();

      g_boot_wm       = wm;
      g_boot_latest   = latest;
      g_boot_wm_ok    = wm_ok;
      g_boot_flash_ok = Hist_Ok();

      if (!Hist_Ok()) {
          /* ① 没 Flash：本轮当"没有历史"，但绝不动 BKP */
          g_sent_seq = latest;                  /* = 0 */
      } else if (!wm_ok) {
          /* ② 没有效标记 */
          g_sent_seq = latest;
          Clock_BkpSaveWm(g_sent_seq);
      } else if (wm > latest && (wm - latest) > (uint32_t)HIST_KEEP) {
          /* ③ Flash 被重置过，旧水位作废 */
          g_sent_seq = latest;
          Clock_BkpSaveWm(g_sent_seq);
      } else if (wm == 0 && latest > 0) {
          /* ④b 标记有效但水位是 0，Flash 里却有数据 —— 说明这个 0 是
           * 老版本 bug 写坏的（!Hist_Ok 时把 latest=0 写了进去）。
           * 不能当真"一条都没发过"，否则会把历史全当欠账、一口气补发 5 条
           * 老数据，云端时间轴往回跳。保守起见退回 latest。 */
          g_sent_seq = latest;
          Clock_BkpSaveWm(g_sent_seq);
      } else if (wm > latest) {
          /* ④a 水位比 Flash 多 1~2 条：那几条没写进 Flash，承认丢，
           *     水位退到 latest。这里退回去不会重发任何东西，
           *     因为 latest 之后的 seq 本来就不存在。 */
          g_sent_seq = latest;
          Clock_BkpSaveWm(g_sent_seq);
      } else {
          /* ④b 正常：接着上次的水位，欠多少条让 pending 去算 */
          g_sent_seq = wm;
      }
  }

  /* v41：上面那个 BKP 块里调了 Hist_LatestSeq()，它内部用临界区
   * 关了中断。调度器还没起来，没人会把它重新打开，
   * 所以这里必须手动开一次 —— 否则后面任何 HAL_Delay / I2C 超时等待
   * 都会变成永久死循环。这就是 v40 "停在标题页"的元凶。 */
  __enable_irq();
  BootMark('5');

  /* ESP8266：只做"开中断"这类准备动作，立刻返回。
   * 真正的连接由 ESP 任务里的 ESP8266_MQTT_Task() 一点一点推进。 */
  ESP8266_MQTT_Init();

  /* 建 4 个任务。注意这里是"建"不是"跑"：
   * 任务只是被挂到就绪表里，真正开始跑要等下面 osKernelStart()。 */
  App_CreateTasks();
  /* USER CODE END 2 */

  /* Call init function for freertos objects (in cmsis_os2.c) */
  MX_FREERTOS_Init();
  BootMark('6');

  /* Start scheduler */
  osKernelStart();

  /* We should never get here as control is now taken by the scheduler */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    /* 正常情况下永远走不到这里：调度器已经把 CPU 交给了 4 个任务。
     * 真跑到这儿说明 osKernelStart() 返回了（几乎只可能是堆不够），
     * 那也没什么好办法，只能原地转圈。 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM4 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM4) {
    HAL_IncTick();
  }
  /* USER CODE BEGIN Callback 1 */

  /* USER CODE END Callback 1 */
}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
