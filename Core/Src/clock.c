/*
 * =====================================================================
 * clock.c —— RTC(32.768k) + SNTP 校时 + 软件时钟兜底
 * =====================================================================
 * F103 的 RTC 和 STM32F4 那些"带日历"的不一样：
 * 它只有 **一个 32 位计数器**，从 0 数到 4294967295（约 136 年），
 * 每来 32768 个晶振脉冲就 +1。没有年月日寄存器，没有闰年处理。
 *
 * 这反而是好事 —— 不用去啃 BCD 日期、不用管 2100 年不是闰年。
 * 直接读计数器，加个 946684800 偏移就是 Unix 时间戳。
 *
 * 但代价是：**预分频只能设一次**。一旦 RTC 开始跑（CNF 位被锁），
 * 想改预分频必须先备份域复位（BDRST），那会把计数器一起清零。
 * 所以初始化必须判断"是不是第一次"，不能每次都重设。
 * =====================================================================
 */
#include "clock.h"
#include "stm32f1xx_hal.h"
#include <string.h>
#include <stdlib.h>

volatile uint8_t g_clock_rtc_ok  = 0;
volatile uint8_t g_clock_sntp_ok = 0;
volatile uint8_t g_clock_valid   = 0;

/* 软件时钟的基准：没有 RTC 时用它往上累加 */
static uint32_t s_base_unix = 0;      /* 基准时刻对应的 Unix 秒 */
static uint32_t s_base_tick = 0;      /* 设基准时的 HAL_GetTick() */

/* BKP 备份寄存器里的标记：有这个值说明"这台板子的 RTC 以前配好过"。
 * 选 DR2 是因为 DR1 常被别的例程占用；这个值随便挑，只要不常见就行。 */
#define CLOCK_BKP_MAGIC   0x5A26

/* =====================================================================
 * RTC 计数器读写（绕开 HAL 的日期结构，直接怼寄存器）
 * =====================================================================
 * 为什么不走 HAL_RTC_GetTime/SetTime？那套 API 会做 BCD 转换、算星期几，
 * 代码大、还要配 hrtc 句柄。我们只想要"一个秒数"，直接用寄存器最干脆。
 */

/* 读计数器：高 16 位和低 16 位分两次读，中间可能正好进位（0xFFFF→0x10000），
 * 所以读两遍 HIGH，两次一样才认为没被打断。这是官方手册推荐的读法。 */
static uint32_t RTC_ReadCounter(void)
{
    uint32_t h1, h2, l;
    do {
        h1 = RTC->CNTH;
        l  = RTC->CNTL;
        h2 = RTC->CNTH;
    } while (h1 != h2);
    return (h1 << 16) | l;
}

/* 写计数器：必须先等上一次写操作彻底完成（RTOFF=1），
 * 再拉高 CNF 进入配置模式，写完拉低 CNF，再等 RTOFF。
 * 不等 RTOFF 就写，值会被硬件悄悄丢掉，表现为"校了时但没生效"。 */
static void RTC_WriteCounter(uint32_t v)
{
    while (!(RTC->CRL & RTC_CRL_RTOFF)) { }
    RTC->CRL |= RTC_CRL_CNF;
    RTC->CNTH = (uint16_t)(v >> 16);
    RTC->CNTL = (uint16_t)(v & 0xFFFF);
    RTC->CRL &= ~RTC_CRL_CNF;
    while (!(RTC->CRL & RTC_CRL_RTOFF)) { }
}

/* =====================================================================
 * 初始化
 * ===================================================================== */
void Clock_Init(void)
{
    uint32_t t0;

    /* 备份域（RTC + BKP 寄存器）挂在 PWR 下面，必须先开时钟并解锁，
     * 否则对 BKP->DR2 的读写会被硬件忽略，读回来永远是 0。 */
    __HAL_RCC_PWR_CLK_ENABLE();
    __HAL_RCC_BKP_CLK_ENABLE();
    HAL_PWR_EnableBkUpAccess();

    s_base_tick = HAL_GetTick();

    if (BKP->DR2 != CLOCK_BKP_MAGIC) {
        /* ---------- 第一次上电：完整配置一遍 ---------- */
        RCC->BDCR |= RCC_BDCR_LSEON;

        /* 等晶振起振。32.768k 晶振启动偏慢（一般 1~2 秒），
         * 给它 3 秒；超时就认定"板上没焊晶振"，退回软件时钟。 */
        t0 = HAL_GetTick();
        while (!(RCC->BDCR & RCC_BDCR_LSERDY)) {
            if ((HAL_GetTick() - t0) > 3000) break;
        }

        if (RCC->BDCR & RCC_BDCR_LSERDY) {
            /* 选 LSE 做 RTC 时钟源。
             * RTCSEL 是两位：00=无 01=LSE 10=LSI 11=HSE/128
             * 先清空再置 _0，就是选 LSE。 */
            RCC->BDCR &= ~RCC_BDCR_RTCSEL;
            RCC->BDCR |= RCC_BDCR_RTCSEL_0;
            RCC->BDCR |= RCC_BDCR_RTCEN;

            /* 预分频 32767：32768 个脉冲 → 计数器 +1，正好 1 秒。
             * 注意这里写 32767 而不是 32768 —— 预分频器是"数到 N 归零"，
             * 从 0 数到 32767 一共 32768 个数。写成 32768 会慢 0.03‰。 */
            while (!(RTC->CRL & RTC_CRL_RTOFF)) { }
            RTC->CRL |= RTC_CRL_CNF;
            RTC->PRLH = 0;
            RTC->PRLL = 32767;
            RTC->CNTH = 0;
            RTC->CNTL = 0;
            RTC->CRL &= ~RTC_CRL_CNF;
            while (!(RTC->CRL & RTC_CRL_RTOFF)) { }

            BKP->DR2 = CLOCK_BKP_MAGIC;     /* 打个记号，下次不再重设 */
            g_clock_rtc_ok = 1;
        }
        /* LSE 没起振：g_clock_rtc_ok 保持 0，走软件时钟 */
    } else {
        /* ---------- 不是第一次：RTC 已经在跑（有电池或热复位） ----------
         * ★ 这里绝对不能重设预分频和计数器，一重设时间就归零了。
         * 只确认晶振还在振、RTC 还开着。 */
        if (RCC->BDCR & RCC_BDCR_LSERDY) {
            RCC->BDCR |= RCC_BDCR_RTCEN;
            g_clock_rtc_ok = 1;
        }
        /* 晶振这会儿要是突然不振了（摔过/受潮），也别去动它，
         * 让上层退回软件时钟就行。 */
    }

    if (g_clock_rtc_ok) {
        uint32_t c = RTC_ReadCounter();
        /* 只有当计数器已经跨过 2020 年，才认为这个时间是"真的"。
         * 刚清零的计数器读出来是 0，加偏移就是 2000 年，不可信。 */
        if ((c + RTC_UNIX_OFFSET) >= UNIX_2020) {
            g_clock_valid = 1;
        }
    }
}

/* =====================================================================
 * 对外：读时间
 * ===================================================================== */
uint32_t Clock_Unix(void)
{
    if (g_clock_rtc_ok) {
        uint32_t c = RTC_ReadCounter() + RTC_UNIX_OFFSET;
        return c;
    }
    /* 没有 RTC：基准 + 开机以来过了多少秒。
     * HAL_GetTick 每 1ms 加 1，除以 1000 就是秒（丢掉不足 1 秒的部分）。 */
    return s_base_unix + ((HAL_GetTick() - s_base_tick) / 1000UL);
}

/* =====================================================================
 * 对外：写时间（校准）
 * ===================================================================== */
void Clock_SetUnix(uint32_t unix_sec)
{
    /* 挡住明显的垃圾值：1970 / 2000 年这种，写进去比不写还糟，
     * 因为 g_clock_valid 会被置 1，后面所有数据都会带上假时间戳。 */
    if (unix_sec < UNIX_2020) return;

    if (g_clock_rtc_ok) {
        RTC_WriteCounter(unix_sec - RTC_UNIX_OFFSET);
    } else {
        s_base_unix = unix_sec;
        s_base_tick = HAL_GetTick();
    }
    g_clock_valid = 1;
}

/* =====================================================================
 * 解析 SNTP 字符串
 * =====================================================================
 * ESP8266 在时区设 0 时返回的是 UTC，格式固定为：
 *     Mon Nov 30 06:24:52 2026
 *     0123456789...
 * 位置是死的：星期(3) 空格 月(3) 空格 日(2) 空格 时:分:秒 空格 年(4)
 * 所以不用 sscanf（省几 KB 的格式化代码），按下标直接取。
 */
static uint8_t MonthFromName(const char *m)
{
    static const char *names = "JanFebMarAprMayJunJulAugSepOctNovDec";
    for (uint8_t i = 0; i < 12; i++) {
        if (!strncmp(m, names + i * 3, 3)) return (uint8_t)(i + 1);
    }
    return 0;
}

/* 年月日时分秒 → Unix 秒（全部按 UTC 算，不含时区） */
static uint32_t UnixFromYMDHMS(int y, int mo, int d, int h, int mi, int s)
{
    /* 每个月的 1 号距 1 月 1 日有多少天（非闰年） */
    static const uint16_t mdays[12] = {0,31,59,90,120,151,181,212,243,273,304,334};

    /* 1970 ~ (y-1) 之间的闰年数。
     * 1970/4=492, 1970/100=19, 1970/400=4 是"1970 年之前的那部分"，减掉。 */
    int leaps = ((y - 1) / 4 - 492) - ((y - 1) / 100 - 19) + ((y - 1) / 400 - 4);

    int32_t days = (int32_t)(y - 1970) * 365 + leaps + mdays[mo - 1] + (d - 1);

    /* 3 月以后才需要补当年的闰日 */
    if (mo > 2 && ((y % 4 == 0 && y % 100 != 0) || y % 400 == 0)) days += 1;

    return (uint32_t)days * 86400UL + (uint32_t)h * 3600UL
           + (uint32_t)mi * 60UL + (uint32_t)s;
}

uint8_t Clock_SetFromSntpString(const char *s)
{
    int d, h, mi, sec, y;
    uint8_t mon;
    uint32_t v;

    if (!s) return 0;
    while (*s == ' ') s++;
    if (strlen(s) < 20) return 0;      /* 太短，肯定不是完整时间 */

    mon = MonthFromName(s + 4);        /* 跳过 "Mon " */
    if (mon == 0) return 0;

    /* 从第 8 个字符开始：日(2) 空格 时(2) : 分(2) : 秒(2) 空格 年(4) */
    d   = atoi(s + 8);
    h   = atoi(s + 11);
    mi  = atoi(s + 14);
    sec = atoi(s + 17);
    y   = atoi(s + 20);

    /* 合理性检查。ESP 还没同步成功时会回 "Thu Jan 01 00:00:00 1970"，
     * 那一串也能解析出 y=1970，必须挡住。 */
    if (y < 2020 || y > 2099) return 0;
    if (mon < 1 || mon > 12)  return 0;
    if (d   < 1 || d   > 31)  return 0;
    if (h   > 23 || mi > 59 || sec > 60) return 0;

    v = UnixFromYMDHMS(y, (int)mon, d, h, mi, sec);
    Clock_SetUnix(v);

    g_clock_sntp_ok = 1;
    return 1;
}

/* =====================================================================
 * Unix 秒 → 年月日时分秒
 * =====================================================================
 * 反过来算。思路很土但可靠：
 *   总秒数 / 86400 = 从 1970-01-01 起第几天，余数就是当天的时分秒
 *   然后一年一年地减（365 或 366），减不动了就是当年
 *   再一个月一个月地减，减不动了就是当月
 * 对 2000 年以后的日期，循环最多 70 多次，几十微秒就完了。
 */
void Clock_ToDateTime(uint32_t unix_sec,
                      int *year, int *mon, int *day,
                      int *hour, int *min, int *sec)
{
    static const uint8_t mdays[12] = {31,28,31,30,31,30,31,31,30,31,30,31};

    uint32_t days = unix_sec / 86400UL;
    uint32_t rem  = unix_sec % 86400UL;
    int y = 1970, m = 0;
    uint8_t dm;

    *hour = (int)(rem / 3600UL);
    *min  = (int)((rem % 3600UL) / 60UL);
    *sec  = (int)(rem % 60UL);

    while (1) {
        uint16_t dy = (((y % 4 == 0) && (y % 100 != 0)) || (y % 400 == 0)) ? 366 : 365;
        if (days < dy) break;
        days -= dy;
        y++;
    }

    while (1) {
        dm = mdays[m];
        if (m == 1 && (((y % 4 == 0) && (y % 100 != 0)) || (y % 400 == 0))) dm = 29;
        if (days < dm) break;
        days -= dm;
        m++;
    }

    *year = y;
    *mon  = m + 1;
    *day  = (int)days + 1;
}

/* =====================================================================
 * 发送水位：存在 BKP 备份寄存器（吃 VBAT，掉电不丢）
 * ---------------------------------------------------------------------
 * F103 的 BKP->DRx 只有**低 16 位**有效，写 32 位进去高半截会被丢掉，
 * 所以 uint32 的 seq 要拆成两个寄存器存：
 *     DR3 = 低 16 位
 *     DR4 = 高 16 位
 *     DR5 = 有效标记（0x51A5）
 *
 * 为什么不用 DR2：DR2 已经被 RTC 的配置魔数 0x5A26 占了，动它会把
 * "RTC 配过没"的判断搞乱 —— 那种 bug 极难查（时间会被清一次）。
 *
 * 写频率：50 秒一条，或者补发时 10 秒一条，对 BKP 毫无压力
 * （BKP 是普通寄存器，不像 Flash 有擦写寿命）。
 * ===================================================================== */
#define BKP_WM_MAGIC   0x51A5

void Clock_BkpSaveWm(uint32_t seq)
{
    BKP->DR3 = (uint16_t)(seq & 0xFFFFUL);
    BKP->DR4 = (uint16_t)((seq >> 16) & 0xFFFFUL);
    BKP->DR5 = BKP_WM_MAGIC;          /* 标记最后写：先写数据后写标记，
                                       * 万一写到一半掉电，标记还是旧的/无效的，
                                       * 大不了退回"全部当已发"，不会读出半个 seq */
}

uint32_t Clock_BkpLoadWm(uint8_t *valid)
{
    if (BKP->DR5 != BKP_WM_MAGIC) {
        if (valid) *valid = 0;
        return 0;
    }
    if (valid) *valid = 1;
    return ((uint32_t)(BKP->DR4 & 0xFFFFUL) << 16)
           | (uint32_t)(BKP->DR3 & 0xFFFFUL);
}
