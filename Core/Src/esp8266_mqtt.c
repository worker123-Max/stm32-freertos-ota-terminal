/*
 * =====================================================================
 * esp8266_mqtt.c —— ESP8266(AT 固件) + MQTT 上报巴法云 · 非阻塞版 v14
 * =====================================================================
 * 相比 v13（阻塞式一口气连完），这一版把所有"等"的动作都拆成了状态机：
 *
 *   ------------------  v13（旧）  ------------------
 *   AT(等)→WiFi(等)→TCP(等)→CONNACK(等)  全在一个函数里死等 20~30 秒
 *   期间主循环停转 → OLED 不刷新、Modbus 不读
 *
 *   ------------------  v14（新）  ------------------
 *   Task() 每调一次只做一件事：发一条指令，或者看看应答到了没
 *   20~30 秒的总时间还在，但被切成了上千个小碎片，主循环一直是活的
 *
 * 关键修复（v13 真正的坑）：
 *   v13 从来没使能 USART1 的接收中断（RXNEIE）。HAL_UART_Init 只配波特率
 *   和引脚，不开接收中断；v13 也没调 HAL_UART_Receive_IT()。
 *   结果：ESP 明明回了 OK，MCU 一个字节都收不到 → 表现为"AT 零应答"。
 *   v14 在 Init() 里直接置位 CR1 的 RXNEIE，并把收/发都做成中断驱动。
 *
 * 通信方式（也改了）：
 *   v13 用透传（AT+CIPMODE=1 + AT+CIPSEND），进了透传就发不出 AT 指令，
 *   一旦连接僵死只能断电。v14 用普通模式 + AT+CIPSEND=<长度>，
 *   随时可以发 AT 指令查状态/关连接，重连更可靠。
 *   收到云端数据时 ESP 会以 "+IPD,4:<4字节原始数据>" 形式吐出来，本文件
 *   逐字节解析，把 CONNACK 那几个字节捞出来。
 * =====================================================================
 */
#include "esp8266_mqtt.h"
#include "esp8266_config.h"
#include "usart.h"
#include "clock.h"
#include <string.h>
#include <stdio.h>
#include <stdlib.h>

/* ==================== 1. 收发缓冲（全部中断驱动） ==================== */

/* --- 收：中断里塞进来，主循环慢慢取 --- */
/* v50：512 → 1024。OTA 下载时 ESP 会把整个固件包一口气往串口灌，
 * 115200 波特率下大约 11.5 字节/毫秒，512 字节只有 44ms 的缓冲余量，
 * 而写一页 W25Q64 最长要 3ms —— 加上任务调度抖动，很容易被灌爆。
 * 翻倍到 1024 就是 88ms 余量，稳得多。多占的 512 字节 RAM 值得。 */
#define RX_BUF_SIZE  1024
static uint8_t  s_rx[RX_BUF_SIZE];
static volatile uint16_t s_wr = 0;
static volatile uint16_t s_rd = 0;

/* --- 发：主循环塞进去，中断里一个字节一个字节吐出去（不阻塞） --- */
#define TX_BUF_SIZE  320
static uint8_t  s_tx[TX_BUF_SIZE];
static volatile uint16_t s_tx_wr = 0;
static volatile uint16_t s_tx_rd = 0;

volatile uint8_t g_mqtt_connected = 0;
volatile ESP_Diag g_esp_diag = {0};

/*
 * v19：两个"通电证据"计数器。
 *   s_rx_bytes = 从 ESP 收进来多少字节（涨 = 模块真的在说话）
 *   s_tx_bytes = 往 ESP 发出去多少字节（涨 = 我们的发送中断在工作）
 * 屏幕上一看这两个数，就能把"软件解析不出"和"硬件根本没通"分开：
 *   RX:0  TX:200  → 我们发出去了，模块一个字都没回 → 接线/供电/波特率
 *   RX:800 TX:200 → 模块一直在吐字节，但认不出 OK   → 波特率不对或模块反复重启
 */
static volatile uint16_t s_rx_bytes = 0;
static volatile uint16_t s_tx_bytes = 0;

static uint16_t RX_Len(void)
{
    return (uint16_t)((s_wr + RX_BUF_SIZE - s_rd) % RX_BUF_SIZE);
}

static uint8_t RX_Read(void)
{
    uint8_t ch = s_rx[s_rd];
    s_rd = (uint16_t)((s_rd + 1) % RX_BUF_SIZE);
    return ch;
}

static uint16_t TX_Room(void)
{
    uint16_t used = (uint16_t)((s_tx_wr + TX_BUF_SIZE - s_tx_rd) % TX_BUF_SIZE);
    return (uint16_t)(TX_BUF_SIZE - 1 - used);
}

/* 往发送缓冲塞数据，同时打开 TXE 中断让硬件自己发 */
static void TX_Push(const uint8_t *buf, uint16_t len)
{
    for (uint16_t i = 0; i < len; i++) {
        uint16_t next = (uint16_t)((s_tx_wr + 1) % TX_BUF_SIZE);
        if (next == s_tx_rd) break;        /* 缓冲满就停下，绝不覆盖还没发出去的数据 */
        s_tx[s_tx_wr] = buf[i];
        s_tx_wr = next;
    }
    SET_BIT(USART1->CR1, USART_CR1_TXEIE);   /* 打开"发送寄存器空"中断 */
}

/* 发一条 AT 指令（自动补 \r\n —— ESP 只认带回车换行的指令） */
static void TX_Cmd(const char *cmd)
{
    TX_Push((const uint8_t *)cmd, (uint16_t)strlen(cmd));
    TX_Push((const uint8_t *)"\r\n", 2);
}

/* ==================== 2. USART1 中断：一进一出 ==================== */
/*
 * 这个函数是整条链路的命门。v13 缺的就是"RXNEIE 使能"这一下，
 * 中断根本没被触发，所以环形缓冲永远是空的。
 */
void USART1_IRQHandler(void)
{
    uint32_t sr = USART1->SR;

    /* ---- 收：来一个字节就存一个 ---- */
    if (sr & USART_SR_RXNE) {
        uint8_t ch = (uint8_t)(USART1->DR & 0xFF);
        uint16_t next = (uint16_t)((s_wr + 1) % RX_BUF_SIZE);
        s_rx_bytes++;                  /* v19：只要中断进得来、有字节，这个数就涨 */
        if (next != s_rd) {            /* 缓冲满就丢掉最新的，绝不覆盖未读数据 */
            s_rx[s_wr] = ch;
            s_wr = next;
        }
    } else if (sr & (USART_SR_ORE | USART_SR_FE | USART_SR_NE | USART_SR_PE)) {
        (void)USART1->DR;              /* 读 DR 清错误标志，否则中断会一直挂着 */
    }

    /* ---- 发：缓冲里还有就继续喂，喂空了就关中断 ---- */
    if ((sr & USART_SR_TXE) && (USART1->CR1 & USART_CR1_TXEIE)) {
        if (s_tx_rd != s_tx_wr) {
            USART1->DR = s_tx[s_tx_rd];
            s_tx_bytes++;              /* v19：真正写进硬件了才算 */
            s_tx_rd = (uint16_t)((s_tx_rd + 1) % TX_BUF_SIZE);
        }
        if (s_tx_rd == s_tx_wr) {
            CLEAR_BIT(USART1->CR1, USART_CR1_TXEIE);
        }
    }
}

/* ==================== 3. 应答解析 ==================== */
/*
 * ESP 的应答是"一行一行"的文本，例如：
 *   AT        -> OK
 *   CWJAP     -> WIFI CONNECTED / WIFI GOT IP / OK
 *   CIPSTART  -> CONNECT / OK
 *   CIPSEND   -> >               （这个没有换行，只有一个 '>'）
 *   SEND OK   -> SEND OK
 * 云端发来的二进制数据则是：+IPD,4:<4个原始字节>（也没有换行）
 *
 * 所以解析器要同时认三种东西：整行文本、单个字符 '>'、+IPD 后面的二进制。
 */

static char    s_line[96];
static uint8_t s_line_pos = 0;

/* 收到的云端二进制数据（MQTT 报文）。
 *
 * v55：32 → 64。原来只够装 CONNACK（4 字节），现在还要认 SUBACK（5 字节）
 * 和下行的 PUBLISH。一条 "ip=192.168.100.200" 命令是
 * 固定头(2) + 主题长(2) + "sensor004"(9) + 18 字节正文 = 31 字节，
 * 32 已经贴边了；64 留一倍余量，多占 32 字节 RAM 换掉一台"命令偶尔收不全"的坑。
 *
 * 注意：+IPD 比此缓冲大时（比如自己上报的 JSON 是 150 字节），
 * 多余的字节由 s_ipd_remain 计数吃掉、不留在环形缓冲里，
 * 所以串口数据流不会错位 —— 只是我们看不到后半截。命令都很短，够用。 */
static uint8_t  s_ipd[64];
static uint8_t  s_ipd_len = 0;
static uint16_t s_ipd_remain = 0;

/* v55：SUBACK 的返回码。0xFF=还没收到。
 * 单独存一份而不用 f_xxx 标志：SUBACK 常在 "SEND OK" 之前到达，
 * 而每次 ESP_Goto() 都会 Flags_Clear()，用标志位会被自己擦掉。 */
static volatile uint8_t s_suback_rc = 0xFF;

/* v55：待执行的下行命令（单槽，被新的覆盖） */
static volatile uint8_t s_cmd_kind;
static char    s_cmd_arg[20];

/* 各种"事件旗标"，收到对应文字就置 1，状态机去查 */
static uint8_t f_ok;         /* "OK" */
static uint8_t f_error;      /* "ERROR" */
static uint8_t f_fail;       /* "FAIL"（连 WiFi 失败） */
static uint8_t f_got_ip;     /* "WIFI GOT IP" */
static uint8_t f_connect;    /* "CONNECT"（TCP 建链成功） */
static uint8_t f_closed;     /* "CLOSED"（连接被断开） */
static uint8_t f_send_ok;    /* "SEND OK" */
static uint8_t f_send_fail;  /* "SEND FAIL" */
static uint8_t f_prompt;     /* ">"（可以往里灌数据了） */
static uint8_t f_wifi_lost;  /* "WIFI DISCONNECT" */

/*
 * v29：发布结果回报
 * ---------------------------------------------------------------------
 * MQTT_Publish() 返回 1 只代表"已经排进状态机"，不代表云端收到了。
 * 旧代码拿这个 1 当成功、推进"已发送"，于是断网那一瞬间的一包失败
 * 会被记成成功，那条数据永远补不回来。
 *
 * 现在改成两段式：
 *   发布时把 s_send_next 记成 ESP_STATE_ONLINE；
 *   状态机等到 SEND OK 就写 s_pub_res=1，失败/超时写 2；
 *   上层 MQTT_TakePubResult() 取走结果，只有 1 才推进"已发送"。
 *
 * 都是单字节，读写在 Cortex-M3 上是原子的，不用进临界区。
 */
static volatile uint8_t s_pub_res;    /* 0=没有结果 1=成功 2=失败 */
static volatile uint8_t s_pub_busy;   /* 1=有一包在途，结果还没被取走 */


/*
 * v16：有些指令报 ERROR 是"应该的"，不该算线索。
 * 典型就是 AT+CIPCLOSE —— 本来就没有旧连接，它当然回 ERROR。
 * 这句话以前会把屏幕上的 "NO AP(3)" 冲掉，导致整整 15 秒都只看得到
 * 一个毫无意义的 ERROR，把人带偏。置上这个标志，这类 ERROR 只当没看见。
 */
static uint8_t s_quiet_error;
static uint8_t s_scan_cnt;      /* 本轮 CWLAP 扫到几个 */
static uint8_t s_scan_found;    /* 本轮扫到目标名字没有 */
/*
 * v17：v16 把扫描挂在「连续失败第 3 次」上，可一轮要 21 秒，
 * 也就是上电后得等 63 秒屏幕才会出现扫描结果，人早就以为它坏了。
 * 改成"第一次连 WiFi 失败就先扫一圈"——这是最该先拿到的答案。
 * 用独立的待办标志，不再靠 %3 这种算术，绝对可靠。
 */
static uint8_t s_scan_pending;  /* 1 = 下次回到起点前先扫一圈 */
static char    s_scan_name[13]; /* 扫到的第一个 WiFi 名字（备查） */
/*
 * v18：扫描结束后该往哪走。
 *   0 = 上是电第一次扫（这是必经流程）→ 扫完继续往下走到 CIPMODE
 *   1 = 连 WiFi 失败后复扫           → 扫完回 BACKOFF 重新连
 * 为什么要分开：v17 靠"失败里记个待办、BACKOFF 里执行"，实测根本没跑起来，
 * 屏幕上永远停在 SCAN:WAIT。与其继续猜，不如把扫描直接排进上电流程，
 * 让它变成"绕不过去的一步"，一定能执行。
 */
static uint8_t s_after_scan;

static void Flags_Clear(void)
{
    f_ok = f_error = f_fail = f_got_ip = f_connect = 0;
    f_closed = f_send_ok = f_send_fail = f_prompt = f_wifi_lost = 0;
    s_line_pos = 0;
}

/* 把最近一行应答存进诊断结构（去掉首尾空白，OLED 显示用） */
static void DIAG_SetResp(const char *line)
{
    uint8_t i = 0, n = 0;
    while (line[i] == ' ' || line[i] == '\r') i++;
    while (line[i] && n < sizeof(g_esp_diag.last_resp) - 1) {
        g_esp_diag.last_resp[n++] = line[i++];
    }
    while (n > 0 && g_esp_diag.last_resp[n-1] == ' ') n--;   /* 去掉尾部空格 */
    g_esp_diag.last_resp[n] = '\0';
}

/* 一整行到齐了：认关键词 */
static void LINE_Handle(void)
{
    if (s_line_pos == 0) return;
    s_line[s_line_pos] = '\0';

    /* v16：扫 WiFi 的结果行长这样
     *   +CWLAP:(3,"TP-LINK_1234",-52,"aa:bb:cc:dd:ee:ff",6,0)
     * 数一行加一个，顺便看有没有我们要的那个名字。 */
    if (!strncmp(s_line, "+CWLAP:", 7)) {
        if (s_scan_cnt < 200) s_scan_cnt++;

        /* v17：把第一个 AP 的名字抄下来（第一对引号之间就是名字）。
         * 用处很大——如果扫到的是 "CMCC-5G" / "bw425_5G"，而目标是 "bw425"，
         * 一眼就能看出名字对不上，不用再瞎猜。 */
        if (s_scan_cnt == 1) {
            char *p = strchr(s_line, '"');
            if (p) {
                char *q = strchr(p + 1, '"');
                if (q) {
                    uint8_t n = 0;
                    while ((p + 1 + n) < q && n < sizeof(s_scan_name) - 1) {
                        s_scan_name[n] = p[1 + n];
                        n++;
                    }
                    s_scan_name[n] = '\0';
                }
            }
        }

        if (strstr(s_line, WIFI_SSID) != NULL) s_scan_found = 1;
        /* 扫描结果不往屏幕上写，免得把要紧的话挤掉 */
    }
    /* v15：抓住连 WiFi 失败的原因码。
     * 连不上时 ESP 会先回 "+CWJAP:3"，紧接着再回一句 "FAIL"，
     * "FAIL" 会把 last_resp 覆盖掉，所以必须在这里把数字单独存下来，
     * 否则屏幕上永远只看得到"FAIL"，等于没线索。 */
    /* v26：ESP 把网络时间回成这样一行
     *   +CIPSNTPTIME:Mon Nov 30 06:24:52 2026
     * 冒号后面那 24 个字符就是时间。Clock_SetFromSntpString() 会把它
     * 拆成年月日时分秒、算成 Unix 秒、再写进本机 RTC。
     * 因为 CIPSNTPCFG 里时区填的是 0，拿到的直接是 UTC，不用再加减。 */
    else if (!strncmp(s_line, "+CIPSNTPTIME:", 13)) {
        Clock_SetFromSntpString(s_line + 13);
        DIAG_SetResp(s_line);
    }
    else if (!strncmp(s_line, "+CWJAP:", 7)) {
        g_esp_diag.wifi_err = (uint8_t)atoi(s_line + 7);
        DIAG_SetResp(s_line);
    } else if (strstr(s_line, "no such ssid")) {
        g_esp_diag.wifi_err = WIFI_ERR_NO_AP;      /* 老固件的说法 */
        DIAG_SetResp(s_line);
    } else if (!strcmp(s_line, "ERROR") && s_quiet_error) {
        /* 预料之中的 ERROR（比如没连接时发 AT+CIPCLOSE），不记到屏幕上 */
    } else {
        DIAG_SetResp(s_line);
    }

    if      (!strcmp(s_line, "OK"))             f_ok = 1;
    else if (!strcmp(s_line, "ERROR"))          f_error = 1;
    else if (!strcmp(s_line, "FAIL"))           f_fail = 1;
    else if (strstr(s_line, "SEND OK"))         f_send_ok = 1;
    else if (strstr(s_line, "SEND FAIL"))       f_send_fail = 1;
    else if (strstr(s_line, "WIFI GOT IP"))     f_got_ip = 1;
    else if (strstr(s_line, "WIFI DISCONNECT")) f_wifi_lost = 1;
    else if (strstr(s_line, "WIFI CONNECTED"))  { /* 还没拿到 IP，继续等 */ }
    else if (strstr(s_line, "CONNECT"))         f_connect = 1;   /* ALREADY CONNECTED 也算 */
    else if (strstr(s_line, "CLOSED"))          f_closed = 1;

    s_line_pos = 0;
}

/* =====================================================================
 * 3.5 v55：下行数据解析（订阅 → SUBACK → 入站 PUBLISH → 命令表）
 * ---------------------------------------------------------------------
 * 这一节是 v55 唯一新增的"读"逻辑。原来的 CONNACK 判断完全不动：
 * 收到的每个 +IPD 都先过 Inbound_Handle()，它只看两种控制包，
 * 认不出的一律放过，交给后面现成的 ConnAckCheck()。
 *
 * 为什么放在 +IPD 收齐的那一刻就解析，而不是等状态机下一轮：
 * 一条 +IPD 后面可能紧跟着 "SEND OK" 或另一条 +IPD，两者会挤在同一批
 * 字节里到达。以前 OTA 就栽在这种"同批到达"上（HTTP 头被当成文本行丢了）。
 * 边收边判，包一闭合就处理，才不会依赖"下一轮还能读到"。
 * ===================================================================== */

/*
 * 执行一条下行命令。
 *
 * 两个"必须挡掉"的情况，挡不住的后果都很实在：
 *
 * ① 自己发的 JSON 会被推回来
 *    MQTT 规定 broker 把消息发给所有订阅者，**包括发布者自己**。
 *    我们每 5 秒上报一条 JSON，订阅之后就会每 5 秒收到自己那条。
 *    这些正文一律以 '{' 开头，见到就丢。
 *
 * ② 保留消息（RETAIN）会被补发
 *    新订阅者一连上，服务器会把该主题"最后一条"补给它。如果那条
 *    正好是 reboot，就会变成：连上 → 收到 reboot → 重启 → 连上 → …
 *    永远上不了线。所以对 reboot / ota 这类"执行一次就变天"的命令，
 *    凡是 RETAIN=1 的一律不执行。
 *    ip= 是幂等的（改成同一个地址没有副作用），允许被补发重放 ——
 *    这反而是好事：换热点后板子一上线就自动用回旧地址。
 */
static void Cmd_Do(const char *raw, uint8_t retain)
{
    char    cmd[20];
    uint8_t i = 0, c = 0;

    /* 去首尾空白：网页输入框里很容易多带一个空格 */
    while (raw[i] == ' ' || raw[i] == '\t') i++;
    while (raw[i] && c < sizeof(cmd) - 1) cmd[c++] = raw[i++];
    cmd[c] = '\0';
    while (c > 0 && (cmd[c-1] == ' ' || cmd[c-1] == '\t')) cmd[--c] = '\0';

    if (c == 0) return;

    /* ① 自己的上报回环 */
    if (cmd[0] == '{') {
        if (g_esp_diag.cmd_ign < 65000) g_esp_diag.cmd_ign++;
        return;
    }

    /* ② 保留消息里的"破坏性"命令不执行（见上面注释） */
    if (retain && (!strcmp(cmd, "reboot") || !strcmp(cmd, "ota"))) {
        if (g_esp_diag.cmd_ign < 65000) g_esp_diag.cmd_ign++;
        return;
    }

    /* ③ 认命令 */
    if (!strcmp(cmd, "reboot")) {
        s_cmd_kind = MQTT_CMD_REBOOT;
    } else if (!strcmp(cmd, "ota")) {
        s_cmd_kind = MQTT_CMD_OTA;
    } else if (!strncmp(cmd, "ip=", 3) && cmd[3]) {
        /* IP 的合法性在这里不判 —— 交给 Ota_SetServerIp()。
         * 它要用同一份解析去写 Flash，判两次不如判一次，免得
         * "这里放行、那里拒绝"出现两套标准。 */
        strncpy(s_cmd_arg, cmd + 3, sizeof(s_cmd_arg) - 1);
        s_cmd_arg[sizeof(s_cmd_arg) - 1] = '\0';
        s_cmd_kind = MQTT_CMD_SETIP;
    } else {
        /* 不认识的内容：记下来但不执行，屏幕上能看到收到了什么。
         * （g_esp_diag 是 volatile 的，往里写字符串要显式去掉 volatile 修饰，
         *   否则 strncpy 的形参类型对不上，编译器会报 #167-D。） */
        if (g_esp_diag.cmd_ign < 65000) g_esp_diag.cmd_ign++;
        strncpy((char *)g_esp_diag.cmd_last, cmd, sizeof(g_esp_diag.cmd_last) - 1);
        g_esp_diag.cmd_last[sizeof(g_esp_diag.cmd_last) - 1] = '\0';
        return;
    }

    if (g_esp_diag.cmd_cnt < 65000) g_esp_diag.cmd_cnt++;
    strncpy((char *)g_esp_diag.cmd_last, cmd, sizeof(g_esp_diag.cmd_last) - 1);
    g_esp_diag.cmd_last[sizeof(g_esp_diag.cmd_last) - 1] = '\0';
}

/* 入站 PUBLISH：固定头 + 变长剩余长度 + 主题 + [包ID] + 正文 */
static void Publish_Handle(const uint8_t *b, uint16_t n)
{
    uint8_t  b0, qos, retain, k;
    uint16_t i, hdr, rem = 0, mul = 1, tlen, plen, c;
    char     cmd[20];

    /* 最小一包：2 字节头 + 2 字节主题长 + 至少 1 字节主题 */
    if (n < 5) return;

    b0     = b[0];
    qos    = (uint8_t)((b0 >> 1) & 0x03);
    retain = (uint8_t)(b0 & 0x01);

    /* 剩余长度：变长编码，最多 4 字节，每字节低 7 位有效 */
    i = 1;
    for (k = 0; k < 4 && i < n; k++) {
        uint8_t d = b[i++];
        rem = (uint16_t)(rem + (uint16_t)(d & 0x7F) * mul);
        if (!(d & 0x80)) break;
        mul = (uint16_t)(mul * 128);
    }
    hdr = i;                                  /* 正文起点（相对包尾计算用） */

    if ((uint32_t)i + 2 > n) return;
    tlen = (uint16_t)(((uint16_t)b[i] << 8) | b[i + 1]);
    i = (uint16_t)(i + 2);
    if ((uint32_t)i + tlen > n) return;        /* 主题被截断：这条不要 */
    i = (uint16_t)(i + tlen);
    if (qos) i = (uint16_t)(i + 2);            /* QoS>0 才有 2 字节包 ID */
    if (i >= n) return;                        /* 没有正文 */

    /* 按剩余长度切出本包边界：万一一条 +IPD 里塞了两个包，
     * 只处理第一个，别让后面的字节混进正文 */
    if (rem && (uint32_t)hdr + rem < n) n = (uint16_t)(hdr + rem);

    plen = (uint16_t)(n - i);
    c = 0;
    while (c < plen && c < sizeof(cmd) - 1) {
        char ch = (char)b[i + c];
        if (ch == '\r' || ch == '\n' || ch == '\0') break;
        cmd[c++] = ch;
    }
    cmd[c] = '\0';

    Cmd_Do(cmd, retain);
}

/* 一个 +IPD 的字节全部到齐时调用一次 */
static void Inbound_Handle(void)
{
    if (s_ipd_len == 0) return;

    if ((s_ipd[0] & 0xF0) == 0x30) {           /* PUBLISH 家族：0x30~0x3F */
        Publish_Handle(s_ipd, s_ipd_len);
    } else if ((s_ipd[0] & 0xF0) == 0x90) {    /* SUBACK：90 03 <包ID> <返回码> */
        s_suback_rc = (s_ipd_len >= 5) ? s_ipd[4] : 0x80;
        g_esp_diag.sub_ok = (s_suback_rc == 0x00) ? 1 : 0;
    }
    /* 其余（CONNACK 0x20 等）不在这里处理，留给状态机的 ConnAckCheck() */
}

/*
 * 把环形缓冲里的字节全部消化掉。逐字节判断，因为有三类东西混在一条流里。
 */
static void ESP_RxDrain(void)
{
    while (RX_Len() > 0) {
        uint8_t ch = RX_Read();

        /* (a) 正在收 +IPD 后面的二进制数据 */
        if (s_ipd_remain > 0) {
            if (s_ipd_len < sizeof(s_ipd)) s_ipd[s_ipd_len++] = ch;
            s_ipd_remain--;
            /* v55：这一包收齐了，立刻解析。不等到状态机下一轮 ——
             * 紧随其后的 "SEND OK" 或下一条 +IPD 可能就在同一批字节里，
             * 拖一步就可能被别的东西搅掉（OTA 曾栽在这上面）。 */
            if (s_ipd_remain == 0) Inbound_Handle();
            continue;
        }

        /* (b) 行结束 */
        if (ch == '\n') {
            LINE_Handle();
            continue;
        }
        if (ch == '\r') continue;

        /* (c) CIPSEND 提示符：只有一个 '>'，不带换行 */
        if (ch == '>') {
            f_prompt = 1;
            s_line_pos = 0;
            continue;
        }

        /* (d) 冒号：可能是 "+IPD,<长度>:" 的头，后面紧跟二进制 */
        if (ch == ':') {
            if (s_line_pos >= 5 && !strncmp(s_line, "+IPD,", 5)) {
                uint16_t n = (uint16_t)atoi(s_line + 5);
                if (n > sizeof(s_ipd)) n = sizeof(s_ipd);   /* 防脏数据 */
                s_ipd_len = 0;
                s_ipd_remain = n;
                s_line_pos = 0;
                continue;
            }
            if (s_line_pos < sizeof(s_line) - 1) s_line[s_line_pos++] = ':';
            continue;
        }

        /* (e) 普通字符，攒成一行 */
        if (s_line_pos < sizeof(s_line) - 1) s_line[s_line_pos++] = ch;
    }
}

/* ==================== 4. MQTT 报文（手写，不引第三方库） ==================== */

/* 变长剩余长度编码（低 7 位有效，最高位是"还有后续字节"标志） */
static uint8_t EncodeLen(uint16_t len, uint8_t *out)
{
    uint8_t n = 0;
    do {
        uint8_t b = len % 128;
        len /= 128;
        if (len > 0) b |= 0x80;
        out[n++] = b;
    } while (len > 0);
    return n;
}

/* CONNECT 报文
 *
 * v23：不再"猜凭据怎么填"了。凭据来源改成配置宏，行为由 MQTT_USE_AUTH 决定：
 *   MQTT_USE_AUTH = 0 → 只报 ClientID，不带用户名字段（巴法云官方"方式一"）
 *   MQTT_USE_AUTH = 1 → ClientID + 用户名 + 密码（ThingsCloud 等标准平台）
 *
 * 为什么要有两种？因为"认你是谁"的方式各家不同：
 *   巴法云：私钥当 ClientID，用户名密码留空，多填反而被拒（回 5）
 *   ThingsCloud：Username=AccessToken，Password=ProjectKey，ClientID 随便
 * 与其写死一种，不如让配置来说话 —— 换平台只改 config.h。
 */
static void MQTT_BuildConnect(uint8_t *buf, uint16_t *out_len)
{
#if MQTT_PROTO_V311
    const char *proto = "MQTT";      /* v3.1.1 */
    const uint8_t level = 4;
#else
    const char *proto = "MQIsdp";    /* v3.1 */
    const uint8_t level = 3;
#endif
    const uint16_t plen   = (uint16_t)strlen(proto);
    const uint16_t cidlen = (uint16_t)strlen(MQTT_CLIENT_ID);
    uint16_t p = 0;

#if MQTT_USE_AUTH
    const uint16_t ulen  = (uint16_t)strlen(MQTT_USER);
    const uint16_t pwlen = (uint16_t)strlen(MQTT_PASS);
#endif
/* v45：删掉了原来的 #else 分支（ulen/pwlen 都赋 0）。
 * 巴法云用 MQTT_USE_AUTH=0，这两个变量在 #if 外面一个都不引用，
 * 留着只会报两条 "declared but never referenced" 警告。
 * 删掉之后，两个平台都是 0 warning。 */

    /* 剩余长度 = 协议名(2+plen) + 版本(1)+标志(1)+保活(2) + ClientID(2+cidlen)
     *          + [用户名(2+ulen)] + [密码(2+pwlen)] */
    uint16_t remain = (uint16_t)(2 + plen + 4 + (uint16_t)(2 + cidlen));
#if MQTT_USE_AUTH
    remain = (uint16_t)(remain + (uint16_t)(2 + ulen) + (uint16_t)(2 + pwlen));
#endif

    uint8_t flags = 0x02;                  /* 清会话 */
#if MQTT_USE_AUTH
    flags = (uint8_t)(flags | 0x80);       /* 带用户名 */
    if (pwlen) flags = (uint8_t)(flags | 0x40);   /* 带密码 */
#endif

    buf[p++] = 0x10;                       /* CONNECT 固定报头 */
    p += EncodeLen(remain, &buf[p]);

    buf[p++] = (uint8_t)(plen >> 8);       /* 协议名长度 */
    buf[p++] = (uint8_t)(plen & 0xFF);
    memcpy(&buf[p], proto, plen); p += plen;
    buf[p++] = level;                      /* 协议版本 */
    buf[p++] = flags;
    buf[p++] = 0x00; buf[p++] = 0x78;      /* 保活 120 秒（平台要求 ≥60） */

    buf[p++] = (uint8_t)(cidlen >> 8);     /* ClientID */
    buf[p++] = (uint8_t)(cidlen & 0xFF);
    memcpy(&buf[p], MQTT_CLIENT_ID, cidlen); p += cidlen;

#if MQTT_USE_AUTH
    buf[p++] = (uint8_t)(ulen >> 8);       /* 用户名 */
    buf[p++] = (uint8_t)(ulen & 0xFF);
    if (ulen) { memcpy(&buf[p], MQTT_USER, ulen); p += ulen; }

    buf[p++] = (uint8_t)(pwlen >> 8);      /* 密码 */
    buf[p++] = (uint8_t)(pwlen & 0xFF);
    if (pwlen) { memcpy(&buf[p], MQTT_PASS, pwlen); p += pwlen; }
#endif

    *out_len = p;
}

/* PUBLISH 报文（QoS 0，发完不管，最简单最省 RAM） */
static uint16_t MQTT_BuildPublish(const char *json, uint8_t *buf)
{
    uint16_t topic_len = (uint16_t)strlen(MQTT_TOPIC);
    uint16_t msg_len   = (uint16_t)strlen(json);
    uint16_t remain    = (uint16_t)(2 + topic_len + msg_len);
    uint16_t p = 0;

    buf[p++] = 0x30;                       /* PUBLISH, QoS 0 */
    p += EncodeLen(remain, &buf[p]);
    buf[p++] = (uint8_t)(topic_len >> 8);
    buf[p++] = (uint8_t)(topic_len & 0xFF);
    memcpy(&buf[p], MQTT_TOPIC, topic_len); p += topic_len;
    memcpy(&buf[p], json, msg_len);         p += msg_len;
    return p;
}

/* SUBSCRIBE 报文（QoS 0，v55）
 *
 *  0x82                 固定头：类型 8(SUBSCRIBE) | 低 4 位必须为 0010
 *                        —— 这一位是协议里规定的，写成 0x80 会被服务器
 *                           直接断开连接（不是回 ERROR，是断链，很难查）
 *  <剩余长度>
 *  0x00 0x01            包标识符。QoS 0 本来不需要，但报文格式要求必须有
 *  0x00 <len>           主题长度
 *  <主题>
 *  0x00                 请求的 QoS = 0
 *
 * 为什么订阅和上报用同一个主题：
 *   巴法云的控制台是"选中哪个主题就往哪个主题发"，用同一个主题，
 *   用户不用再学一个新名字，网页上那个输入框直接就能发命令。
 *   代价是自己上报的 JSON 会被推回来 —— Cmd_Do() 里用 '{' 挡掉了。
 */
static uint16_t MQTT_BuildSubscribe(const char *topic, uint8_t *buf)
{
    uint16_t tlen   = (uint16_t)strlen(topic);
    uint16_t remain = (uint16_t)(2 + 2 + tlen + 1);
    uint16_t p = 0;

    buf[p++] = 0x82;
    p += EncodeLen(remain, &buf[p]);
    buf[p++] = 0x00; buf[p++] = 0x01;        /* 包 ID */
    buf[p++] = (uint8_t)(tlen >> 8);
    buf[p++] = (uint8_t)(tlen & 0xFF);
    memcpy(&buf[p], topic, tlen); p += tlen;
    buf[p++] = 0x00;                          /* QoS 0 */
    return p;
}

/* ==================== 5. 非阻塞状态机 ==================== */

/* 状态编号见 esp8266_mqtt.h 里的 ESP_STATE_xxx */
static uint8_t  s_state      = ESP_STATE_IDLE;
/* v21：当前正在试第几种凭据填法。
 *   默认从 **3（只填 ClientID）** 开始，这是巴法云官方文档的方式一：
 *   "用户私钥作为客户端ID，连接时用户名和密码为空，或随意填写"。
 *   一旦填了用户名，部分服务器实现会转去校验"方式二"（用户名必须是 appID），
 *   反而更容易被拒成 5（未授权）—— v20 就是踩了这个坑。
 *
 * v23：这段不再是"猜"，而是读 config.h 里的 MQTT_USE_AUTH 决定，
 *      所以原来的 s_cred_mode 已经删掉了。 */
static uint32_t s_t_enter    = 0;       /* 进入本状态的时刻 */
static uint32_t s_timeout    = 0;       /* 本状态最多等多久 */
static uint32_t s_t_last     = 0;       /* 最近一次发数据出去的时刻（给心跳用） */

static uint8_t  s_at_try     = 0;       /* AT 试了几次 */

/* v30：连续失败次数（成功上线就清零）。
 * 用来做指数退避：5 → 10 → 20 → 40 → 80 → 120 秒。
 * 和 g_esp_diag.retry_cnt 不是一回事：那个是累计值，只给屏幕看，
 * 一直不清零，拿它算退避会越退越长，最后永远连不上。 */
static uint8_t  s_fail_streak = 0;
static char     s_cmd[96];              /* 拼指令用的临时区 */

/* 一次发送（CIPSEND）三要素：发什么、多长、发完去哪 */
static uint8_t  s_pkt[192];
static uint16_t s_pkt_len    = 0;
static uint8_t  s_send_next  = ESP_STATE_IDLE;

/* 诊断阶段号：1=AT 2=WiFi 3=TCP 4=MQTT 5=在线 */
static uint8_t StageOf(uint8_t st)
{
    switch (st) {
    case ESP_STATE_ESCAPE:
    case ESP_STATE_AT:
    case ESP_STATE_ATE0:
    case ESP_STATE_CWMODE:
    case ESP_STATE_CIPMODE:
    case ESP_STATE_AUTOCONN:
    case ESP_STATE_CIPCLOSE:    return 1;
    case ESP_STATE_CWJAP:       return 2;
    case ESP_STATE_SCAN:        return 2;    /* 扫描也算"在弄 WiFi" */
    case ESP_STATE_SNTP_CFG:    return 2;    /* v26：校时也归在"WiFi 已通"阶段 */
    case ESP_STATE_SNTP_WAIT:   return 2;
    case ESP_STATE_SNTP_GET:    return 2;
    case ESP_STATE_CIPSTART:    return 3;
    case ESP_STATE_SEND_PROMPT:
    case ESP_STATE_SEND_DATA:
    case ESP_STATE_WAIT_ACK:
    case ESP_STATE_SUBACK:      return 4;    /* v55：订阅也算 MQTT 握手的一步 */
    case ESP_STATE_ONLINE:      return 5;
    default:                    return 0;
    }
}

static void ESP_Goto(uint8_t st, uint32_t timeout_ms)
{
    Flags_Clear();
    s_state   = st;
    s_t_enter = HAL_GetTick();
    s_timeout = timeout_ms;
    g_esp_diag.stage     = StageOf(st);
    g_esp_diag.cur_state = st;      /* v18：把原始状态号也存下来，屏幕直接显示 */
    /*
     * 只有"真上线"才把标志置 1。
     * 注意这里不能反过来把 0 写回去：发一条数据要经过 SEND_PROMPT/SEND_DATA
     * 两个中间状态，如果在这里清 0，主循环就会把"正在发"误判成"掉线"。
     * 掉线的清 0 由 ESP_Fail() 和 ONLINE 里检测到 CLOSED 的分支负责。
     */
    if (st == ESP_STATE_ONLINE) {
        g_mqtt_connected = 1;
        s_t_last = HAL_GetTick();       /* 心跳计时从现在起算 */
    }
}

static uint8_t TimedOut(void)
{
    return ((HAL_GetTick() - s_t_enter) >= s_timeout) ? 1 : 0;
}

/* 失败 → 记录卡在哪一步 → 歇一会儿再从头来（不阻塞） */
static void ESP_Fail(void)
{
    uint32_t wait = ESP_RETRY_MS;
    uint8_t  i;

    g_mqtt_connected = 0;
    if (g_esp_diag.retry_cnt < 9999) g_esp_diag.retry_cnt++;
    g_esp_diag.mqtt_ok = 0;
    g_esp_diag.sub_ok  = 0;         /* v55：连接没了，订阅自然也没了 */

    /* v30：连续失败指数退避。
     * 第一次失败还是 5 秒（网络抖一下，马上就能回来）；
     * 一直连不上就翻倍，封顶 2 分钟。
     * 平台流控关禁闭 30 分钟时，这样只敲 15 次门，
     * 而不是拿 5 秒一次硬敲 360 次 —— 既不耗电，也不刷屏。 */
    if (s_fail_streak < 6) s_fail_streak++;
    for (i = 1; i < s_fail_streak; i++) {
        wait <<= 1;
        if (wait >= ESP_BACKOFF_MAX_MS) { wait = ESP_BACKOFF_MAX_MS; break; }
    }

    s_state   = ESP_STATE_BACKOFF;
    s_t_enter = HAL_GetTick();
    s_timeout = wait;

    /* v29：整条链路断了，在途的发布包一律算失败。
     * 不这么做的话，上层会一直等一个永远不会来的 SEND OK，
     * 队列就卡死在那儿了。 */
    if (s_pub_busy) {
        s_pub_res  = 2;
        s_pub_busy = 0;
    }
}

/*
 * 发起一次"分包发送"：先 AT+CIPSEND=<长度>，等 '>'，再灌数据，等 SEND OK。
 * 返回 1=已开始，0=缓冲区不够（极少发生）
 */
static uint8_t ESP_StartSend(const uint8_t *data, uint16_t len, uint8_t next_state)
{
    if (len == 0 || len > sizeof(s_pkt)) return 0;
    if (TX_Room() < (uint16_t)(len + 24)) return 0;     /* 指令 + 数据都要放得下 */

    memcpy(s_pkt, data, len);
    s_pkt_len   = len;
    s_send_next = next_state;

    snprintf(s_cmd, sizeof(s_cmd), "AT+CIPSEND=%u", (unsigned)len);
    ESP_Goto(ESP_STATE_SEND_PROMPT, 3000);
    TX_Cmd(s_cmd);
    return 1;
}

/* 是否正在发送中（用来防止重入） */
static uint8_t SendBusy(void)
{
    return (s_state == ESP_STATE_SEND_PROMPT || s_state == ESP_STATE_SEND_DATA) ? 1 : 0;
}

/* v26：把"连服务器"这个动作包成一个函数。
 * 校时流程有三个分支都要走这一步（成功/不支持/超时），
 * 写三遍太容易漏改，抽出来只有一处。 */
static void ESP_DoCipStart(void)
{
    ESP_Goto(ESP_STATE_CIPSTART, TCP_CONNECT_TIMEOUT_MS);
    snprintf(s_cmd, sizeof(s_cmd), "AT+CIPSTART=\"TCP\",\"%s\",%d",
             MQTT_SERVER, MQTT_PORT);
    TX_Cmd(s_cmd);
}

/* v26：对外暴露"现在能不能安全地卡几百毫秒"。
 * history.c 写 Flash 之前会问这一句。 */
uint8_t ESP8266_MQTT_Busy(void)
{
    switch (s_state) {
    case ESP_STATE_SEND_PROMPT:   /* 等 '>'，3 秒内没吃掉提示符就失败 */
    case ESP_STATE_SEND_DATA:     /* 等 SEND OK */
    case ESP_STATE_WAIT_ACK:      /* 等 CONNACK */
    case ESP_STATE_SUBACK:        /* v55：等 SUBACK，最长 3 秒 */
    case ESP_STATE_CIPSTART:      /* 等 TCP CONNECT */
    case ESP_STATE_SNTP_GET:      /* 等时间字符串 */
        return 1;
    default:
        return 0;
    }
}

/* 在收到的 MQTT 数据里找 CONNACK：0x20 0x02 <标志> <返回码> */
static uint8_t ConnAckCheck(uint8_t *rc)
{
    for (uint8_t i = 0; (uint8_t)(i + 3) < s_ipd_len; i++) {
        if (s_ipd[i] == 0x20 && s_ipd[i+1] == 0x02) {
            *rc = s_ipd[i+3];
            return 1;
        }
    }
    return 0;
}

/* ==================== 6. 对外接口 ==================== */

/* 初始化：只做准备动作，立刻返回 */
void ESP8266_MQTT_Init(void)
{
    s_rd = s_wr = 0;
    s_tx_rd = s_tx_wr = 0;
    Flags_Clear();
    s_ipd_len = 0;
    s_ipd_remain = 0;
    g_mqtt_connected = 0;
    g_esp_diag.stage = 0;
    g_esp_diag.mqtt_rc = 0xFF;      /* v20：还没收到 CONNACK，先标成"无应答" */

    /* v55：下行通道的初值 */
    s_suback_rc = 0xFF;
    s_cmd_kind  = MQTT_CMD_NONE;
    s_cmd_arg[0] = '\0';
    g_esp_diag.sub_ok = 0;

    /* ★ 关键一步：打开 USART1 的"收到数据"中断。
     *   v13 就是漏了这一句，HAL_UART_Init 不会自动开，于是永远收不到 AT 应答。
     *   同时清掉可能残留的错误标志，避免一上电就卡在中断里。 */
    __HAL_UART_CLEAR_FLAG(&huart1, UART_FLAG_RXNE | UART_FLAG_ORE |
                                  UART_FLAG_FE   | UART_FLAG_NE | UART_FLAG_PE);
    SET_BIT(USART1->CR1, USART_CR1_RXNEIE);

    s_state   = ESP_STATE_IDLE;
    s_t_enter = HAL_GetTick();
    s_timeout = 0;
}

uint8_t ESP8266_MQTT_State(void)
{
    return s_state;
}

/* ==================== 7. 状态机本体：一次一小步 ==================== */

void ESP8266_MQTT_Task(void)
{
    /* v19：把"通电证据"同步到诊断结构，屏幕第3页就能看到 */
    g_esp_diag.rx_bytes = s_rx_bytes;
    g_esp_diag.tx_bytes = s_tx_bytes;

    /* 第 0 步（每轮都做）：把串口收到的字节全部消化成"事件" */
    ESP_RxDrain();

    switch (s_state) {

    /* ---- 还没开始：上电后等 1.5 秒让 ESP 固件彻底就绪，再发 +++ 逃生 ---- */
    case ESP_STATE_IDLE:
        /*
         * v19：原来是 300ms，太急了。ESP8266 上电到 AT 就绪通常要 1~2 秒，
         * 这期间它还在 74880 波特率吐启动日志，这时候发的 +++ 和 AT 全被忽略，
         * 表现就是"发出去没反应"。放到 1.5 秒基本能避开发动期。
         */
        if ((HAL_GetTick() - s_t_enter) >= 1500) {
            s_at_try = 0;
            ESP_Goto(ESP_STATE_ESCAPE, 1500);
            TX_Push((const uint8_t *)"+++", 3);   /* 注意：不带 \r\n，且前后各留 1 秒安静 */
        }
        break;

    /*
     * ---- 逃生：把可能残留的"透传模式"踢出来 ----
     * v13 用的是透传，如果只复位了 STM32 而没给 ESP 断电，ESP 还停在透传里，
     * 这时候发 AT 会被当成普通数据发给云端，永远收不到 OK。
     * 三个加号就是透传模式的"退出键"，成功会回 OK。
     * 如果本来就不在透传里，它只会回一个 ERROR，忽略即可。
     */
    case ESP_STATE_ESCAPE:
        if (f_ok || f_error || TimedOut()) {
            ESP_Goto(ESP_STATE_AT, 1000);
            TX_Cmd("AT");
        }
        break;

    /* ---- AT 探活：最多试 15 次（v19 从 5 次放宽，模块刚上电时容易漏应答） ---- */
    case ESP_STATE_AT:
        if (f_ok) {
            g_esp_diag.at_ok = 1;
            ESP_Goto(ESP_STATE_ATE0, 800);
            TX_Cmd("ATE0");                    /* 关回显，后面解析更干净 */
        } else if (f_error || TimedOut()) {
            s_at_try++;
            if (s_at_try >= 15) {
                g_esp_diag.at_ok = 0;
                g_esp_diag.stage = 1;          /* 卡在 AT：查供电/TX-RX交叉/IO0/波特率 */
                ESP_Fail();
            } else {
                ESP_Goto(ESP_STATE_AT, 1000);
                TX_Cmd("AT");
            }
        }
        break;

    /* ---- 关回显：成功失败都往下走 ---- */
    case ESP_STATE_ATE0:
        if (f_ok || f_error || TimedOut()) {
            ESP_Goto(ESP_STATE_CWMODE, 2000);
            TX_Cmd("AT+CWMODE=1");             /* 1 = 只做 Station，不建热点 */
        }
        break;

    /*
     * ---- 设 STA 模式 ----
     * ★ v15 补上的 case：v14 把这一步漏了。
     *   流程是"上一个状态负责发下一个状态的指令"，ATE0 发完 AT+CWMODE=1
     *   就跳到 CWMODE 状态，可 v14 里根本没有 case ESP_STATE_CWMODE，
     *   于是掉进 default 又回到 IDLE，无限循环：
     *      AT → ATE0 → (掉回起点) → AT → ATE0 → ...
     *   永远走不到连 WiFi，而且一次失败都不算，所以屏幕上是
     *   A1 W0 T0 M0 R0 这个"看起来在干活、其实原地打转"的画面。
     */
    case ESP_STATE_CWMODE:
        if (f_ok || f_error || TimedOut()) {
            /*
             * v18 关键改动：上电后第一次先扫一圈周边 WiFi，把它排进正常流程的
             * 必经步骤（AT → ATE0 → CWMODE → **这里**）。
             * 为什么放这个位置：
             *   1. AT 已经通了，说明模块活着；
             *   2. 还没开始连 WiFi，模块空闲，不会回 "busy p..."；
             *   3. 是"绕不过去的一步"，只要程序跑起来就一定会扫，
             *      不像 v17 那样挂在"失败后顺便扫"的条件里，实测没跑起来。
             */
            if (g_esp_diag.scan_done == 0) {
                s_after_scan        = 0;        /* 0 = 上电必经这次，扫完继续往下走 */
                s_scan_cnt          = 0;
                s_scan_found        = 0;
                s_scan_name[0]      = '\0';
                g_esp_diag.scanning = 1;        /* 屏幕显示 SCANNING */
                s_quiet_error       = 1;        /* 扫描时模块忙，ERROR 不算线索 */
                ESP_Goto(ESP_STATE_SCAN, 15000);
                TX_Cmd("AT+CWLAP");
            } else {
                ESP_Goto(ESP_STATE_CIPMODE, 1500);
                TX_Cmd("AT+CIPMODE=0");         /* 0 = 普通模式（不再是透传） */
            }
        }
        break;

    /* ---- 关自动重连：避免它和我们抢，导致 CWJAP 回 busy p... ---- */
    case ESP_STATE_CIPMODE:
        if (f_ok || f_error || TimedOut()) {
            ESP_Goto(ESP_STATE_AUTOCONN, 1500);
            TX_Cmd("AT+CWAUTOCONN=0");         /* 别让模块自己抢着重连存的旧 WiFi */
        }
        break;

    /* ---- 清旧连接：报 ERROR 很正常（本来就没连接），忽略 ---- */
    case ESP_STATE_AUTOCONN:
        if (f_ok || f_error || TimedOut()) {
            ESP_Goto(ESP_STATE_CIPCLOSE, 1500);
            s_quiet_error = 1;                 /* 下一句 AT+CIPCLOSE 的 ERROR 不算线索 */
            TX_Cmd("AT+CIPCLOSE");             /* 清掉上次没断干净的连接 */
        }
        break;

    /* ---- 清旧连接完成 → 发连 WiFi 的指令 ---- */
    case ESP_STATE_CIPCLOSE:
        if (f_ok || f_error || TimedOut()) {
            g_esp_diag.wifi_err = 0;           /* 新的尝试，原因码清零 */
            s_quiet_error = 0;                 /* 从这句起，ERROR 都是真线索 */
            ESP_Goto(ESP_STATE_CWJAP, WIFI_JOIN_TIMEOUT_MS);
            snprintf(s_cmd, sizeof(s_cmd), "AT+CWJAP=\"%s\",\"%s\"", WIFI_SSID, WIFI_PASS);
            TX_Cmd(s_cmd);
        }
        break;

    /*
     * ---- 连 WiFi ----
     * 注意：CWJAP 的应答是 "WIFI CONNECTED / WIFI GOT IP / OK" 好几行，
     * 只有最后那个 OK 才是"整件事结束了"。所以这里必须等 OK 才往下走，
     * 否则那个晚到的 OK 会被下一个状态误认为是自己的应答（踩过这个坑）。
     */
    case ESP_STATE_CWJAP:
        if (f_got_ip) g_esp_diag.wifi_ok = 1;   /* 拿到 IP 了，先记下来 */
        if (f_ok) {
            g_esp_diag.wifi_ok = 1;
            g_esp_diag.wifi_err = 0;
            g_esp_diag.stage = 2;              /* v26：还在校时这一段 */

            /* v26 新增：连上 WiFi 之后、连服务器之前，先对一次表。
             * 为什么插在这里：
             *   1. NTP 只需要 WiFi 通，不需要 TCP，所以能放在 CIPSTART 前；
             *   2. 放前面就不会跟"连服务器"的 CONNECT/OK 应答搅在一起；
             *   3. 只花 1.5~3 秒，比连 TCP 本身还快，不影响体验。 */
            ESP_Goto(ESP_STATE_SNTP_CFG, 1500);
            TX_Cmd("AT+CIPSNTPCFG=1,0,\"ntp.aliyun.com\"");
        } else if (f_fail || f_error || TimedOut()) {
            /*
             * 注意 v15 去掉了这里的 f_wifi_lost（WIFI DISCONNECT）：
             * 模块开始连新 AP 时，会先报一句 "WIFI DISCONNECT"（把旧连接拆掉），
             * 然后才真正去连。v14 把它当成失败，于是刚拆完就判死刑了。
             */
            char msg[24];
            g_esp_diag.wifi_ok = 0;
            g_esp_diag.stage  = 2;             /* 卡在 WiFi：查名字/密码/是不是 5G */

            /* 把失败原因翻译成人话，屏幕第3页就靠这个信息（只显示12个字符） */
            if (g_esp_diag.wifi_err == WIFI_ERR_PASSWORD)      strcpy(msg, "PWD ERR(2)");
            else if (g_esp_diag.wifi_err == WIFI_ERR_NO_AP)    strcpy(msg, "NO AP(3)");
            else if (g_esp_diag.wifi_err == WIFI_ERR_TIMEOUT)  strcpy(msg, "JOIN TMO(1)");
            else if (g_esp_diag.wifi_err == WIFI_ERR_JOINFAIL) strcpy(msg, "JOIN FAIL4");
            else if (TimedOut())                               strcpy(msg, "NO REPLY");
            else                                               strcpy(msg, "WIFI FAIL");
            DIAG_SetResp(msg);

            ESP_Fail();

            /*
             * v16：扫一圈周围，看看"附近到底有没有叫这个名字的 WiFi"。
             *   扫到 N 个、其中包含目标名  → 名字没错，问题在密码/频段/信号
             *   扫到 N 个、但不含目标名    → 名字写错了，或者那个是 5G
             *   一个都没扫到               → 模块射频/供电有问题，或者只开了 5G
             *
             * v17：改成「第一次失败就扫」。v16 要连续失败 3 次才扫，
             * 一轮 21 秒，等于上电后 63 秒屏幕才第一次出结果，
             * 人一看是 "--" 就以为扫描坏了。
             * 扫成功过之后改为每 3 次复扫一次，避免刷屏。
             */
            if (g_esp_diag.scan_done != 1 || (g_esp_diag.retry_cnt % 3) == 0) {
                s_scan_pending = 1;    /* 真正的扫描在 BACKOFF 结束时执行 */
            }
        }
        break;

    /* ---- 扫周边 WiFi：只数个数、只看有没有目标名，结果放到第4/5页 ---- */
    case ESP_STATE_SCAN:
        if (f_ok || f_error || TimedOut()) {
            g_esp_diag.scanning = 0;
            if (f_ok) {
                uint8_t k = 0;
                g_esp_diag.scan_done  = 1;     /* 1=这次扫描有效 */
                g_esp_diag.scan_cnt   = s_scan_cnt;
                g_esp_diag.scan_found = s_scan_found;
                /* g_esp_diag 是 volatile，不能用 strncpy（类型不兼容会报警告），
                 * 逐字节抄一遍，正好也把长度（13 字节）管住。 */
                while (k < sizeof(g_esp_diag.scan_name) - 1 && s_scan_name[k]) {
                    g_esp_diag.scan_name[k] = s_scan_name[k];
                    k++;
                }
                g_esp_diag.scan_name[k] = '\0';
                DIAG_SetResp(s_scan_found ? "SCAN:HAS IT" : "SCAN:NO IT");
            } else if (TimedOut()) {
                /* 15 秒还没回 OK：CWLAP 本身慢，给一次机会再来，不算失败 */
                g_esp_diag.scan_done = 2;
                DIAG_SetResp("SCAN TIMEOUT");
            } else {
                g_esp_diag.scan_done  = 2;     /* 2=这次没扫成（模块忙/回 ERROR） */
                DIAG_SetResp("SCAN FAILED");
            }
            /* 扫完了。接下来去哪，看这次扫描是谁安排的：
             *   s_after_scan == 0 → 上电必经那次，继续走正常流程（CIPMODE）
             *   s_after_scan == 1 → 连 WiFi 失败后复扫，回 BACKOFF 重来一轮
             * v18 这个"分流"是必须的：v17 扫完一律回 BACKOFF，
             * 结果上电第一次也变成"扫完就去重连"，把正常流程给跳过了。 */
            s_quiet_error = 0;
            if (s_after_scan == 0) {
                ESP_Goto(ESP_STATE_CIPMODE, 1500);
                TX_Cmd("AT+CIPMODE=0");
            } else {
                s_state   = ESP_STATE_BACKOFF;
                s_t_enter = HAL_GetTick();
                s_timeout = ESP_RETRY_MS;
            }
        }
        break;

    /* =================== v26：SNTP 对表（三步） ===================
     *
     * 为什么要三步？因为这一问有两个等待，性质完全不同：
     *   CIPSNTPCFG  → 等 ESP 回 OK（配置收到没）
     *   然后要静等 1.5 秒 → ESP 内部去问 NTP 服务器、拿到结果
     *   CIPSNTPTIME? → 再问一次"现在几点"
     *
     * 如果合成一步，那 1.5 秒没地方放 —— 状态机是"到点就检查"的，
     * 没有"睡一会儿再干下一件事"的原语。拆成三步，每步都有
     * 自己的超时，干净利落。
     */

    /* 第一步：告诉 ESP 用哪个服务器、什么时区 */
    case ESP_STATE_SNTP_CFG:
        if (f_ok || f_error || TimedOut()) {
            /* ★ 不管上次成没成，这里都要重新判一次。
             *   曾经踩过：重连时如果沿用上次的"失败"标记，
             *   这次明明成功了也会被跳过，永远不再校时。 */
            g_clock_sntp_ok = f_ok ? 0 : 2;

            /* 没有这个指令（AT 固件 1.5.0 之前）或模块忙到超时，
             * 都当"不支持"处理：不影响联网，只是拿不到准确时间。
             * 绝不能因为这个卡死整个连接流程。 */
            ESP_Goto(ESP_STATE_SNTP_WAIT, 1500);
        }
        break;

    /* 第二步：纯等待。ESP 内部要 1 秒左右才把时间同步下来，
     * 这时候去问，它会回 "Thu Jan 01 00:00:00 1970"（等于还没同步）。 */
    case ESP_STATE_SNTP_WAIT:
        if (TimedOut()) {
            if (g_clock_sntp_ok == 2) {
                /* 上一步就知道不支持，别再浪费时间问了，直接连服务器 */
                ESP_DoCipStart();
            } else {
                ESP_Goto(ESP_STATE_SNTP_GET, 3000);
                TX_Cmd("AT+CIPSNTPTIME?");
            }
        }
        break;

    /* 第三步：问时间，解析在 LINE_Handle 里做（认 "+CIPSNTPTIME:" 开头） */
    case ESP_STATE_SNTP_GET:
        /* 必须等 OK 才走，不能一看到时间字符串就走 ——
         * 这一问的应答是两行（时间 + OK），提前跳走的话，
         * 那个晚到的 OK 会被 CIPSTART 当成"TCP 连接成功"，
         * 于是看起来秒连上、实际根本没连。这个坑 v14 就踩过。 */
        if (f_ok || f_error || TimedOut()) {
            if (g_clock_sntp_ok == 0) g_clock_sntp_ok = 2;  /* 没解析到有效时间 */
            g_esp_diag.stage = 3;
            ESP_DoCipStart();
        }
        break;

    /* ---- 连云端 TCP ---- */
    case ESP_STATE_CIPSTART:
        /* 应答是 "CONNECT" 然后 "OK"，同样以最后的 OK 为准 */
        if (f_connect) g_esp_diag.tcp_ok = 1;   /* 已看到 CONNECT，链路通了 */
        if (f_ok) {
            g_esp_diag.tcp_ok = 1;
            g_esp_diag.stage = 4;
            /* 立刻发 MQTT CONNECT（走分包发送流程），发完等 CONNACK */
            {
                /* v20：缓冲区从 96 加到 160。
                 * 加上用户名+密码后 CONNECT 报文长约 114 字节，
                 * 用 96 会发生栈溢出，把相邻变量踩坏（很难查的怪问题）。 */
                uint8_t  pkt[160];
                uint16_t len;
                MQTT_BuildConnect(pkt, &len);
                if (!ESP_StartSend(pkt, len, ESP_STATE_WAIT_ACK)) ESP_Fail();
            }
        } else if (f_error || f_closed || TimedOut()) {
            g_esp_diag.tcp_ok = 0;
            g_esp_diag.stage  = 3;             /* 卡在 TCP：查 DNS/端口/路由器能不能上网 */
            ESP_Fail();
        }
        break;

    /* ---- 等 '>' 提示符 ---- */
    case ESP_STATE_SEND_PROMPT:
        if (f_prompt) {
            TX_Push(s_pkt, s_pkt_len);         /* 把 MQTT 报文灌进去 */
            s_t_last = HAL_GetTick();
            ESP_Goto(ESP_STATE_SEND_DATA, 4000);
        } else if (f_error || TimedOut()) {
            g_esp_diag.stage = 4;
            if (s_send_next == ESP_STATE_ONLINE) {   /* v29：发布包失败 */
                s_pub_res  = 2;
                s_pub_busy = 0;
            }
            ESP_Fail();
        }
        break;

    /* ---- 等 SEND OK ---- */
    case ESP_STATE_SEND_DATA:
        if (f_send_ok) {
            uint8_t next = s_send_next;
            if (next == ESP_STATE_ONLINE) {
                if (g_esp_diag.pub_cnt < 9999) g_esp_diag.pub_cnt++;
                /* v29：这才是"云端真收到了"的时刻（AT 层确认） */
                s_pub_res  = 1;
                s_pub_busy = 0;
            }
            /* v55：SUBSCRIBE 发完要去等 SUBACK，给它 3 秒；
             * 上线（ONLINE）不需要超时，所以还是 0。 */
            {
                uint32_t tmo = (next == ESP_STATE_WAIT_ACK) ? MQTT_ACK_TIMEOUT_MS
                             : (next == ESP_STATE_SUBACK)   ? 3000UL
                             : 0UL;
                ESP_Goto(next, tmo);
            }
        } else if (f_send_fail || f_error || TimedOut()) {
            g_esp_diag.stage = 4;
            /* v29：发布包失败，告诉上层"别推进已发送" */
            if (s_send_next == ESP_STATE_ONLINE) {
                s_pub_res  = 2;
                s_pub_busy = 0;
            }
            ESP_Fail();
        }
        break;

    /* ---- 等云端 CONNACK ---- */
    case ESP_STATE_WAIT_ACK:
    {
        uint8_t rc = 0;
        if (ConnAckCheck(&rc)) {
            g_esp_diag.mqtt_rc = rc;           /* v20：把返回码留住，屏幕能看 */
            if (rc == 0x00) {
                g_esp_diag.mqtt_ok = 1;        /* 云端接受了，正式上线 */
                g_esp_diag.stage   = 5;
                s_fail_streak = 0;             /* v30：连上了，退避清零 */

                /* v55：握手通过后第一件事是订阅下行主题。
                 *
                 * 顺序不能反：MQTT 协议规定 CONNECT 被接受（CONNACK=0）之后
                 * 才允许发 SUBSCRIBE。提前发，服务器不是回一个错误码，
                 * 而是直接断开 TCP —— 表现是"每连必断"，很难看出原因。
                 *
                 * 订阅失败不致命：上报是上行、订阅是下行，断了下行顶多少
                 * 了远程命令，数据照传。所以不走 ESP_Fail()，由下面的
                 * SUBCACK 分支统一收尾（超时也照样去 ONLINE）。 */
                s_suback_rc = 0xFF;
                {
                    uint8_t  sub[48];
                    uint16_t slen = MQTT_BuildSubscribe(MQTT_SUB_TOPIC, sub);
                    if (!ESP_StartSend(sub, slen, ESP_STATE_SUBACK)) ESP_Fail();
                }
            } else {
                /* rc: 1=协议版本不对 2=ClientID 被拒 4=用户名密码错 5=没授权
                 *
                 * v21：rc≠0 说明"报文格式没问题、云端确实看懂了，但凭据不被接受"。
                 * 这时自动换下一种填法再试，四种都试完还不行，问题就在私钥本身
                 * （抄错 / 失效 / 账号没建主题），不再是代码能解决的。 */
                /* rc: 1=协议版本不对 2=ClientID 被拒 4=用户名密码错 5=没授权
                 *
                 * v23：不再自动轮换凭据填法了。填法现在由 config.h 的
                 * MQTT_USE_AUTH 决定，只有一种正确答案，轮换反而会把
                 * 屏幕搅乱、让人看不出到底哪种在报错。
                 * 收到非 0 就照原样记下来，屏幕第 8 页能看到具体原因。 */
                g_esp_diag.mqtt_rc = rc;
                g_esp_diag.stage   = 4;

                char msg[24];
                snprintf(msg, sizeof(msg), "CONNACK ERR %d", rc);
                DIAG_SetResp(msg);             /* 存到诊断里，OLED 能看到 */
                ESP_Fail();
            }
        } else if (f_closed || f_error || TimedOut()) {
            /* 6 秒内一个字节的 CONNACK 都没等到：多半是报文被云端当成垃圾丢了。
             * 用 0xFF 和"云端明确拒绝（1/2/4/5）"区分开，两者病因完全不同。 */
            g_esp_diag.mqtt_rc = 0xFF;
            DIAG_SetResp(f_closed ? "TCP CLOSED" : "NO CONNACK");
            g_esp_diag.stage = 4;
            ESP_Fail();
        }
        break;
    }

    /* ---- v55：等 SUBACK（订阅回执） ---- */
    case ESP_STATE_SUBACK:
        if (s_suback_rc != 0xFF) {
            if (s_suback_rc == 0x00) {
                g_esp_diag.sub_ok = 1;
            } else {
                /* 返回码非 0 = 云端拒绝了这次订阅（大多是主题名不允许订阅）。
                 * 不重试、也不失败重连：重连一遍还是同样的结果，只会
                 * 让设备在"连上→订不上→重连"里空转，连上报都做不了。 */
                g_esp_diag.sub_ok = 0;
                DIAG_SetResp("SUB REJECTED");
            }
            ESP_Goto(ESP_STATE_ONLINE, 0);
        } else if (TimedOut()) {
            /* 3 秒没等到 SUBACK：可能是平台不回、也可能那几字节丢了。
             * 照样上线 —— 上行能用比下行完整重要。 */
            g_esp_diag.sub_ok = 0;
            DIAG_SetResp("NO SUBACK");
            ESP_Goto(ESP_STATE_ONLINE, 0);
        }
        break;

    /* ---- 在线：断线检测 + 心跳 ---- */
    case ESP_STATE_ONLINE:
        if (f_closed || f_wifi_lost) {
            /* 连接被云端或网络断开：重新走一遍 */
            g_esp_diag.mqtt_ok = 0;
            g_esp_diag.sub_ok  = 0;
            g_esp_diag.stage   = 0;
            s_ipd_len = 0;
            s_ipd_remain = 0;
            g_mqtt_connected = 0;
            s_state   = ESP_STATE_BACKOFF;
            s_t_enter = HAL_GetTick();
            s_timeout = 1000;                  /* 断线后 1 秒就重连，别等太久 */
        } else if (!SendBusy() && (HAL_GetTick() - s_t_last) >= 60000UL) {
            /* 60 秒没发过东西就补一个 PINGREQ，防云端因超时踢人 */
            uint8_t ping[2] = { 0xC0, 0x00 };
            ESP_StartSend(ping, 2, ESP_STATE_ONLINE);
        }
        break;

    /* ---- 失败后歇一会儿，再从头来 ---- */
    case ESP_STATE_BACKOFF:
        if ((HAL_GetTick() - s_t_enter) >= s_timeout) {
            s_at_try = 0;
            g_esp_diag.at_ok = g_esp_diag.wifi_ok = g_esp_diag.tcp_ok = 0;
            g_esp_diag.mqtt_ok = 0;
            s_quiet_error = 0;

            /*
             * 连 WiFi 失败后安排的复扫在这里执行（上电必经那次在 CWMODE 里，不走这儿）。
             * 用 s_after_scan=1 告诉 SCAN：扫完回 BACKOFF，不要往前走到 CIPMODE。
             */
            if (s_scan_pending) {
                s_scan_pending      = 0;
                s_after_scan        = 1;
                s_scan_cnt          = 0;
                s_scan_found        = 0;
                s_scan_name[0]      = '\0';
                g_esp_diag.scanning = 1;       /* 屏幕显示 SCANNING */
                s_quiet_error       = 1;       /* 扫的时候模块忙，ERROR 不算线索 */
                ESP_Goto(ESP_STATE_SCAN, 15000);
                TX_Cmd("AT+CWLAP");
            } else {
                ESP_Goto(ESP_STATE_AT, 1000);
                TX_Cmd("AT");
            }
        }
        break;

    default:
        /*
         * 走到这里 = 状态号没有对应的 case（写代码时漏了）。
         * v14 就是栽在这：漏了 CWMODE 的 case，掉进 default 被送回起点，
         * 于是 AT→ATE0→起点 无限兜圈子，一次失败都不记，屏幕上永远
         * 是 "A1 W0 T0 M0 R0"，看起来在干活其实原地打转。
         * v15 改成直接记一次失败，RETRY 会一直涨，一眼就能看出不对。
         */
        ESP_Fail();
        break;
    }
}

/* ==================== 8. 对外：上报 ==================== */

uint8_t MQTT_Publish(const char *json)
{
    uint8_t  pkt[192];
    uint16_t len;

    if (s_state != ESP_STATE_ONLINE) {
        /* 没上线：在途的包不可能再有结果了，顺手把标记清掉，
         * 否则上层会一直以为"还有一包没发完"，队列永远推不动。 */
        if (s_pub_busy) { s_pub_busy = 0; s_pub_res = 2; }
        return 0;                                /* 直接拒收 */
    }
    if (SendBusy()) return 0;                    /* 上一条还在发，这条下次再说 */
    if (s_pub_busy) return 0;                    /* v29：上一包结果还没被上层取走 */

    len = MQTT_BuildPublish(json, pkt);
    if (!ESP_StartSend(pkt, len, ESP_STATE_ONLINE)) return 0;

    s_pub_busy = 1;      /* v29：挂上"在途"标记，等 SEND OK 回报结果 */
    s_pub_res  = 0;
    return 1;    /* 1 = 已交给状态机（不阻塞、不等发完） */
}

/* v29：上层取发布结果。0=还没有结果 1=云端确认收下 2=失败 */
uint8_t MQTT_TakePubResult(void)
{
    uint8_t r = s_pub_res;
    s_pub_res = 0;
    return r;
}

/* v55：让上层（main.c）能往诊断行里写一句话。
 * 命令执行结果（IP SET OK / IP BAD）显示在第 5 页的 RSP 行，
 * 不用额外开一页，也不用多占 RAM。 */
void ESP_Diag_SetResp(const char *txt)
{
    DIAG_SetResp(txt);
}

/* v55：上层取一条待执行的下行命令。
 *
 * 为什么不在收包现场直接执行：
 *   改 IP 要擦 W25Q64（最长 400ms），重启更是不能在半截解析里做。
 *   收包发生在 ESP_RxDrain() 里，那里正握着串口数据流，一动就会丢字节。
 *   所以只登记，由 Task_ESP 下一轮（10ms 后）取走干。
 *
 * 单槽而不是队列：RAM 只剩 3.6KB，再开一个队列不划算；而且用户
 * 手打命令连发三条时，真正想要的几乎总是最后那条。 */
uint8_t MQTT_TakeCmd(char *arg, uint8_t argsz)
{
    uint8_t k = s_cmd_kind;

    if (k == MQTT_CMD_NONE) return MQTT_CMD_NONE;

    if (arg != NULL && argsz > 0) {
        uint8_t i = 0;
        if (k == MQTT_CMD_SETIP) {
            while (s_cmd_arg[i] && i < argsz - 1) { arg[i] = s_cmd_arg[i]; i++; }
        }
        arg[i] = '\0';
    }

    s_cmd_kind = MQTT_CMD_NONE;
    return k;
}

/* =====================================================================
 * v50：给 OTA 下载用的"裸字节"接口
 * ---------------------------------------------------------------------
 * 平时这套代码是「按行解析」的：收一串字节 → 拼成一行 → 认 OK/ERROR。
 * 但固件包是**纯二进制**，里面到处都是 0x0D 0x0A，按行切会把数据切碎。
 *
 * 所以 OTA 下载时换一套走法：
 *   Task_ESP 不再调 ESP8266_MQTT_Task()（那会把字节吃掉），
 *   改调 Ota_Poll()，由它自己用下面这四个函数直接跟串口打交道。
 *
 * 这样做的好处是彻底不碰原来的状态机 —— 下载失败/取消之后，
 * 只要重新调回 ESP8266_MQTT_Task()，MQTT 链路照样从原状态继续跑。
 * ===================================================================== */

/* 还有多少字节没读 */
uint16_t ESP_RawAvailable(void)
{
    return RX_Len();
}

/* 取一个字节。返回 1=取到了，0=缓冲空的 */
uint8_t ESP_RawGet(uint8_t *ch)
{
    if (s_rd == s_wr) return 0;
    *ch = RX_Read();
    return 1;
}

/* 往 ESP 发一串字节（进发送环形缓冲，中断自己吐，不阻塞） */
void ESP_RawSend(const uint8_t *buf, uint16_t len)
{
    TX_Push(buf, len);
}

/* 发送缓冲还能塞多少字节。发 AT 指令前先问一句，
 * 塞不下就等下一轮，免得指令被截断（截断的 AT 指令会让模块回 ERROR） */
uint16_t ESP_RawTxRoom(void)
{
    return TX_Room();
}

/* 把接收缓冲整个倒空。切换工作模式（MQTT ↔ OTA）时先清一次，
 * 免得上一段没收完的 +IPD 数据混进新的解析里。 */
void ESP_RawFlush(void)
{
    s_rd = s_wr;
}

/* =====================================================================
 * v50：让 MQTT 链路"从失败重来一次"
 * ---------------------------------------------------------------------
 * OTA 下载期间 TCP 连接被我们抢过去用了，下载结束（成功或失败）时
 * 原来那条巴法云连接已经没了。但状态机自己并不知道 —— 它还停在
 * ESP_STATE_ONLINE，以为一切正常，会继续往上发数据然后一直超时。
 *
 * 这里直接借用内部的 ESP_Fail()：清连接标志、进 BACKOFF、
 * 歇几秒后从头走一遍（CIPCLOSE → CWJAP → CIPSTART → MQTT 握手）。
 * 走一遍完整流程反而最省心，不用去猜"现在到底断在哪一步"。
 * ===================================================================== */
void ESP8266_MQTT_ForceReconnect(void)
{
    ESP_Fail();
}
