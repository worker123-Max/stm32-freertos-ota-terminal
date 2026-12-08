/* =====================================================================
 * ota.c —— App 侧的 OTA 下载客户端
 * ---------------------------------------------------------------------
 * 干的事：把电脑上 HTTP 服务器里的 fw.bin，经 ESP8266 下载到 W25Q64，
 *        校验 CRC，写好控制块，然后重启让 Bootloader 去装机。
 *
 * 【整条链路长什么样】
 *
 *   电脑 (python -m http.server / ota_server.js)
 *      │  HTTP GET /fw.bin
 *      ▼
 *   ESP8266 ── 串口 ──> STM32 ── SPI ──> W25Q64
 *                                        │
 *                                   (控制块 state=READY)
 *                                        │
 *                                    重启 ▼
 *                                  Bootloader 搬进片内 Flash
 *
 * 【为什么不用 MQTT 传固件】
 *   巴法云那条通道是"文本 + 单条长度受限"，而固件是二进制、48KB。
 *   硬塞进去要分几百片，每片都要等确认，慢且极易出错。
 *   HTTP 一次拉完，简单得多。
 *
 * 【为什么先擦再下】
 *   W25Q64 擦一个扇区要 45~400ms，这期间 CPU 被卡住、串口在灌数据。
 *   如果边下边擦，缓冲区必然被灌爆。
 *   所以顺序是：**先把 12 个扇区全擦干净（约 2 秒），再开始下载**，
 *   下载过程中只做页编程（每 256 字节 0.7~3ms），稳稳跟得上。
 *   代价是每次升级都多花 2 秒，换来的是"绝对不会因为擦除丢数据"。
 * ===================================================================== */

#include "ota.h"
#include "ota_layout.h"
#include "esp8266_mqtt.h"
#include "esp8266_config.h"
#include "driver_spiflash_w25q64.h"

#include "stm32f1xx_hal.h"
#include <string.h>
#include <stdlib.h>
#include <stdio.h>      /* snprintf：拼 AT 指令和 HTTP 请求行 */

/* =====================================================================
 * 一、参数
 * ===================================================================== */

/* 攒够多少字节写一次 W25Q64。
 * 512 = 2 个页，W25Q64_Write 内部会自己按页拆，
 * 所以这里不用操心页边界。 */
#define OTA_CHUNK        512

/* HTTP 响应头最多收这么多。正常就 150 字节左右，512 很富余。 */
#define OTA_HDR_MAX      512

/* 一行 AT 应答最多存这么多 */
#define OTA_LINE_MAX     96

/* 要擦几个扇区（48KB / 4KB） */
#define OTA_ERASE_SECT   ((uint32_t)(OTA_IMG_MAX / 4096UL))

/* 固件镜像起始扇区号（给 W25Q64_SectorErase 用） */
#define OTA_IMG_SECT     ((uint32_t)(OTA_IMG_OFF / 4096UL))

/* 内部子状态 */
#define ST_OFF      0    /* 没在跑 */
#define ST_CLOSE    1    /* 先关掉可能存在的旧连接 */
#define ST_MODE     2    /* 关透传模式 */
#define ST_ERASE    3    /* 擦 W25Q64 镜像区（一次一个扇区） */
#define ST_CONNECT  4    /* 连服务器 */
#define ST_PROMPT   5    /* 发 CIPSEND，等 '>' */
#define ST_SEND     6    /* 灌 GET 请求，等 SEND OK */
#define ST_HEAD     7    /* 收 HTTP 响应头 */
#define ST_BODY     8    /* 收固件本体 */
#define ST_CLOSE2   9    /* 收完关连接 */
#define ST_FINISH   10   /* 校验 + 写控制块 */
#define ST_HOLD     11   /* 显示结果，等重启 */

/* =====================================================================
 * 二、状态
 * ===================================================================== */

static volatile uint8_t  s_state = OTA_S_IDLE;   /* 对外状态 */
static volatile uint8_t  s_err   = OTA_E_NONE;
static volatile uint32_t s_recv  = 0;            /* 已收字节 */
static volatile uint32_t s_total = 0;            /* 总字节 */
static uint32_t s_ver_last = 0;                  /* 控制块里记的版本 */

static uint8_t  s_st;            /* 内部子状态 */
static uint32_t s_t0;            /* 进入当前子状态的时间 */
static uint32_t s_erase_idx;     /* 擦到第几个扇区 */

static uint32_t s_expect_crc;    /* 服务器声明的 CRC */
static uint32_t s_fw_ver;        /* 服务器声明的版本号 */

/* --- 行缓冲（用来认 OK / ERROR / CONNECT 这类文本应答） --- */
static char    s_line[OTA_LINE_MAX];
static uint8_t s_ln;

/* --- 应答标志位：一行里认出什么就置什么 --- */
static uint8_t s_f_ok, s_f_err, s_f_conn, s_f_sendok, s_f_sendfail, s_f_closed;
static uint8_t s_got_prompt;

/* --- HTTP 头缓冲 --- */
static uint8_t  s_hdr[OTA_HDR_MAX];
static uint16_t s_hdr_len;
static uint8_t  s_hdr_done;

/* --- v50.1：失败时把"服务器到底回了什么"留在屏幕上 ---
 * HTTP ERR 有两种完全不同的原因：
 *   a) 服务器回了 404 / 502 / HTML 页面 → 头里有状态行，能一眼看出
 *   b) 压根没收到完整的头（收到一堆非 HTTP 的字节）→ 头是乱的
 * 光看 "HTTP ERR" 分不清是哪种，所以把头开头 16 个字符存下来显示。
 * 例：屏幕显示 "HTTP/1.1 404 Not" 就是路径不对；
 *     显示 "HTTP/1.1 200 OK" 但还是失败，就是缺 Content-Length / X-CRC32。 */
static char     s_hdr_echo[17];

/* --- 固件数据攒批缓冲 --- */
static uint8_t  s_buf[OTA_CHUNK];
static uint16_t s_buf_len;

/* --- "+IPD,<n>:" 解析器 --- */
static uint8_t  s_ipd_m;         /* 匹配到 "+IPD," 的第几个字符 */
static uint32_t s_ipd_left;      /* 这个包里还剩多少数据字节 */
static uint8_t  s_ipd_len[8];    /* 长度数字的临时存放 */
static uint8_t  s_ipd_lenlen;
static uint8_t  s_ipd_inlen;     /* 1 = 正在读长度数字 */

/* --- 增量 CRC32 --- */
static uint32_t s_crc;

/* --- HTTP 请求报文（连上服务器时拼好，等 '>' 到了直接灌） --- */
static char     s_req[160];
static uint16_t s_req_len;

/* 提前声明 */
static void ota_fail(uint8_t e);
static void st_enter(uint8_t st);
static void send_str(const char *s);

/* =====================================================================
 * 三、CRC32（和 Bootloader 里那份必须一模一样）
 * ---------------------------------------------------------------------
 * 多项式 0xEDB88320（就是大家常说的 CRC-32/ISO-HDLC，和 zlib 的 crc32 一致）。
 * 不用查表：48KB 算下来约 27ms，只在收完之后算一次，不值得为它占 1KB Flash。
 * ===================================================================== */
static uint32_t crc_begin(void)
{
    return 0xFFFFFFFFUL;
}

static uint32_t crc_feed(uint32_t c, const uint8_t *p, uint32_t n)
{
    uint8_t i;
    while (n--) {
        c ^= *p++;
        for (i = 0; i < 8; i++) {
            if (c & 1U) c = (c >> 1) ^ 0xEDB88320UL;
            else        c = (c >> 1);
        }
    }
    return c;
}

static uint32_t crc_end(uint32_t c)
{
    return c ^ 0xFFFFFFFFUL;
}

/* =====================================================================
 * 四、小工具
 * ===================================================================== */

static void send_str(const char *s)
{
    ESP_RawSend((const uint8_t *)s, (uint16_t)strlen(s));
}

/* 把一个字节塞进"行缓冲"。收满一行（遇到 \n）返回 1，s_line 里就是整行。 */
static uint8_t ln_push(uint8_t ch)
{
    if (ch == '\r') return 0;
    if (ch == '\n') {
        s_line[s_ln] = 0;
        s_ln = 0;
        return 1;
    }
    if (s_ln < OTA_LINE_MAX - 1) s_line[s_ln++] = (char)ch;
    /* 超长就丢弃后面的字符。AT 应答没有这么长的，真超了说明收到了脏数据，
     * 丢掉反而比截断安全。 */
    return 0;
}

/* 认一行里有什么关键字 */
static void on_line(void)
{
    if (strstr(s_line, "SEND OK"))   s_f_sendok   = 1;
    if (strstr(s_line, "SEND FAIL")) s_f_sendfail = 1;

    /* ---- CONNECT 这一条必须小心处理 ----
     * 以前写的是 if (strstr(s_line, "CONNECT")) s_f_conn = 1;
     * 问题在于下面这几种行**都含 CONNECT**，会被误判成"连上了"：
     *     CONNECT FAIL      ← 连接失败
     *     WIFI DISCONNECT   ← WiFi 断了
     *     WIFI CONNECTED    ← 连上的是 WiFi，不是服务器
     * 一旦误判，代码会继续往下发 CIPSEND，最后报一个跟真实原因
     * 毫无关系的错误（HTTP ERR / SEND ERR），排查时完全被带偏。
     *
     * 所以：先排除失败，再认行首的 CONNECT（ESP 连上服务器的标准回复）。 */
    if (strstr(s_line, "CONNECT FAIL") || strstr(s_line, "CONNECT ERROR")) {
        s_f_err = 1;
    } else if (strncmp(s_line, "CONNECT", 7) == 0 ||
               strstr(s_line, "ALREADY CONNECT")) {
        s_f_conn = 1;
    }

    if (strstr(s_line, "CLOSED"))    s_f_closed   = 1;
    if (strstr(s_line, "ERROR"))     s_f_err      = 1;
    if (strstr(s_line, "OK"))        s_f_ok       = 1;
    /* 注意顺序：先认 "SEND OK" 再认 "OK"。
     * "SEND OK" 里也含 "OK"，所以两个标志都会置 1 —— 这没关系，
     * 各状态只看自己关心的那个。 */
}

static void st_enter(uint8_t st)
{
    s_st = st;
    s_t0 = HAL_GetTick();
    s_f_ok = s_f_err = s_f_conn = s_f_sendok = s_f_sendfail = s_f_closed = 0;
    s_got_prompt = 0;
    s_ln = 0;
}

/* 失败：记下原因、状态打回 FAIL、把 ESP 交给 MQTT 状态机去重连。
 * 不重启 —— 让人能在屏幕上看到错误码，按 K2 还能重试。 */
static void ota_fail(uint8_t e)
{
    s_err   = e;
    s_state = OTA_S_FAIL;
    s_st    = ST_OFF;
    s_buf_len = 0;
    /* 下载期间 ESP 的 TCP 连接可能还开着，让状态机从"失败"重来一次，
     * 它会自己先 CIPCLOSE 再重连巴法云。 */
    ESP8266_MQTT_ForceReconnect();
}

/* =====================================================================
 * 五、HTTP 头解析
 * ===================================================================== */

/* 把头开头 16 个字符抄到 s_hdr_echo，不可打印字符换成 '.'。
 * 只在失败路径调用 —— 正常下载时一个字都不多花。 */
static void hdr_echo_save(void)
{
    uint8_t i;

    for (i = 0; i < 16 && s_hdr[i]; i++) {
        uint8_t c = s_hdr[i];
        s_hdr_echo[i] = (c >= 0x20 && c < 0x7F) ? (char)c : '.';
    }
    s_hdr_echo[i] = 0;
}

/* 在 s_hdr 里找 "Name:" 后面的数字。
 * 返回 1=找到了，0=没有。 */
static uint8_t hdr_find(const char *name, char **out)
{
    char *p = strstr((char *)s_hdr, name);
    if (!p) return 0;
    *out = p + strlen(name);
    return 1;
}

static uint8_t parse_header(void)
{
    char *p;
    long n;

    s_hdr[s_hdr_len] = 0;      /* 保证字符串有结尾 */

    /* ① 状态行必须是 200 */
    if (!strstr((char *)s_hdr, " 200 ")) return 0;

    /* ② 长度：必须有，而且要落在 1 ~ 48KB 之间 */
    if (!hdr_find("Content-Length:", &p)) return 0;
    n = atol(p);
    if (n <= 0 || n > (long)OTA_IMG_MAX) return 0;
    s_total = (uint32_t)n;

    /* ③ 服务器声明的 CRC32（十六进制） */
    if (!hdr_find("X-CRC32:", &p)) return 0;
    s_expect_crc = (uint32_t)strtoul(p, NULL, 16);

    /* ④ 版本号（可选，没有就记 0） */
    s_fw_ver = hdr_find("X-FW-VER:", &p) ? (uint32_t)atol(p) : 0;

    return 1;
}

/* =====================================================================
 * 六、数据落盘
 * ===================================================================== */

static void flush_buf(void)
{
    uint32_t off;

    if (!s_buf_len) return;

    /* 这一批的起始地址 = 已收总字节 - 本批还没算进去的字节 */
    off = OTA_IMG_OFF + (s_recv - s_buf_len);

    if (W25Q64_Write(off, s_buf, s_buf_len) != (int)s_buf_len) {
        ota_fail(OTA_E_FLASH);
        return;
    }

    s_crc = crc_feed(s_crc, s_buf, s_buf_len);
    s_buf_len = 0;
}

/* 收到一个"数据字节"（已经从 +IPD 外壳里剥出来了） */
static void payload_byte(uint8_t b)
{
    if (!s_hdr_done) {
        /* ---- 还在收 HTTP 头 ---- */
        if (s_hdr_len < OTA_HDR_MAX - 1) {
            s_hdr[s_hdr_len++] = b;
        } else {
            hdr_echo_save();           /* 收 512 字节还没见到 \r\n\r\n，不是 HTTP */
            ota_fail(OTA_E_HTTP);      /* 头太长，不正常 */
            return;
        }
        /* 连续四个字节是 \r\n\r\n 就说明头收完了 */
        if (s_hdr_len >= 4 &&
            s_hdr[s_hdr_len - 4] == '\r' && s_hdr[s_hdr_len - 3] == '\n' &&
            s_hdr[s_hdr_len - 2] == '\r' && s_hdr[s_hdr_len - 1] == '\n') {

            if (!parse_header()) { hdr_echo_save(); ota_fail(OTA_E_HTTP); return; }

            s_hdr_done = 1;
            s_crc = crc_begin();
            /* 注意：\r\n\r\n 这四个字节不算 body，已经在上面的缓冲里了，
             * 它们不是固件内容，直接丢掉即可。 */
        }
        return;
    }

    /* ---- 收固件本体 ---- */
    if (s_recv >= s_total) return;     /* 多出来的不理（正常不会发生） */

    s_buf[s_buf_len++] = b;
    s_recv++;

    if (s_buf_len >= OTA_CHUNK) {
        flush_buf();
        if (s_st == ST_OFF) return;    /* flush 里已经判失败了 */
    }

    if (s_recv >= s_total) {
        flush_buf();
        if (s_st == ST_OFF) return;
        st_enter(ST_CLOSE2);
        send_str("AT+CIPCLOSE\r\n");
    }
}

/* =====================================================================
 * 七、"+IPD,<n>:<data>" 解析
 * ---------------------------------------------------------------------
 * ESP8266 在普通模式（非透传）下，收到的 TCP 数据是这样吐出来的：
 *
 *     +IPD,1460:xxxxxxxx....（1460 个字节，里面可能是任意二进制）
 *     +IPD,512:yyyy...
 *
 * 所以我们得先把 "+IPD," 和后面的长度认出来，再"按数取字节"。
 * 状态机三段：
 *   ① 逐字符匹配 "+IPD,"
 *   ② 读长度数字，直到 ':'
 *   ③ 老老实实数 n 个字节，这期间不管内容是什么
 * ===================================================================== */
static void ipd_feed(uint8_t b)
{
    if (s_ipd_left) {
        s_ipd_left--;
        payload_byte(b);
        return;
    }

    if (s_ipd_inlen) {
        if (b >= '0' && b <= '9') {
            if (s_ipd_lenlen < 7) s_ipd_len[s_ipd_lenlen++] = b;
        } else if (b == ':') {
            s_ipd_len[s_ipd_lenlen] = 0;
            s_ipd_left  = (uint32_t)atoi((char *)s_ipd_len);
            s_ipd_inlen = 0;
            s_ipd_lenlen = 0;
        } else {
            /* 长度里出现非数字，说明这行不是 +IPD，整段作废 */
            s_ipd_inlen = 0;
            s_ipd_lenlen = 0;
            s_ipd_m = 0;
        }
        return;
    }

    /* 匹配 "+IPD," —— 五个字符 */
    if (b == (uint8_t)("+IPD,"[s_ipd_m])) {
        s_ipd_m++;
        if (s_ipd_m == 5) {
            s_ipd_m = 0;
            s_ipd_inlen = 1;
            s_ipd_lenlen = 0;
        }
    } else {
        s_ipd_m = (b == '+') ? 1 : 0;
    }
}

/* 收一个字节，按当前子状态分派 */
static void handle_byte(uint8_t ch)
{
    switch (s_st) {
    case ST_CLOSE:
    case ST_MODE:
    case ST_CONNECT:
    case ST_CLOSE2:
        if (ln_push(ch)) on_line();
        break;

    case ST_SEND:
        /* ---- 这里必须"一收到 SEND OK 就立刻切状态" ----
         *
         * 以前是行收完只调 on_line()，状态切换留到 Ota_Poll 的第二步。
         * 但 Ota_Poll 第一步是"把串口里的字节全部消化完"，于是：
         *   同一批数据 = "Recv 90 bytes\r\nSEND OK\r\n+IPD,1460:HTTP/1.1 200 OK..."
         *   处理完 SEND OK 后，s_st 还是 ST_SEND，
         *   后面的 +IPD 整行被 ln_push 当成文本行吃掉 → HTTP 头永久丢失。
         * 等第二步切到 ST_HEAD 时，串口里只剩固件二进制，
         * 里面没有 \r\n\r\n，一路攒到 512 字节 → 报 HTTP ERR，
         * 屏幕上第 4 行回显的是一堆乱码。
         *
         * 服务器日志证明请求和 200 响应都正常，所以问题一定在这里。
         * 修法：这一行只要认出 SEND OK，当场切到 ST_HEAD，
         * 并把 +IPD 解析器的中间状态清零（上一阶段可能残留）。 */
        if (ln_push(ch)) {
            on_line();
            if (s_f_sendok) {
                s_ipd_m = 0;
                s_ipd_left = 0;
                s_ipd_inlen = 0;
                s_ipd_lenlen = 0;
                st_enter(ST_HEAD);
            }
        }
        break;

    case ST_PROMPT:
        /* '>' 是 CIPSEND 的提示符，不带换行，得单独认 */
        if (ch == '>') { s_got_prompt = 1; s_ln = 0; }
        else if (ln_push(ch)) on_line();
        break;

    case ST_HEAD:
    case ST_BODY:
        ipd_feed(ch);
        break;

    default:
        break;
    }
}

/* =====================================================================
 * 八、对外接口
 * ===================================================================== */

/* =====================================================================
 * 五、OTA 服务器地址：编译期默认值 + W25Q64 可覆盖（v55）
 * ---------------------------------------------------------------------
 * 编译期默认值来自 esp8266_config.h；开机时如果配置扇区里存过一份，
 * 就用存的那份盖掉它。
 *
 * 为什么值得专门做这件事
 * ----------------------
 * 地址写死在头文件里，意味着电脑 IP 一变就得：改头文件 → 重编译 →
 * 插 ST-Link 烧一遍。"远程升级"因此只在"IP 恰好没变"时成立，
 * 一换热点就退回插线时代 —— 这是整套 OTA 里最后一个硬依赖。
 * 现在改成：云端发一句 ip=192.168.1.100，设备写进 Flash 立刻生效。
 * ===================================================================== */

static char     s_srv_ip[16] = OTA_SERVER_IP;
static uint16_t s_srv_port   = OTA_SERVER_PORT;
static uint8_t  s_srv_b[4];              /* 当前地址的 4 个字节，落盘时用 */
/* 1 = RAM 里已经是新地址、但还没写进 Flash。
 * 为什么要有这个中间状态，见 Ota_SaveCfg() 的注释。 */
static volatile uint8_t s_cfg_dirty;

/* ==== v56：配置自检用的快照（只读，给屏幕看）====
 *
 * 屏幕每 250ms 刷一次。如果每次刷屏都去 W25Q64 读一遍配置区，
 * 就会和 Task_Hist 写历史页在 SPI 总线上抢 —— 那正是"悄悄写坏一页"的成因。
 * 所以这里只在"真的读/写过 Flash 的那一刻"顺手记下结果，
 * 刷屏任务只读下面这几个变量，永远不碰总线。 */
static uint8_t s_cfg_chk = OTA_CFG_EMPTY;    /* 配置区状态（OTA_CFG_xxx） */
static char    s_cfg_ip[16] = "--none--";    /* Flash 里存的那份地址 */
static volatile uint8_t s_cfg_erase;         /* 1 = 待擦除配置区（恢复默认） */

/* 前 n 字节累加，用来发现"擦到一半断电"留下的半截数据。
 * 不用 CRC32：这里只有 10 个字节，累加已经够，还省一段代码。 */
static uint16_t Cfg_Sum(const uint8_t *p, uint16_t n)
{
    uint16_t s = 0x5A5A;
    for (uint16_t i = 0; i < n; i++) s = (uint16_t)(s + p[i]);
    return s;
}

/* "192.168.1.100" → {192,168,1,100}。返回 1=合法。
 * 逐字符判，不用 strtok：库函数在 Flash 上会多占几百字节，
 * 而且这里还要挡住 "1.2.3.4.5"、"1..2.3"、"256.1.1.1" 这些脏输入。 */
static uint8_t Ip_Parse(const char *s, uint8_t out[4])
{
    uint16_t v = 0;
    uint8_t  seg = 0, digits = 0, i;

    for (i = 0; s[i]; i++) {
        char c = s[i];
        if (c >= '0' && c <= '9') {
            v = (uint16_t)(v * 10 + (uint16_t)(c - '0'));
            if (++digits > 3 || v > 255) return 0;
        } else if (c == '.' && digits > 0 && seg < 3) {
            out[seg++] = (uint8_t)v;
            v = 0; digits = 0;
        } else {
            return 0;                     /* 出现别的字符一律不收 */
        }
    }
    if (digits == 0 || seg != 3) return 0;
    out[3] = (uint8_t)v;
    return 1;
}

/* 判一块配置数据是不是好的。纯检查，不改任何状态 ——
 * 这样"开机要不要用它"和"屏幕上该显示什么"用的是同一套判据，
 * 不会出现"屏幕说 OK、实际却没用上"这种自相矛盾。 */
static uint8_t Cfg_Check(const SysCfg *c)
{
    if (c->magic != CFG_MAGIC) {
        /* 刚擦干净的扇区读出来是 16 个 0xFF */
        return (c->magic == 0xFFFFFFFFUL) ? OTA_CFG_EMPTY : OTA_CFG_MAGIC;
    }
    if (c->sum != Cfg_Sum((const uint8_t *)c, 10)) return OTA_CFG_SUM;
    if ((c->ip[0] | c->ip[1] | c->ip[2] | c->ip[3]) == 0) return OTA_CFG_EMPTY;
    return OTA_CFG_OK;
}

/* 把一次读到的结果记进快照（只让刷屏任务看，不碰总线） */
static void Cfg_Snap(const SysCfg *c, uint8_t st)
{
    s_cfg_chk = st;

    if (st == OTA_CFG_OK) {
        snprintf(s_cfg_ip, sizeof s_cfg_ip, "%u.%u.%u.%u",
                 (unsigned)c->ip[0], (unsigned)c->ip[1],
                 (unsigned)c->ip[2], (unsigned)c->ip[3]);
    } else {
        snprintf(s_cfg_ip, sizeof s_cfg_ip, "--none--");
    }
}

/* 开机读一次：Flash 里存过就覆盖默认值。返回 1=用了存过的配置 */
uint8_t Ota_LoadCfg(void)
{
    SysCfg  c;
    uint8_t st;

    if (W25Q64_Read(CFG_OFF, (uint8_t *)&c, sizeof c) != (int)sizeof c) return 0;

    st = Cfg_Check(&c);
    Cfg_Snap(&c, st);          /* 不管用不用，先把"Flash 里是什么"记下来 */
    if (st != OTA_CFG_OK) return 0;

    snprintf(s_srv_ip, sizeof s_srv_ip, "%u.%u.%u.%u",
             (unsigned)c.ip[0], (unsigned)c.ip[1],
             (unsigned)c.ip[2], (unsigned)c.ip[3]);
    s_srv_b[0] = c.ip[0]; s_srv_b[1] = c.ip[1];
    s_srv_b[2] = c.ip[2]; s_srv_b[3] = c.ip[3];
    if (c.port) s_srv_port = c.port;
    return 1;
}

const char *Ota_ServerIp(void)   { return s_srv_ip;  }
uint16_t    Ota_ServerPort(void) { return s_srv_port; }

/* 改地址：只校验并改 RAM 里的值，**不碰 Flash**。
 * 返回 1=已生效，0=IP 格式不对（此时保持原地址不动）。
 *
 * 为什么不在这一步直接写 Flash
 * ------------------------------
 * W25Q64 的 SPI 总线是"一次只能一个人说话"的。这个系统里有两个任务会
 * 碰它：Task_Hist（每 5/10 秒存一条历史）和 OTA 下载（Task_ESP 里跑）。
 * 两者已经靠"下载期间历史任务不写"天然错开。
 *
 * 如果这里（跑在 Task_ESP，优先级 4）直接擦扇区，就可能正好插在
 * Task_Hist 写页的中途：页编程指令已经发出、还在等芯片忙完，这时另一条
 * 指令进总线 —— 那一页数据全废，而且不像"写失败"那样有返回值，
 * 是**悄悄坏掉**。
 *
 * 所以擦写这一步交给 Task_Hist 调用 Ota_SaveCfg()，让"写 Flash 的人"
 * 始终只有一个。代价是新地址最多晚一个采集周期（5~10 秒）才落盘，
 * 但这段时间里它已经在 RAM 里生效了，升级照用不误。 */
uint8_t Ota_SetServerIp(const char *ip)
{
    uint8_t q[4];

    if (!Ip_Parse(ip, q)) return 0;

    snprintf(s_srv_ip, sizeof s_srv_ip, "%u.%u.%u.%u",
             (unsigned)q[0], (unsigned)q[1], (unsigned)q[2], (unsigned)q[3]);
    s_srv_b[0] = q[0]; s_srv_b[1] = q[1];
    s_srv_b[2] = q[2]; s_srv_b[3] = q[3];
    s_cfg_erase = 0;        /* 刚改了地址，就别再擦配置区了（后发的一条说了算） */
    s_cfg_dirty = 1;
    return 1;
}

/* 把 RAM 里的地址落盘。由 Task_Hist 每轮调一次，没有要存的就立刻返回。
 *
 * 返回 1=写成功  0=写失败（下次还会重试）  2=没有要写的 */
uint8_t Ota_SaveCfg(void)
{
    SysCfg c;

    /* v56：恢复默认 —— 只擦不写。
     * Ota_LoadCfg() 读到全 0xFF 会判成 EMPTY，自然回落到编译期默认地址，
     * 所以"擦掉"本身就是"恢复出厂"，不需要再写一份默认值进去。
     * 这样还多一个好处：擦完立刻断电也是对的。 */
    if (s_cfg_erase) {
        if (W25Q64_SectorErase(CFG_OFF / 4096UL) != 4096) return 0;
        s_cfg_erase = 0;
        s_cfg_chk   = OTA_CFG_EMPTY;
        snprintf(s_cfg_ip, sizeof s_cfg_ip, "--none--");
        return 1;
    }

    if (!s_cfg_dirty) return 2;

    memset(&c, 0, sizeof c);
    c.magic = CFG_MAGIC;
    c.ip[0] = s_srv_b[0]; c.ip[1] = s_srv_b[1];
    c.ip[2] = s_srv_b[2]; c.ip[3] = s_srv_b[3];
    c.port  = s_srv_port;
    c.sum   = Cfg_Sum((const uint8_t *)&c, 10);

    if (W25Q64_SectorErase(CFG_OFF / 4096UL) != 4096) return 0;
    if (W25Q64_Write(CFG_OFF, (uint8_t *)&c, sizeof c) != (int)sizeof c) return 0;

    s_cfg_dirty = 0;        /* 只有真的写成功才清标记，否则下轮重试 */
    Cfg_Snap(&c, OTA_CFG_OK);   /* 写进去了，屏幕上的 F 行同步变成新地址 */
    return 1;
}

/* ==== v56：配置自检（全部只读 RAM 快照，不碰 SPI）==== */

uint8_t Ota_CfgStatus(void)  { return s_cfg_chk; }
const char *Ota_CfgIp(void)  { return s_cfg_ip; }
/* 注意这里把"待擦除"也算成"有未落盘的事"。
 * 否则 ip=default 之后 dirty 立刻变 0、屏幕上马上显示 S，
 * 而实际上那个扇区还没擦 —— 屏幕说"存好了"，真相是"还没动"，
 * 这种自相矛盾正是这版测试固件最该避免的东西。 */
uint8_t Ota_CfgDirty(void)   { return (uint8_t)(s_cfg_dirty || s_cfg_erase); }
const char *Ota_ServerIpDef(void) { return OTA_SERVER_IP; }

/* 恢复编译期默认：立刻改 RAM，擦除交给 Task_Hist。
 *
 * 为什么值得留一条后路：改 IP 靠的是 MQTT 下行，而 MQTT 走公网服务器、
 * 和局域网地址无关 —— 所以就算把地址改成了一个根本不存在的地方，
 * 照样能再发一条命令改回来。这条命令只是"不想再记默认值是多少"时的省事选项，
 * 也是配置区真被写坏时的兜底。 */
void Ota_CfgReset(void)
{
    snprintf(s_srv_ip, sizeof s_srv_ip, "%s", OTA_SERVER_IP);
    s_srv_port  = OTA_SERVER_PORT;
    s_srv_b[0] = s_srv_b[1] = s_srv_b[2] = s_srv_b[3] = 0;
    s_cfg_dirty = 0;        /* 待写的新地址作废：现在要的是"擦掉" */
    s_cfg_erase = 1;
}

void Ota_Init(void)
{
    OtaCtrl c;

    /* v55：先读可配置项，再干别的 —— 后面 ST_CONNECT 直接用 s_srv_ip */
    (void)Ota_LoadCfg();

    if (W25Q64_Read(OTA_CTRL_OFF, (uint8_t *)&c, sizeof c) == (int)sizeof c
        && c.magic == OTA_MAGIC) {
        s_ver_last = c.ver;
    } else {
        s_ver_last = 0;
    }
    s_state = OTA_S_IDLE;
}

uint8_t Ota_Active(void)
{
    /* 注意：OTA_S_OK 也必须算"占用中"！
     *
     * 成功之后状态是 OTA_S_OK，但内部还停在 ST_HOLD 里等 1.5 秒再重启。
     * 如果这里只认 BUSY / VERIFY，Task_ESP 就会在成功那一刻把串口
     * 还给 MQTT 状态机、不再调 Ota_Poll() —— 于是 ST_HOLD 分支
     * 永远跑不到，**板子会一直停在 "OTA OK 100%" 不重启**，
     * Bootloader 也就永远等不到那次重启，新固件装不进去。
     *
     * 这个坑特别阴：进度显示 100%、屏幕写着 OK，看着完全成功，
     * 实际什么都没装。所以宁可多重启那 1.5 秒，也要把 OK 算进来。 */
    return (s_state == OTA_S_BUSY || s_state == OTA_S_VERIFY
            || s_state == OTA_S_OK) ? 1 : 0;
}

uint8_t Ota_Start(void)
{
    if (s_state == OTA_S_BUSY) return 0;

    /* v50.1：先看 ESP 到底有没有连上 WiFi，没连上就别开始了。
     *
     * 以前不管三七二十一直接 CIPSTART，然后干等 8 秒才报 TCP FAIL。
     * 而 "TCP FAIL" 看着像"IP 填错了"，其实十有八九是板子根本没上网：
     *   ① 手机热点是 5GHz（ESP8266 只认 2.4GHz）
     *   ② 热点开了"AP 隔离"，板子和电脑互相看不见
     *   ③ SSID / 密码填错了
     * 这三种情况下改 IP 改到天亮也没用。所以这里提前拦一道，
     * 屏幕上直接写 "NO WIFI"，指向真正的原因。
     *
     * 判据：状态机连 CWJAP（连热点）都还没成功过（<= CWJAP），
     * 或者正卡在扫描阶段。注意 BACKOFF 不拦 —— 那可能是
     * "WiFi 通了但服务器连不上"，值得真去试一次。 */
    {
        uint8_t esp = ESP8266_MQTT_State();
        if (esp <= ESP_STATE_CWJAP || esp == ESP_STATE_SCAN) {
            s_err   = OTA_E_NOWIFI;
            s_state = OTA_S_FAIL;
            return 1;          /* 屏幕会显示 OTA FAIL / NO WIFI */
        }
    }

    s_err      = OTA_E_NONE;
    s_recv     = 0;
    s_total    = 0;
    s_hdr_len  = 0;
    s_hdr_done = 0;
    s_hdr_echo[0] = 0;      /* v50.1：上一次失败留下的回显不能带到这一次 */
    s_buf_len  = 0;
    s_erase_idx = 0;
    s_expect_crc = 0;
    s_fw_ver   = 0;

    s_ipd_m = 0; s_ipd_left = 0; s_ipd_inlen = 0; s_ipd_lenlen = 0;

    s_state = OTA_S_BUSY;

    /* 下载期间把串口从 MQTT 状态机手里接管过来 */
    g_mqtt_connected = 0;
    ESP_RawFlush();

    st_enter(ST_CLOSE);
    send_str("AT+CIPCLOSE\r\n");
    return 1;
}

void Ota_Abort(void)
{
    if (s_state != OTA_S_BUSY) return;
    s_state = OTA_S_FAIL;
    s_err   = OTA_E_NONE;         /* 用户主动取消，不算错误 */
    s_st    = ST_OFF;
    send_str("AT+CIPCLOSE\r\n");
    ESP8266_MQTT_ForceReconnect();
}

uint8_t  Ota_State(void)      { return s_state; }
uint8_t  Ota_Error(void)      { return s_err; }
uint32_t Ota_RecvBytes(void)  { return s_recv; }
uint32_t Ota_TotalBytes(void) { return s_total; }
uint32_t Ota_PendingVersion(void) { return s_ver_last; }

uint8_t Ota_Progress(void)
{
    if (!s_total) return 0;
    if (s_recv >= s_total) return 100;
    return (uint8_t)((s_recv * 100UL) / s_total);
}

const char *Ota_ErrText(uint8_t e)
{
    switch (e) {
    case OTA_E_NONE:    return "OK";
    case OTA_E_TCP:     return "TCP FAIL";
    case OTA_E_HTTP:    return "HTTP ERR";
    case OTA_E_SIZE:    return "SIZE ERR";
    case OTA_E_TIMEOUT: return "TIMEOUT";
    case OTA_E_CRC:     return "CRC ERR";
    case OTA_E_FLASH:   return "FLASH ERR";
    case OTA_E_SEND:    return "SEND ERR";
    case OTA_E_NOWIFI:  return "NO WIFI";
    default:            return "UNKNOWN";
    }
}

/* v50.1：把失败时收到的头开头交给屏幕显示。
 * 空字符串表示"根本没收到像样的 HTTP 头"（超时或乱码）。 */
const char *Ota_HdrEcho(void)
{
    return s_hdr_echo;
}

/* 当前处在哪一步（屏幕第一行显示）。
 * 为什么要把内部子状态翻译出来：进度条在"擦除"和"连接"阶段一直是 0%，
 * 看起来像卡死了。显示 ERASE / CONNECT 就知道它其实在动。 */
const char *Ota_Phase(void)
{
    switch (s_st) {
    case ST_CLOSE:
    case ST_MODE:    return "INIT";
    case ST_ERASE:   return "ERASE";
    case ST_CONNECT: return "CONNECT";
    case ST_PROMPT:
    case ST_SEND:    return "SEND";
    case ST_HEAD:
    case ST_BODY:    return "DOWN";
    case ST_CLOSE2:
    case ST_FINISH:  return "VERIFY";
    case ST_HOLD:    return "DONE";
    default:         return "--";
    }
}

/* =====================================================================
 * 九、主状态机
 * ---------------------------------------------------------------------
 * 每 10ms 被 Task_ESP 调一次。每次最多干"一件小事"：
 * 发一条指令、擦一个扇区、或者看一眼应答。
 * 绝不在这里死等 —— 死等会把整个系统（包括看门狗）拖住。
 * ===================================================================== */
void Ota_Poll(void)
{
    uint32_t now = HAL_GetTick();
    uint32_t el  = now - s_t0;
    uint8_t  ch;

    /* ① 先把串口里的字节全部消化掉 */
    while (ESP_RawGet(&ch)) {
        handle_byte(ch);
        if (s_st == ST_OFF) return;      /* 中途判失败了，别再往下走 */
    }

    /* ② 再推进状态机 */
    switch (s_st) {

    case ST_CLOSE:
        /* 旧连接可能压根不存在，ESP 会回 ERROR 或 "link is not valid"，
         * 两种都算正常，照常往下走。 */
        if (s_f_ok || s_f_err || s_f_closed || el > 1500) {
            st_enter(ST_MODE);
            send_str("AT+CIPMODE=0\r\n");
            /* 顺手把 +IPD 的格式定死成"只有长度"，别带远端 IP 和端口。
             * 默认就是 0，但有的模块被改过 —— 万一它是 1，
             * 吐出来的是 "+IPD,512,192.168.1.5,8080:"，
             * 我们的解析器会把 "192.168.1.5" 当成数据，整个包就废了。
             * 老固件可能不认这条指令、回 ERROR，忽略即可。 */
            send_str("AT+CIPDINFO=0\r\n");
        }
        break;

    case ST_MODE:
        /* 上面一口气发了两条指令，收到第一个 OK 就走；
         * 第二条的应答会在擦除阶段到达，那时候正好被丢掉，不影响。
         * 超时给 1.2 秒，比单条指令宽一点。 */
        if (s_f_ok || s_f_err || el > 1200) {
            st_enter(ST_ERASE);
        }
        break;

    case ST_ERASE:
        /* 一次只擦一个扇区，擦完立刻返回，让别的任务喘口气。
         * 12 个扇区 × 约 150ms ≈ 2 秒，屏幕上会显示 "ERASE n/12"。 */
        if (s_erase_idx < OTA_ERASE_SECT) {
            if (W25Q64_SectorErase(OTA_IMG_SECT + s_erase_idx) != 4096) {
                ota_fail(OTA_E_FLASH);
                break;
            }
            s_erase_idx++;
        } else {
            st_enter(ST_CONNECT);
            {
                char cmd[64];
                snprintf(cmd, sizeof cmd,
                         "AT+CIPSTART=\"TCP\",\"%s\",%u\r\n",
                         s_srv_ip, (unsigned)s_srv_port);
                send_str(cmd);
            }
        }
        break;

    case ST_CONNECT:
        /* 判定顺序很重要：先看失败，再看成功。
         * 反过来写的话，ESP 回的 "CONNECT FAIL" 里含 "CONNECT"，
         * 会被当成"连上了"，然后一路错到 HTTP ERR 上去。 */
        if (s_f_err || s_f_closed) {
            ota_fail(OTA_E_TCP);
        } else if (s_f_conn || s_f_ok) {
            char cmd[32];

            /* 先把 GET 报文拼好存起来 —— 等 '>' 来了要立刻灌，
             * 那时候再拼容易拖时间（模块等太久会超时）。
             * 长度也必须和 CIPSEND 声明的数字一模一样，
             * 少一个字节模块会一直等，多一个字节会把下一个 AT 指令吃掉。 */
            s_req_len = (uint16_t)snprintf(s_req, sizeof s_req,
                         "GET %s HTTP/1.0\r\n"
                         "Host: %s\r\n"
                         "User-Agent: stm32-ota\r\n"
                         "\r\n",
                         OTA_HTTP_PATH, s_srv_ip);

            st_enter(ST_PROMPT);
            snprintf(cmd, sizeof cmd, "AT+CIPSEND=%u\r\n", (unsigned)s_req_len);
            send_str(cmd);

        } else if (el > 8000) {
            ota_fail(OTA_E_TCP);
        }
        break;

    case ST_PROMPT:
        if (s_got_prompt) {
            /* 提示符来了，把 GET 报文灌进去 */
            ESP_RawSend((const uint8_t *)s_req, s_req_len);
            st_enter(ST_SEND);
        } else if (s_f_err) {
            ota_fail(OTA_E_SEND);
        } else if (el > 3000) {
            ota_fail(OTA_E_SEND);
        }
        break;

    case ST_SEND:
        if (s_f_sendok) {
            st_enter(ST_HEAD);
        } else if (s_f_sendfail || s_f_err) {
            ota_fail(OTA_E_SEND);
        } else if (el > 6000) {
            ota_fail(OTA_E_SEND);
        }
        break;

    case ST_HEAD:
        if (s_hdr_done) {
            st_enter(ST_BODY);
            /* 注意：st_enter 会清标志位，但不会动 s_hdr_done / s_recv，
             * 这两个是"数据进度"，必须保留。 */
        } else if (el > 15000) {
            ota_fail(OTA_E_TIMEOUT);
        }
        break;

    case ST_BODY:
        if (el > OTA_DOWNLOAD_TIMEOUT_MS) {
            ota_fail(OTA_E_TIMEOUT);
        }
        break;

    case ST_CLOSE2:
        if (s_f_ok || s_f_err || s_f_closed || el > 1500) {
            st_enter(ST_FINISH);
        }
        break;

    case ST_FINISH: {
        OtaCtrl c;

        s_state = OTA_S_VERIFY;

        /* ① CRC 对不对 —— 这是"包完整"的唯一凭据 */
        if (crc_end(s_crc) != s_expect_crc) {
            ota_fail(OTA_E_CRC);
            break;
        }

        /* ② 写控制块：告诉 Bootloader "有货，下次开机装它" */
        memset(&c, 0, sizeof c);
        c.magic = OTA_MAGIC;
        c.state = OTA_ST_READY;
        c.size  = s_total;
        c.crc   = s_expect_crc;
        c.ver   = s_fw_ver;
        c.retry = 0;

        /* 控制块在扇区 3，写之前必须先擦（Flash 只能 1→0）。
         * 这里只有一次擦除（约 150ms），可以接受。 */
        if (W25Q64_SectorErase(OTA_CTRL_OFF / 4096UL) != 4096
            || W25Q64_Write(OTA_CTRL_OFF, (uint8_t *)&c, sizeof c) != (int)sizeof c) {
            ota_fail(OTA_E_FLASH);
            break;
        }

        s_ver_last = s_fw_ver;
        s_state = OTA_S_OK;
        st_enter(ST_HOLD);
        break;
    }

    case ST_HOLD:
        /* 成功之后等 1.5 秒，让屏幕把 "OK 100%" 显示出来，再重启。
         * 重启后 Bootloader 会看到 state=READY，开始装机。 */
        if (s_state == OTA_S_OK && el > 1500) {
            NVIC_SystemReset();
        }
        break;

    default:
        break;
    }
}
