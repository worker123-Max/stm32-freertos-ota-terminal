#ifndef __ESP8266_MQTT_H__
#define __ESP8266_MQTT_H__

#include "stdint.h"

/* =====================================================================
 * esp8266_mqtt.h —— ESP8266（AT 固件）+ 巴法云 MQTT 上报
 * v14：整条流程改成「非阻塞状态机」，主循环每调一次只往前走一小步，
 *      不会再出现上电卡 20~30 秒、重连时 OLED 卡住不动的问题。
 * ===================================================================== */

/* 1=已连上巴法云、可以发数据；0=正在连/断开 */
extern volatile uint8_t g_mqtt_connected;

/* 连接诊断：让 OLED 直接显示每一步成败，定位卡在哪一环 */
typedef struct {
    uint8_t at_ok;        /* AT 握手：1=模块有回应（能收到 OK） */
    uint8_t wifi_ok;      /* CWJAP 连 WiFi：1=拿到 IP */
    uint8_t tcp_ok;       /* CIPSTART 连巴法云：1=TCP 建立 */
    uint8_t mqtt_ok;      /* MQTT CONNACK：1=云端接受 */
    uint8_t stage;        /* 当前正在做哪步：1=AT 2=WiFi 3=TCP 4=MQTT 5=在线 */
    uint8_t wifi_err;     /* v15新增：连WiFi失败原因（ESP 回的 +CWJAP:n 里的 n） */
    char    last_resp[24];/* ESP 最近一句原始应答，如 "WIFI GOT IP" / "ERROR" */
    uint16_t retry_cnt;   /* 重连次数，判断是不是一直在重试 */
    uint16_t pub_cnt;     /* 已成功发出的上报条数（v14 新增，证明链路真在跑） */
    uint8_t  scan_done;   /* 0=还没扫过 1=扫成功 2=扫失败 */
    uint8_t  scan_cnt;    /* 扫到了几个 2.4G WiFi */
    uint8_t  scan_found;  /* 1=扫到的名字里有 WIFI_SSID 这个 */
    uint8_t  scanning;    /* v17新增：1=正在扫描（屏幕显示 SCANNING） */
    char     scan_name[13];/* v17新增：扫到的第一个 WiFi 名字，帮判断名字是否写错 */
    uint8_t  cur_state;   /* v18新增：状态机当前的原始状态号，屏幕直接显示，用来定位 */
    uint16_t rx_bytes;    /* v19新增：累计从 ESP 收到的字节数（判断"有没有回话"） */
    uint16_t tx_bytes;    /* v19新增：累计发给 ESP 的字节数（判断"发出去没"） */
    uint8_t  mqtt_rc;     /* v20新增：CONNACK 返回码。0=接受 1=协议版本 2=ClientID被拒
                           *          4=用户名密码错 5=没授权 0xFF=6秒内没收到任何应答 */
    uint16_t pub_bf;      /* 离线补发的条数（重连后 0.2 秒一条追上去的） */
    uint16_t pub_rep;     /* v29：正常上报条数（在线时存一条报一条） */
    uint16_t q_pending;   /* v29：还有几条历史没发出去（补发时看这个数往下掉） */
    uint8_t  sub_ok;      /* v55：1=SUBACK 确认订阅成功，0=没订上（只影响下行） */
    uint16_t cmd_cnt;     /* v55：收到并接受的命令条数 */
    uint16_t cmd_ign;     /* v55：被主动丢掉的下行包（自身回环/保留消息） */
    char     cmd_last[20];/* v55：最后一条命令原文，屏幕和串口都能看 */
} ESP_Diag;
extern volatile ESP_Diag g_esp_diag;

/* wifi_err 的含义（对应 AT 固件回的 +CWJAP:n） */
#define WIFI_ERR_TIMEOUT   1   /* 超时：信号弱 / 离太远 */
#define WIFI_ERR_PASSWORD  2   /* 密码错 */
#define WIFI_ERR_NO_AP     3   /* 找不到这个 WiFi（名字写错 / 是 5G） */
#define WIFI_ERR_JOINFAIL  4   /* 连接失败：常见于供电不足、模块重启 */

/* 初始化：只做「使能 USART1 接收中断 + 打开发送中断」这类准备动作，
 * 立刻返回（微秒级）。真正的连接由 Task() 一点一点推进，
 * 所以上电时屏幕不会卡住。上电调用一次即可。 */
void ESP8266_MQTT_Init(void);

/* 主循环里反复调用（建议每 10~20ms 一次）。
 * 每次只推进状态机的一小步：发一条指令、或者看有没有收到应答。
 * 绝不会在里面死等，返回时间通常是几十微秒。 */
void ESP8266_MQTT_Task(void);

/* 把一条 JSON 交给状态机去发（不等发完就返回）。
 * 返回 1=已受理（会由 Task 自动发出去），0=当前没连上/正在发上一条。
 * json 形如 {"temp":23.0,"humi":39.1,"pitch":3.2,"roll":-1.0} */
uint8_t MQTT_Publish(const char *json);

/* 查询当前状态机处在哪一步（调试用，返回 ESP_STATE_xxx 的数字） */
uint8_t ESP8266_MQTT_State(void);

/* 状态机编号，配合 ESP8266_MQTT_State() 使用 */
#define ESP_STATE_IDLE        0   /* 还没开始 */
#define ESP_STATE_AT          1   /* 发 AT 探活 */
#define ESP_STATE_ATE0        2   /* 关回显 */
#define ESP_STATE_CWMODE      3   /* 设 STA 模式 */
#define ESP_STATE_CIPMODE     4   /* 关透传，用普通模式 */
#define ESP_STATE_CIPCLOSE    5   /* 清旧连接 */
#define ESP_STATE_CWJAP       6   /* 连 WiFi */
#define ESP_STATE_CIPSTART    7   /* 连巴法云 TCP */
#define ESP_STATE_SEND_PROMPT 8   /* 发 AT+CIPSEND=n，等 '>' */
#define ESP_STATE_SEND_DATA   9   /* 发报文本体，等 SEND OK */
#define ESP_STATE_WAIT_ACK   10   /* 等 MQTT CONNACK */
#define ESP_STATE_ONLINE     11   /* 在线，可以上报 */
#define ESP_STATE_BACKOFF    12   /* 失败后歇一会儿再重来 */
#define ESP_STATE_ESCAPE     13   /* 上电先发 +++ 退出可能残留的透传模式 */
#define ESP_STATE_AUTOCONN   14   /* 关掉模块自己的自动重连（v15 新增） */
#define ESP_STATE_SCAN       15   /* 扫一圈周边 WiFi，看目标名在不在（v16 新增） */
#define ESP_STATE_SNTP_CFG   16   /* v26：告诉 ESP 用哪个 NTP 服务器、时区多少 */
#define ESP_STATE_SNTP_WAIT  17   /* v26：静等 1.5 秒，让 ESP 真正同步上 */
#define ESP_STATE_SNTP_GET   18   /* v26：问一次"现在几点"，解析并校准本机 RTC */
#define ESP_STATE_SUBACK     19   /* v55：等云端回 SUBACK，确认订阅成功 */

/* v26：状态机是不是"正忙着跟 ESP 收发"。
 * Flash 擦除要 45~400ms，这期间主循环停转，串口环形缓冲会被灌爆，
 * 所以 history.c 在写 Flash 之前先问一句：现在方便卡 400ms 吗？
 * 不方便就跳过这一次 Flash 写入（RAM 那一份照写）。 */
uint8_t ESP8266_MQTT_Busy(void);

/* v29：发布结果回报。
 * MQTT_Publish() 返回 1 只代表"排上队了"，不代表云端收到。
 * 上层要过一会儿再来问一句：0=还在发/没有结果，1=成功，2=失败。
 * 只有拿到 1 才能推进"已发送到哪一条"。 */
uint8_t MQTT_TakePubResult(void);

/* =====================================================================
 * v55：下行命令
 * ---------------------------------------------------------------------
 * 云端往同一个主题发一句纯文本，设备订阅后就能收到：
 *     reboot              重启（不用跑过去按复位）
 *     ota                 立刻开始 OTA（等价于第 9 页按 K2）
 *     ip=192.168.1.100    改 OTA 服务器地址并存进 W25Q64
 *
 * 每隔 5 秒上报的 JSON 会被云端原样推回设备自己（MQTT 规定 broker
 * 要发给所有订阅者，含发布者），所以解析时以 '{' 开头的 payload
 * 一律判为"自己的数据"，直接丢掉 —— 见 esp8266_mqtt.c 的 Cmd_Do()。
 *
 * 命令不在中断/收包现场执行，只登记下来，由 Task_ESP 下一轮取走干活。
 * 原因：改 IP 要擦 Flash（最长 400ms）、重启更不能在解析途中做。
 * ===================================================================== */
#define MQTT_CMD_NONE    0
#define MQTT_CMD_REBOOT  1
#define MQTT_CMD_OTA     2
#define MQTT_CMD_SETIP   3

/* 取一条待执行命令。返回 MQTT_CMD_xxx，0 表示没有。
 * arg/argsz 只在 SETIP 时有用（拿到 "192.168.1.100" 这样的字符串）。
 * 同一时刻只保留最后一条：20KB RAM 上再开队列不值当，
 * 而且用户连发三条时，通常只想要最后那条生效。被覆盖的计入 cmd_ign。 */
uint8_t MQTT_TakeCmd(char *arg, uint8_t argsz);

/* v55：往诊断行里写一句话（第 5 页 RSP 行）。执行命令后回报结果用。 */
void ESP_Diag_SetResp(const char *txt);

/* =====================================================================
 * v50：OTA 下载用的裸字节接口
 * ---------------------------------------------------------------------
 * 固件包是二进制，不能走"按行解析"那一套（数据里的 0x0D 0x0A 会被
 * 当成换行切碎）。下载期间 Task_ESP 改调 Ota_Poll()，
 * 由它直接操作下面这几个函数，原来的 MQTT 状态机完全不动。
 * ===================================================================== */
uint16_t ESP_RawAvailable(void);              /* 接收缓冲里还有多少字节 */
uint8_t  ESP_RawGet(uint8_t *ch);             /* 取一个字节，1=取到 */
void     ESP_RawSend(const uint8_t *buf, uint16_t len);  /* 发一串字节 */
uint16_t ESP_RawTxRoom(void);                 /* 发送缓冲还能塞多少 */
void     ESP_RawFlush(void);                  /* 清空接收缓冲 */

/* v50：OTA 用掉了 TCP 连接之后，让 MQTT 状态机从头重连一次。
 * 下载结束（不管成败）都要调一下，否则状态机会以为还连着，
 * 傻乎乎地往一条已经关掉的连接里发数据。 */
void ESP8266_MQTT_ForceReconnect(void);

#endif /* __ESP8266_MQTT_H__ */
