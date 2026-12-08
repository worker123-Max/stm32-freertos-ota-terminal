#ifndef __OTA_H__
#define __OTA_H__

#include <stdint.h>

/* =====================================================================
 * ota.h —— App 侧的 OTA 下载客户端
 * ---------------------------------------------------------------------
 * 分工：
 *   Bootloader  → 只负责"把 W25Q64 里的镜像搬进片内 Flash"
 *   ota.c（这里）→ 只负责"把服务器上的固件包下载到 W25Q64"
 *
 * 两边通过 W25Q64 里的控制块（ota_layout.h 的 OtaCtrl）交接，
 * 谁也不直接改对方的代码，职责清楚，出问题也好定位。
 *
 * 【为什么下载期间要独占串口】
 *   ESP8266 平时是"按行解析"的（认 OK / ERROR / +IPD）。
 *   固件包是二进制，里面全是 0x0D 0x0A，按行切会把数据切碎。
 *   所以下载期间 Task_ESP 不调 ESP8266_MQTT_Task()，
 *   改调 Ota_Poll()，由它直接操作串口环形缓冲。
 *   下载结束（成功或失败）再切回去，MQTT 链路不受影响。
 * ===================================================================== */

/* ---------------- 对外状态（屏幕显示用） ---------------- */
#define OTA_S_IDLE      0   /* 待机：可以按 K2 开始 */
#define OTA_S_BUSY      1   /* 正在下载/擦除/连接 */
#define OTA_S_VERIFY    2   /* 收完了，正在校验 CRC */
#define OTA_S_OK        3   /* 成功，1.5 秒后自动重启装机 */
#define OTA_S_FAIL      4   /* 失败，可按 K2 重试 */

/* ---------------- 错误码（屏幕只显示后 12 个字符，所以配了短名） ---------------- */
#define OTA_E_NONE      0   /* 没有错误 */
#define OTA_E_TCP       1   /* 连不上服务器（IP/端口/防火墙） */
#define OTA_E_HTTP      2   /* HTTP 应答不是 200，或者头里没写长度 */
#define OTA_E_SIZE      3   /* 长度不对：0 字节，或者超过 48KB */
#define OTA_E_TIMEOUT   4   /* 下载中途卡住（超时） */
#define OTA_E_CRC       5   /* CRC 对不上，包是坏的 */
#define OTA_E_FLASH     6   /* W25Q64 写失败 */
#define OTA_E_SEND      7   /* AT+CIPSEND 没成功 */
/* v50.1 新增：ESP 压根没连上 WiFi。
 *
 * 为什么单独分一个码：CIPSTART 失败和"没上网"在屏幕上原本都显示 TCP FAIL，
 * 于是人会去查 IP —— 可真正的原因往往是板子没连上热点
 * （热点是 5GHz、开了 AP 隔离、或者 SSID/密码不对）。
 * 分开显示能省掉一大圈瞎猜。 */
#define OTA_E_NOWIFI    8   /* 没连上 WiFi（不是 IP 的问题） */

/* 上电调一次：读一下 W25Q64 里的控制块，知道"上次装的是哪一版" */
void Ota_Init(void);

/* =====================================================================
 * v55：OTA 服务器地址（运行期可改，掉电不丢）
 * ---------------------------------------------------------------------
 * 默认值仍来自 esp8266_config.h 的 OTA_SERVER_IP / OTA_SERVER_PORT。
 * 如果 W25Q64 的配置扇区（CFG_OFF）里存过一份，Ota_Init() 里会用存的那份
 * 覆盖默认值 —— 于是"电脑换了 IP"再也不需要改头文件重烧。
 *
 * 改地址的入口是云端下行命令 ip=x.x.x.x（见 esp8266_mqtt.h），
 * 也可以在代码里直接调 Ota_SetServerIp()。
 * ===================================================================== */
const char *Ota_ServerIp(void);              /* 当前生效的地址（显示用） */
uint16_t    Ota_ServerPort(void);            /* 当前生效的端口 */
uint8_t     Ota_LoadCfg(void);               /* 供 Ota_Init 调用；1=读到存过的配置
                                              * 只改 RAM，不碰 Flash */

/* 改地址：校验 + 改 RAM 立即生效，**不写 Flash**。
 * 返回 1=成功 0=格式不对。落盘由 Task_Hist 调 Ota_SaveCfg() 完成 ——
 * 整个系统只允许一个任务在同一时刻写 W25Q64，原因见 ota.c 里的注释。 */
uint8_t     Ota_SetServerIp(const char *ip);

/* 把待写的地址落盘（Task_Hist 每轮调一次，没东西写时立刻返回）。
 * 返回 1=写成功 0=失败（下轮重试） 2=没有要写的 */
uint8_t     Ota_SaveCfg(void);

/* =====================================================================
 * v56：配置自检 —— 让屏幕能一眼看出"改的 IP 到底存没存住"
 * ---------------------------------------------------------------------
 * 为什么要专门做这一页
 * --------------------------
 * "远程改 IP 然后 OTA"这条链上有四次交接，任何一次断了，屏幕上的
 * 表现都很像"没反应"：
 *
 *   云端命令 →(1) 收到了吗 →(2) RAM 改了吗 →(3) 落盘了吗 →(4) 下载用的是它吗
 *
 * 只显示一个 IP 时，这四种情况的画面完全一样。所以把三段地址并排：
 *   R = RAM 里当前生效的（OTA 真正拿去连的那一份）
 *   F = Flash 里存住的那份（重启后还能回来的那份）
 *   D = 编译期默认（esp8266_config.h 里写死的那份）
 *
 *   R 和 D 相同、发过命令也没变 → 命令没进来（订阅/主题问题）
 *   R 变了、F 没变             → 落盘没成功（W25Q64 擦写问题）
 *   重启后 R 又回到 D          → 落盘确实没生效（配置区被擦坏）
 *   R 和 F 都对、OTA 连不上    → 不是配置的事，是网络/服务器没开
 * ===================================================================== */
#define OTA_CFG_EMPTY   0   /* 配置区是空的（从没存过，或者刚被擦掉） */
#define OTA_CFG_MAGIC   1   /* magic 对不上：不是本系统的数据，或只写了一半 */
#define OTA_CFG_SUM     2   /* 存过，但累加校验错 —— 内容坏了 */
#define OTA_CFG_OK      3   /* 有效，开机时用的就是它 */

/* 下面四个都只是读 RAM 里的快照，**不会去碰 W25Q64**，
 * 所以可以放心在刷屏任务里每 250ms 调一次。 */
uint8_t     Ota_CfgStatus(void);    /* 最近一次读/写 Flash 时判定出的状态 */
const char *Ota_CfgIp(void);        /* Flash 里存的那份地址（没有则 "--none--"） */
uint8_t     Ota_CfgDirty(void);     /* 1 = RAM 有新地址，还没落盘 */
const char *Ota_ServerIpDef(void);  /* 编译期默认地址（头文件里那个） */

/* 恢复编译期默认：立刻改 RAM，擦除配置区这一步交给 Task_Hist。
 * 和 Ota_SetServerIp 一样，调用方可能跑在 ESP 任务上，不能碰 SPI。 */
void        Ota_CfgReset(void);

/* 开始升级。返回 1=已开始，0=已经在跑了 */
uint8_t Ota_Start(void);

/* 主动取消（下载途中按 K2）。会把状态打回 IDLE 并让 ESP 重连 */
void Ota_Abort(void);

/* 主循环里反复调用。只在 Ota_Active() 为 1 时调用，
 * 每调一次只走一小步，绝不长时间阻塞（除了擦/写 Flash 的那一下）。 */
void Ota_Poll(void);

/* 1 = 正在下载，这时候 Task_ESP 不能跑 MQTT 状态机 */
uint8_t Ota_Active(void);

/* 查询接口（屏幕用） */
uint8_t  Ota_State(void);
uint8_t  Ota_Error(void);
uint8_t  Ota_Progress(void);      /* 0~100 */
uint32_t Ota_RecvBytes(void);     /* 已收字节 */
uint32_t Ota_TotalBytes(void);    /* 总字节（头部解析出来之前是 0） */
uint32_t Ota_PendingVersion(void);/* 控制块里记的版本号（没有就是 0） */

/* 把错误码翻成屏幕能显示的短字符串（最多 12 字符） */
const char *Ota_ErrText(uint8_t e);

/* v50.1：HTTP 失败时服务器回复的头 16 个字符（正常时为 ""）。
 * 用来在屏幕上区分「404/502/HTML 劫持」和「收到一堆乱码」。 */
const char *Ota_HdrEcho(void);

/* 当前处在哪一步：INIT / ERASE / CONNECT / SEND / DOWN / VERIFY / DONE
 * （进度条在擦除和连接阶段一直是 0%，靠这个才知道它没卡死） */
const char *Ota_Phase(void);

#endif /* __OTA_H__ */
