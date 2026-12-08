# STM32 边缘采集终端（FreeRTOS + 双区 OTA）

STM32F103C8T6 上跑的多任务采集终端：通过 Modbus 轮询从机的温湿度与倾角，
数据落 W25Q64 历史队列，ESP8266 走 MQTT 上云；断网期间本地缓存、恢复后补发；
支持 48KB 双区 OTA 远程升级，升级中途断电可自动重试。

> 整个项目最花时间的不是"把数据发出去"，而是**断电、断网、升级失败这些异常路径**。
> 下面每一节都在回答"出问题的时候怎么不丢数据、不变砖"。

---

## 功能

| 能力 | 说明 |
|---|---|
| 数据采集 | Modbus RTU 轮询从机，温湿度与角度交替读取，300 ms 一轮 |
| 本地存储 | W25Q64 环形队列，seq 单调递增，掉电不丢 |
| 断网补发 | 发送成功才推进水位，恢复后从断点续传，不重不漏 |
| 数据上云 | ESP8266 AT 指令 + MQTT，5 秒一报 |
| 掉电续传 | BKP 备份寄存器保存发送水位，重启接着发 |
| 远程升级 | 48KB 双区 OTA，CRC32 校验，断电重试，失败保留现场 |
| 可靠性 | 5 任务交叉心跳看门狗，单任务卡死即复位 |
| 本地交互 | 10 页 OLED 界面 + 双按键，可现场查看链路、历史、OTA、系统诊断 |

---

## 硬件

| 部件 | 型号 | 接口 | 用途 |
|---|---|---|---|
| 主控 | STM32F103C8T6 | — | 72 MHz，64 KB Flash / 20 KB RAM |
| 外部存储 | W25Q64 | SPI1 | 8 MB，历史队列 + OTA 镜像暂存 |
| 显示 | SSD1306 128×64 | I2C1 | 10 页本地界面 |
| 联网 | ESP8266 | USART2 | AT 指令，MQTT 上报 + OTA 下载 |
| 现场总线 | MAX485 | USART1 | Modbus RTU 轮询从机 |
| 从机 | STM32 + DHT11 + MPU6050 | RS485 | 温湿度、三轴倾角 |

---

## 软件架构

```mermaid
graph LR
    subgraph SLAVE["Modbus 从机"]
        DHT[DHT11] --> S_MCU[STM32 从机]
        MPU[MPU6050] --> S_MCU
    end

    subgraph MASTER["主机 STM32F103C8T6"]
        MB[Task_Modbus<br/>轮询] --> SNAP[数据快照]
        SNAP --> HIST[Task_Hist<br/>历史写入]
        SNAP --> UI[Task_UI<br/>OLED 显示]
        HIST <--> W25[(W25Q64<br/>历史队列)]
        ESP[Task_ESP<br/>AT 状态机] --> MQTT[(MQTT 云端)]
        WDG[Task_WDG<br/>心跳检查] -.-> MB
        WDG -.-> HIST
        WDG -.-> UI
        WDG -.-> ESP
    end

    S_MCU -->|RS485 Modbus RTU| MB
    ESP -->|断点补发| HIST
    ESP -.->|OTA 下载| W25
```

**关键点：任务之间不共享可变数据，只交换快照。**
`Task_Modbus` 采完写一份 `SensorSnap`，`Task_UI` 显示前先拷一份再画。
这样屏幕刷新慢不会拖累采集，采集出错也不会把半截数据画到屏上。

---

## 任务划分

| 任务 | 优先级 | 栈 | 周期 | 职责 |
|---|---|---|---|---|
| `Task_ESP` | 4（最高） | 1536 B | 10 ms | AT 指令状态机、MQTT 上报、OTA 下载 |
| `Task_Modbus` | 3 | 768 B | 300 ms | 轮询从机，失败最多等 500 ms |
| `Task_UI` | 2 | 1280 B | 中断唤醒 / 250 ms 刷屏 | OLED + 按键消抖 |
| `Task_Hist` | 1 | 704 B | 5 s / 10 s | 历史写入、补发自检 |
| `Task_WDG` | 0（最低） | 512 B | 200 ms | 交叉检查心跳，全活才喂狗 |

**为什么 ESP 最高、看门狗最低**

ESP 任务在等 `OK` / `SEND OK` 这类应答，晚一拍就可能被判超时，链路要重连，所以给最高优先级。
看门狗任务给最低，是刻意的：如果高优先级任务疯狂空转不让出 CPU，看门狗根本轮不到，
自然也喂不上狗——**CPU 被霸占就等于系统不正常，本来就该复位**。

**为什么只把 UI 任务改成事件驱动，其余四个保持轮询**

改之前 5 个任务全是 `vTaskDelay` 轮询，其中最浪费的是 `Task_UI`：20 ms 醒一次，
一秒醒 50 次，真正有按键的时刻不到其中的 1%。

v52 把按键改成 EXTI 上升沿中断 + `vTaskNotifyGiveFromISR`，UI 任务改成
`ulTaskNotifyTake(pdTRUE, 250 ms)`：有按键就立刻醒，没按键就睡满 250 ms 顺手刷屏。

其余四个**刻意不动**，因为它们的"轮询"不是浪费，而是协议或业务本身决定的：

| 任务 | 保持轮询的理由 |
|---|---|
| `Task_Modbus` | Modbus 是主从协议，主站就该定时问从站，这不叫"等事件" |
| `Task_Hist` | 采集周期是业务需求（5 s 一条），不是"有事才写" |
| `Task_ESP` | AT 指令是请求-应答，10 ms 推进一次状态机就是它的工作方式 |
| `Task_WDG` | 看门狗必须周期检查，改成事件驱动反而会失效 |

**中断里只做一件事：叫醒任务。** 消抖要连采 25 ms、按住连发要知道"现在还按着"，
这些都做不到在中断里完成，所以中断只当门铃，具体处理留在任务上下文。
用任务通知而不是信号量：任务自带的 4 字节通知值零额外开销，
而创建一个二值信号量要 80 多字节控制块，得从 5.5 KB 堆里分。

---

## 系统诊断页（第 10 页）

```
IDLE 96%  W 4/s          ← 只是格式示例，数字以实机为准
STK ESP288 UI192
MB128 HI112 WD128
HP 1840/1204 V54
```

| 字段 | 含义 | 怎么读 |
|---|---|---|
| `IDLE` | CPU 空闲率 | 用 DWT 周期计数器 + `configGENERATE_RUN_TIME_STATS` 算的 **IDLE 任务实占比例**。不是"数空闲钩子被调了几次"——那个办法在 v53 用过，结论是错的，见 CHANGELOG 阶段八 |
| `W` | UI 任务每秒唤醒次数 | 事件驱动改造前恒为 **50**（`vTaskDelay(20)`），改造后空闲时约 **4**（250 ms 刷屏一次），按住键会冲到 40 以上。这一行就是 v52 改造的验收指标 |
| `STK` | 各任务历史最少剩余栈，单位 **word** | ×4 才是字节。小于 32（128 B）要加大；大于 100 说明有余量，可以收 |
| `HP` | 当前堆剩余 / 上电以来 **最低** 值，单位字节 | 后一个数才是关键：一路逼近 0 说明 `xTaskCreate` 随时会静默失败——那种故障最难现场复现 |

---

## Flash 分区

片内 64 KB 切成两块，Bootloader 和 App 共用同一份分区定义（`shared/ota_layout.h`）：

| 区域 | 起始地址 | 大小 | 内容 |
|---|---|---|---|
| Bootloader | `0x08000000` | 16 KB | 上电检查控制块、CRC 校验、搬运镜像 |
| App | `0x08004000` | 48 KB | 主程序（当前占用 35 KB，余量 13 KB） |

W25Q64（8 MB）按扇区划分：

| 偏移 | 扇区 | 用途 |
|---|---|---|
| `0x000000` | 0–1 | 历史数据环形队列 |
| `0x002000` | 2 | 开机自检专用（随便擦） |
| `0x003000` | 3 | OTA 控制块（32 字节） |
| `0x004000` | 4–15 | OTA 镜像暂存（48 KB） |

**三处地址必须同时对齐**，错一个就表现为"能烧进去，一上电就 HardFault"：

1. `shared/ota_layout.h` 的 `APP_BASE = 0x08004000`
2. `system_stm32f1xx.c` 的 `VECT_TAB_OFFSET = 0x4000`
3. Keil 工程的 IROM1 起始地址 `0x8004000`，大小 `0xC000`

---

## OTA 升级流程

### 一次升级的完整链路

```mermaid
sequenceDiagram
    participant U as 用户
    participant A as App 运行中
    participant S as OTA 服务器
    participant W as W25Q64
    participant B as Bootloader

    U->>A: 第 9 页按 K2
    A->>A: 擦除镜像区（12 扇区，每扇区喂狗）
    A->>S: TCP 连接 + GET /fw.bin
    S-->>A: 200 OK + Content-Length + X-CRC32
    A->>W: 边收边写，增量 CRC32
    A->>A: CRC 比对 → 写控制块 state=READY
    A->>A: 1.5 秒后 NVIC_SystemReset
    B->>W: 读控制块，state=READY
    B->>B: 校验镜像 CRC
    B->>B: 擦除 App 区 48 页（每页喂狗）
    B->>B: 拷贝 + 读回校验
    B->>W: 清控制块 state=IDLE（保留版本号）
    B->>A: 跳转，校验 SP/PC/Thumb 位
```

### 控制块（32 字节，存 W25Q64 扇区 3）

| 字段 | 用途 |
|---|---|
| `magic` | `"OTA1"`，不匹配整块作废 |
| `state` | IDLE / READY / COPYING / FAILED |
| `size` / `crc` | 镜像长度与校验值，下载时核对 |
| `ver` | 版本号，屏幕显示 `LAST VER` |
| `retry` | 已尝试拷贝次数，满 3 次停止 |

**为什么控制块放 W25Q64 而不是 BKP**

拷贝过程中如果掉电，`state` 必须还留着 `COPYING`，下次上电才知道"上次没干完，得重来"。
BKP 靠纽扣电池，电池没电就丢了——那种情况下 App 区已经被擦成半截，却没人知道要重拷，板子就废了。

### 断电保护的三层

1. **下载阶段掉电**：控制块还没写 `READY`，Bootloader 不动作，老 App 完好
2. **拷贝阶段掉电**：控制块是 `COPYING`，上电自动重试（镜像还在 W25Q64）
3. **连续 3 次失败**：状态转 `FAILED`，停在 `COPY FAILED / USE ST-LINK`，不无限重启

---

## 关键设计决策

**① 断网补发为什么用水位线，而不是"标记已发"**

每条记录标一个 `sent` 位，每发一条就要擦一次 Flash，W25Q64 擦写寿命只有 10 万次，
5 秒一条的话一个月就写废了。水位线是一个整数，只存在 BKP 里，改它不产生任何 Flash 擦写。

**② 水位线为什么存 BKP 而不是 Flash**

同上，水位每秒都在变，放 Flash 里寿命撑不住。BKP 是备份寄存器，写一次就几个时钟周期。

**③ 数据为什么先写 Flash 再上报，而不是反过来**

上报会失败（断网），Flash 写入不会。先落地再发送，最坏情况是"多发一条"，而不是"丢一条"。
所以发送成功后才推进水位，保证至少一次语义。

**④ 看门狗为什么要交叉检查，而不是单点喂狗**

如果让 ESP 任务喂狗，ESP 自己活着、HIST 死了，看门狗永远不动作。
必须四个任务的心跳**全都变过**才喂一次，任何一个卡死就立刻停喂。

---

## 踩坑记录

这些是真实调试过的故障，每条都写清"现象 → 根因 → 修复"。

### 1. OTA 下载总是 `HTTP ERR`，第 4 行显示二进制乱码

**现象**：服务器日志显示 200 正常返回，但板子判定 HTTP 失败。
**根因**：`SEND OK` 和 `+IPD,1460:HTTP/1.1 200 OK` 挤在同一批串口字节里到达。
状态机先把整批字节当"发送确认"消化完，再切换到接收状态时，HTTP 头已经被当文本行丢掉了。
**修复**：收到 `SEND OK` 的行结束符时**立即**切到 `ST_HEAD` 并清零 `+IPD` 解析状态，不等整批处理完。

### 2. `CONNECT` 判定把 `CONNECT FAIL` 当成连接成功

**现象**：明明连不上，屏幕却显示已连接，后面的 `CIPSEND` 全部超时。
**根因**：`strstr(line, "CONNECT")` 会匹配到 `"CONNECT FAIL"` 里的子串。
**修复**：先排除含 `FAIL` / `ERROR` / `DISCONNECT` 的行，再认行首 `CONNECT` 或 `ALREADY CONNECT`。

### 3. 屏幕上的 IP 显示成 `10.20.148.6`，看着像填错了

**现象**：OTA 报 `TCP FAIL`，屏幕上 IP 少了最后一位，白查了半天配置。
**根因**：格式化串写成 `"%.11s:%u"`，13 个字符的 IP 被硬截断。
**修复**：IP 单独占一行完整显示，端口挪到上一行。

### 4. OTA 卡在 `100%` 不重启

**现象**：下载完成、校验通过、屏幕显示 `OTA OK 100%`，但永远停在那一页。
**根因**：`Ota_Active()` 的判断没包含 `OTA_S_OK`，成功状态被当成"已结束"，
而真正负责延时重启的 `ST_HOLD` 分支永远执行不到。
**修复**：`OTA_S_OK` 也计入"占用中"。这类"差一个状态"的 bug 最隐蔽——所有日志都正常，就是不往下走。

### 5. 烧完 App，Bootloader 不见了

**现象**：App 能跑，但断电重启直接进 App，OTA 再也用不了。
**根因**：Keil 的烧录设置是 `-FO15`（Erase Full Chip），烧 App 时把 `0x08000000` 一起擦了。
**修复**：两个工程的 uvoptx 都改成 `-FO7`（Erase Sectors），只擦自己那段。

### 6. 新建的 Bootloader 工程烧不进去：`No ULINK2/ME Device found`

**根因**：新建工程没有 `.uvoptx`，Keil 默认调试器是 ULINK2，而实际用的是 ST-Link。
**修复**：把 `nTsel` 从 0 改成 6，调试器改成 ST-Link。
注意 Keil 退出时可能回写覆盖，改完要确认文件确实保存了。

### 7. 升级到一半被看门狗咬

**现象**：`ERASE` 阶段反复重启，升不上去。
**根因**：擦一个 W25Q64 扇区要 45–400 ms，ESP 任务卡在 SPI 等待里，
心跳晚了，而看门狗给它的宽限只有 500 ms。
**修复**：ESP 宽限放宽到 1500 ms。平时它 10 ms 转一圈，真卡死一秒半内照样抓到。

### 8. 关机一分半，时间戳只差 10 秒

**现象**：看板上"设备重启"提示前后两条数据只差 10 秒，但实际关机了 1 分半。
**根因**：重启提示行被插在了"重启后第一拍"**之前**（表格是倒序渲染的），
于是提示行夹在关机前最后一条和重启后第一条中间，看起来像"关机后 10 秒就重启了"。
**修复**：提示行改插在重启后第一拍之后。

### 9. 关机 7.5 小时，被算成 −4 秒

**现象**：时间轴出现负数间隔。
**根因**：11 条 `ts=0` 的脏记录（SNTP 没同步时写的）混进历史，
`LAG()` 取到 0 和真实时间相减，得到巨大负数。
**修复**：入库时给这类记录打 `ts_bad` 标记，`LAG()` 计算窗口函数时排除它们，看板按标记显示"无时间戳"。

---

## 编译与烧录

### 环境

- Keil MDK 5.x + ARMCC
- Node.js 18+（OTA 服务器）

### 首次编译前：填写本地配置

仓库里**不含真实的 WiFi 密码和云平台密钥**，只放了一份模板：

```bash
cp Core/Inc/esp8266_config.h.example Core/Inc/esp8266_config.h
```

然后打开 `esp8266_config.h` 填三项：

| 宏 | 填什么 |
|---|---|
| `WIFI_SSID` / `WIFI_PASS` | 你的热点或路由器 |
| `MQTT_USER` / `MQTT_PASS` | 云平台控制台的 AccessToken / ProjectKey |
| `OTA_SERVER_IP` | 跑固件服务器那台电脑的局域网 IP |

`Core/Inc/esp8266_config.h` 已经在 `.gitignore` 里，改完不会被提交，也不会在 `git status` 里冒出来。

### 先烧 Bootloader（只需一次）

```
打开 bootloader/MDK-ARM/boot.uvprojx
烧录设置：Erase Sectors（不要选 Erase Full Chip）
```

### 再烧 App

```
打开 MDK-ARM/v41_boot.uvprojx
IROM1 必须是 0x8004000 / 0xC000
烧录设置同样是 Erase Sectors
```

### 启动 OTA 服务器

```bash
cd ota_server
node ota_server.js
```

服务器会自动解析 Keil 输出的 hex、转成 bin、算 CRC32，
按文件修改时间热重载——**在 Keil 里 Rebuild 一次，这边刷新一下就是新固件**。

页面 `http://<电脑局域网 IP>:8080` 可以看到当前固件大小、CRC、版本号。

> 改过 `Core/Inc/*.h` 之后必须 **Rebuild**，不能只 Build——
> Keil 的依赖跟踪对头文件不总是可靠，改宏定义容易编译到旧的目标文件。

---

## 目录结构

```
v50_ota/
├── Core/
│   ├── Inc/                 头文件（含分区表引用）
│   └── Src/
│       ├── main.c           任务创建、9 页 UI、看门狗
│       ├── history.c        W25Q64 环形队列、断网补发
│       ├── esp8266_mqtt.c   AT 状态机、MQTT 报文、二进制透传
│       ├── ota.c            OTA 下载客户端（11 个子状态）
│       ├── clock.c          RTC + SNTP 校时
│       └── modbus_master.c  Modbus RTU 主机
├── Drivers/                 OLED、W25Q64 等板级驱动
├── Middlewares/             FreeRTOS 内核
├── shared/ota_layout.h      Bootloader 与 App 共用分区定义
├── bootloader/              独立工程：装机逻辑
├── ota_server/              Node.js 固件服务器
├── MDK-ARM/                 App 工程
├── CHANGELOG.md             版本演进记录
└── v50_OTA怎么用.md         详细烧录与升级说明
```

---

## 已知限制

- **RAM 占用 16.4 KB / 20 KB（82.0%）**。v54 之前是 17.9 KB（88.0%），
  按第 10 页实测的栈峰值（ESP 161 / UI 96 / MB 60 / HIST 70 / WDG 38 word）
  把五个任务栈从 1200 word 收到 848 word，FreeRTOS heap 由 7 KB 降到 5.5 KB。
  **这几个数是量出来的，不是估的** —— 改法见 CHANGELOG 阶段八。
- **只有一处 IPC，其余仍是定时轮询**：v52 起按键走 EXTI 中断 + 任务通知
  （`vTaskNotifyGiveFromISR` → `ulTaskNotifyTake`），UI 任务空闲时真正在睡。
  `Task_Modbus` / `Task_Hist` / `Task_ESP` / `Task_WDG` 仍用 `vTaskDelay`——
  它们本来就是"定时问从站 / 定时写 Flash / 推 AT 状态机 / 定时检查心跳"，
  不是"等事件"，改成事件驱动反而会破坏协议语义。
- **没有自动回滚**：新程序如果本身有 bug 起不来（不是下载失败，是装机成功但跑飞），
  Bootloader 不会退回旧版本，只能插 ST-Link。要做真正的"永不插线"，需要双镜像备份 + 启动确认标记。
- **无单元测试**：历史队列、补发一致性、OTA 状态机都是逻辑密集型代码，适合在 PC 上跑测试，
  目前全靠上板手测，回归一次要半天。
