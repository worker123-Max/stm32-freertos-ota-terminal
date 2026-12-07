# v50_ota 使用说明

> 目标：不用 ST-Link、不用拆机，板子自己从网上下新固件装进去。

---

## 一、一句话原理

板子把新固件**先下到 W25Q64（外挂的 8MB 小仓库）**，校验没问题了才重启，
由一小段专门负责"搬运"的程序（Bootloader）把它搬进片内 Flash。

搬家具的比方：**新家具先放储物间，确认没磕坏，再把旧的搬出去、新的搬进来**。
搬的过程中就算断电，储物间里那份还在，重新搬一次就行——所以不会砖。

---

## 二、Flash 怎么分的

片内 64KB 切成两块：

| 区域 | 起始地址 | 大小 | 放什么 |
|---|---|---|---|
| Bootloader | `0x08000000` | 16 KB | 开机先跑它，负责搬运 |
| App | `0x08004000` | 48 KB | 你原来的全部功能 |

当前占用：Bootloader **12.5KB / 16KB**，App **37.3KB / 48KB**（还剩 10.7KB）。

W25Q64（8MB）这么用：

| 地址 | 扇区 | 放什么 |
|---|---|---|
| `0x000000` | 0–1 | 历史数据（原来的，没动） |
| `0x002000` | 2 | 自检用，随便折腾 |
| `0x003000` | 3 | **OTA 控制块**（32 字节，记"有没有待装固件"） |
| `0x004000` | 4–15 | **固件镜像暂存区**（48KB） |

---

## 三、三个部分分别在哪

```
v50_ota/
├── Core/                  ← App（你原来的工程，改了分区和加了 OTA 页）
├── MDK-ARM/v41_boot.uvprojx   ← 编译 App 用这个（和以前一样）
├── shared/ota_layout.h    ← 分区表，两边共用这一份
├── bootloader/            ← Bootloader 独立工程
│   └── MDK-ARM/boot.uvprojx   ← 单独编译
└── ota_server/
    └── ota_server.js      ← 电脑上跑的固件服务器
```

---

## 四、第一次烧录（只做一次，顺序不能反）

### 第 1 步：烧 Bootloader

1. 打开 `bootloader/MDK-ARM/boot.uvprojx`
2. 按 F7 编译（应该是 0 Error）
3. 按 F8 下载到板子

### 第 2 步：确认调试器和擦除方式（关键！）

**两个工程都已经预设好了**（ST-Link + Erase Sectors），正常情况下这一步不用做。
但 Keil 在关闭工程时会覆盖配置文件，所以第一次烧之前扫一眼：

`Options for Target` → `Debug` 页签，右边 `Use:` 应该是 **ST-Link Debugger**；
点 `Settings` → `Flash Download` 页签，`Download Function` 应该是 **Erase Sectors**。

**为什么不能是 Erase Full Chip**：它会把整片 64KB 全擦掉，包括刚烧进去的 Bootloader。
`Erase Sectors` 只擦当前程序占用的扇区，Bootloader 那块地不动。

> 报 `No ULINK2/ME Device found` 就是 `Use:` 那栏还是 ULINK2，按第九节的方法改。

### 第 3 步：烧 App

1. 打开 `MDK-ARM/v41_boot.uvprojx`
2. F7 编译 → F8 下载

> 这个工程的 IROM 已经改成 `0x8004000 / 0xC000`，
> 下载会自动写到正确位置，**不需要你手动改地址**。

### 第 4 步：确认

上电后屏幕应该：

1. 先闪一下 `BOOTLOADER v1.0` / `CHECK...` / `START APP`（不到 1 秒）
2. 然后进正常的第 1 页

如果卡在 `NO APP FOUND`，说明 App 没烧进去或者地址不对。

---

## 五、日常升级（以后每次改代码）

### ① 编译 App

在 Keil 里按 **F7**（改了头文件就按 Rebuild）。

### ② 改 IP（只在电脑换了网络时才需要）

打开 `Core/Inc/esp8266_config.h`，找到这一行：

```c
#define OTA_SERVER_IP      "192.168.0.136"
```

改成**你电脑现在的局域网 IP**。查法：命令行敲 `ipconfig`，
看"无线局域网适配器 WLAN"下面的 IPv4 地址。

> 当前已经填成 `192.168.0.136`（你这台电脑的 WLAN 地址）。
> 板子和电脑必须连**同一个 WiFi**。

改完这个头文件要 **Rebuild**，然后重新烧一次 App（用 ST-Link，最后一次）。

### ③ 启动固件服务器

```bash
cd v50_ota/ota_server
node ota_server.js
```

看到这些就对了：

```
 OTA 固件服务器已启动
 本机访问   http://localhost:8080
[固件] 已加载 v41_boot.hex
       起始地址 0x8004000
       大小     37828 字节 (36.9 KB)
       CRC32    0x97E4E581
       版本     v50
```

浏览器打开 `http://localhost:8080` 也能看这些信息。

> **第一次跑 Windows 会弹防火墙窗口，必须点"允许"**，
> 否则板子连不上，屏幕会显示 `OTA FAIL / TCP FAIL`。
>
> 服务器会自动读 Keil 刚编译出的 hex，**改了代码不用重启服务器**，
> 下次请求自动是新固件。

### ④ 板子上按键升级

1. 按 K1 翻到**第 9 页**（标题 `OTA`）
2. 屏幕显示 `OTA READY` / `LAST VER 50` / `K2=START`
3. **按 K2 开始**
4. 屏幕上依次出现：

| 屏幕显示 | 含义 | 大概耗时 |
|---|---|---|
| `OTA INIT 0%` | 关旧连接、关透传 | < 1 秒 |
| `OTA ERASE 0%` | 擦 W25Q64 暂存区（12 个扇区） | 约 2 秒 |
| `OTA CONNECT 0%` | 连电脑 | < 1 秒 |
| `OTA SEND 0%` | 发 HTTP 请求 | < 1 秒 |
| `OTA DOWN n%` | 真正下载，进度条在动 | 20–40 秒 |
| `OTA VERIFY 100%` | 算 CRC 比对 | < 1 秒 |
| `OTA OK 100%` | 成功，1.5 秒后自动重启 | — |
| 重启后 `BOOTLOADER` → `OTA v50 ...` → `COPY n0%` | 搬进片内 Flash | 2–3 秒 |
| `COPY OK` → 进 App | 完成 | — |

5. 下载过程中按 **K2 可以取消**（屏幕回 `OTA FAIL`，可按 K2 重试）

> 下载期间 MQTT 上报会停（TCP 连接被 HTTP 借走了）。
> 升级完会自动重连巴法云，历史数据照常补发，**一条不丢**。

---

## 六、怎么验证"真断电也不会砖"

这是 OTA 最该测的一项，建议务必做一次：

1. 按 K2 开始升级
2. 等屏幕出现 `COPY 40%`（正在往片内 Flash 搬）时，**直接拔电**
3. 重新上电

预期：Bootloader 发现控制块里还写着 `COPYING`，**自动重新搬一遍**，
最后正常进 App。

连拔三次也一样能恢复（W25Q64 里那份镜像一直没动）。

---

## 七、错误码表

第 9 页显示 `OTA FAIL` 时，第二行就是原因：

| 屏幕 | 意思 | 怎么办 |
|---|---|---|
| `NO WIFI` | **板子根本没连上热点**（跟 IP 无关） | ①手机热点是不是 5GHz（ESP8266 只认 2.4GHz）②SSID/密码对不对 ③热点开了 AP 隔离 |
| `TCP FAIL` | WiFi 通了，但连不上电脑 | ①IP 对不对 ②服务器跑没跑 ③防火墙 ④热点 AP 隔离 |
| `HTTP ERR` | 服务器应答不对 | 是不是访问到了首页而不是 `/fw.bin`；hex 文件在不在 |
| `SIZE ERR` | 固件 0 字节或超过 48KB | App 编译出来是不是超了；hex 有没有生成 |
| `SEND ERR` | AT+CIPSEND 失败 | ESP 模块状态乱了，按 K2 重试一次基本就好 |
| `TIMEOUT` | 下载中途卡住 | WiFi 信号差；把电脑靠近一点再试 |
| `CRC ERR` | 包传坏了 | 重试；反复失败说明串口线/供电有问题 |
| `FLASH ERR` | W25Q64 写失败 | 检查 SPI 接线；芯片是不是坏了 |

---

## 八、万一砖了怎么救

**只要 Bootloader 还在，就永远能用 ST-Link 救回来**，步骤如下：

1. ST-Link 接上，Keil 打开 `MDK-ARM/v41_boot.uvprojx`
2. `Options` → `Debug` → `Settings` → `Flash Download`，
   勾上 **Erase Full Chip**（这次故意整片擦）
3. 按 F8 重新下载 App
4. 再打开 `bootloader/MDK-ARM/boot.uvprojx` 下载 Bootloader
5. 把擦除方式改回 **Erase Sectors**

> 真正会砖的情况只有一种：Bootloader 自己被写坏。
> 它只在烧录时写一次、运行期永不修改，所以概率极低。

---

## 九、几个必须知道的坑

| 坑 | 现象 | 原因 |
|---|---|---|
| **调试器选错** | 弹 `No ULINK2/ME Device found`，接着 `Flash Download failed - Target DLL has been cancelled` | 工程里的调试器是 ULINK2，你手上是 ST-Link。**两个工程都已改成 ST-Link**，如果还报就手动改一次（见下面） |
| 烧 App 时整片擦除 | 一上电就 `NO APP FOUND`，或者直接跑不起来 | `Erase Full Chip` 把 Bootloader 擦了 → 改成 `Erase Sectors`。**两个工程都已设成 Erase Sectors** |
| 忘了改 `VECT_TAB_OFFSET` | 能烧进去，一进中断就 HardFault | 已经改好了（0x4000），但如果你从老工程复制代码要记得 |
| IP 填错 / 电脑换网络 | `TCP FAIL` | 重新 `ipconfig` 查，改 `OTA_SERVER_IP` 后 Rebuild |
| 防火墙拦了 | `TCP FAIL`，但浏览器能开 | 防火墙放行 node.exe，或临时关掉试 |
| 只改了 .c 没 Rebuild | 烧进去还是老行为 | 改了 `.h`（尤其 `esp8266_config.h`）必须 Rebuild |
| 升级时正好在补发历史 | 补发会暂停，升级完继续 | 正常现象，数据不丢（在 Flash 里） |

### 万一还报 "No ULINK2/ME Device found"

说明 Keil 把配置文件又写回去了（它在关闭工程时会覆盖 `.uvoptx`）。手动改一次，10 秒：

1. 打开工程，点魔术棒（`Options for Target`）
2. **Debug** 页签 → 右上 `Use:` 下拉框 → 选 **ST-Link Debugger**
3. 点右边 `Settings` → `Port` 选 **SW**，`Max Clock` 填 **10 MHz**
4. 切到 **Flash Download** 页签 → 确认：
   - `Programming Algorithm` 里有 `STM32F10x_128`（没有就点 Add 加）
   - `Download Function` 勾 **Erase Sectors**（**不要**勾 Erase Full Chip）
   - 勾上 `Program`、`Verify`、`Reset and Run`
5. 两个工程（`boot.uvprojx` 和 `v41_boot.uvprojx`）都要确认一遍

> 第 4 步的 `Erase Sectors` 是这次 OTA 的关键：
> 勾了 `Erase Full Chip`，每次烧 App 都会把前面的 Bootloader 一起擦掉，
> 表现就是"烧完没反应"或者 `NO APP FOUND`。

---

## 十、已知限制（写清楚，免得以后踩）

1. **不支持断点续传**：下载中断就从头再来（48KB 也就 30 秒，不值得做）
2. **不支持回滚**：装上新固件就回不去了，只能再下一次旧的
3. **必须和电脑同一个 WiFi**：走的是局域网 HTTP，没做公网（要做也行，把 `OTA_SERVER_IP` 改成公网域名，但家里的路由器要做端口映射）
4. **Bootloader 占 16KB 而不是 8KB**：因为要带 HAL + OLED 驱动 + 字体才能显示进度，8KB 装不下
5. **App 上限 48KB**：超了链接器会直接报错（`code exceeds region`），不会悄悄跑到 Bootloader 身上

---

## 十一、文件清单（改了什么）

| 文件 | 说明 |
|---|---|
| `shared/ota_layout.h` | 新增。分区表 + 控制块结构，Bootloader 和 App 共用 |
| `Core/Src/system_stm32f1xx.c` | 改 `VECT_TAB_OFFSET` = `0x4000` |
| `Core/Src/ota.c` / `Core/Inc/ota.h` | 新增。App 侧下载客户端（状态机） |
| `Core/Src/esp8266_mqtt.c` | 新增裸字节收发接口 + 强制重连 |
| `Core/Inc/esp8266_config.h` | 新增 `OTA_SERVER_IP` / `PORT` / `PATH` |
| `Core/Src/history.c` | OTA 期间暂停写 Flash（避免和下载抢 SPI） |
| `Core/Src/main.c` | 第 9 页 OTA 界面；K2 触发；ESP 任务下载期间交给 `Ota_Poll` |
| `bootloader/` | 新增。独立工程，12.5KB |
| `ota_server/ota_server.js` | 新增。hex→bin + CRC32 + HTTP 服务 |
| `MDK-ARM/v41_boot.uvprojx` | IROM 改 `0x8004000/0xC000`；加 ota.c 和 shared 包含路径 |
