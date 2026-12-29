# 基于 BK7258 的多功能调试器

本项目面向基于 BK7258 的多功能调试器硬件，计划整合串口调测、SWD 调试、CAN 通讯、存储、显示与电源监测等功能。

原理图：[`doc/SCH_SCH_1-ALL_2026-12-13.svg`](doc/SCH_SCH_1-ALL_2026-12-13.svg)（V1.0，2026-12-09）

## 当前状态

当前仓库已包含基础电源控制、UART2 调试命令、CMSIS-DAP HID/SWD/SWO 探针、CAN 收发命令、AT24C64 EEPROM 和 ST7789 屏幕/五向按键 USB 路由菜单；其他板载外设仍待开发：

- 开机按键连续按住 2 秒后，AP 核通过 P35/GPIO35 拉高 `PWR_EN` 保持系统供电；未达到时限则不拉高保持信号，硬件电源链路自然关断。
- 原理图中的 SW2 按下时将 `SYS_VIN` 接到 DC-DC 的 `EN`，先启动系统；同时经 Q3 拉低 `KEY_IN`。BK7258 检测到长按后，通过 D2 将 P35/GPIO35 的高电平送到 DC-DC `EN`，接管电源保持。
- P39/GPIO39 用作低电平有效的 `KEY_IN` 输入，R4 将其上拉，Q3 在 SW2 按下时将其拉低。
- 运行时按键连续按住 2 秒，AP 核释放 `PWR_EN` 并停止运行；用户松开 SW2 后，DC-DC `EN` 失去按键和保持信号，系统断电。
- 上电保持后需先松开本次开机按键，随后才启用运行期长按关机检测，避免一次长按被当成两次操作。
- AP 核完成电源保持后初始化系统，并通过 UART 输出 `READY: BK7258 debugger ready`。
- CP 核初始化并注册 CP 用户入口。
- CP 启动时打开 APP 的 CP1 电源模块。
- UART0/CH340 用作升级与系统 CLI 调试控制台；UART2 外部调试串口默认配置为 115200 8N1，并提供命令用于调整波特率、发送和读取十六进制数据。
- SWD 探针使用 P8/SWDIO、P9/SWCLK、P0/nRESET 和 P1/SWO；USB Device HID 提供 CMSIS-DAP v1 基础 SWD 命令和 UART 模式 SWO 采集，SWO 接收仅在内部使用 UART1，不作为外部串口。
- 电池监测使用 BAT_AD（P28/ADC4）经 47K/100K 分压采样；板温监测使用 TEMP（P22/ADC5）与 10K NTC（B=3950）分压；后台每 2 秒更新，屏幕状态行和 CLI 可读取。电池百分比为按电压估算的值。
- AT24C64 EEPROM 使用 I2C1（P42/SCL、P43/SDA），7 位地址为 `0x50`，容量 8 KB；UART0/CH340 CLI 提供信息查询、按地址读取和写入命令。
- ST7789 屏幕按 240×320 竖屏驱动；FPC 信号为 P2/SCL、P4/SDA、P3/DC、P7/CS、P5/RST、P6/BL。五向按键 K1–K5 为低电平有效，分别映射到 P30、P31、P27、P50、P48。
- CAN 控制器使用 P44/CAN_TX、P45/CAN_RX 和 P46/CAN_STBY，默认 1 Mbps；BK7258 USB Device 侧提供 CDC ACM 虚拟串口，用于设置速率、发送标准 CAN 2.0 数据帧和读取接收帧。
- 屏幕菜单使用 K5/K3 或 K4/K1 选择 USB 路径，K2 应用选择：BK7258 原生 USB（CMSIS-DAP HID + CAN CDC）或 CH340（UART0 下载/CLI）。两条路径由 P13 控制并互斥。
- 显示屏使用 P2/SCL、P3/DC、P4/SDA、P5/RST、P6/BL、P7/CS；TF 卡硬件使用 P14–P19 的 SDIO 信号（SD_CLK/SD_CMD/SD_D0–D3），两组引脚在原理图上没有复用。TF 卡尚未在固件中启用。屏幕引脚不与 UART2（P40/P41）、EEPROM I2C1（P42/P43）或 CAN（P44-P46）冲突。
- 已配置 BK7258 双核分区、外设 GPIO 和 8 MB PSRAM。
- 已通过 `make bk7258` 完成完整固件打包。

TF 卡、音频和电池充电状态检测等功能仍待固件开发；TF 卡硬件使用 P14–P19 的 SDIO 信号，与显示屏引脚分开。屏幕初始化、按键扫描和 USB 路由选择已加入固件并通过完整编译；CMSIS-DAP HID + CAN CDC USB 枚举、USB 路由切换、SWD 目标连接及 Keil MDK 的擦除/编程/校验已在 STM32F407VET6 上验证。ST7789 显示效果、SWO 采集、EEPROM 实际读写、CAN 总线实际收发、按键开关机、UART2 实际收发以及电池/温度实际读数校准仍需上板验证。USB 描述符使用 ARM CMSIS-DAP 标识（VID `0x0D28`、PID `0x0204`、序列号 `D000-0001`），更换产品 VID/PID 时需同步更新 `ap/dap_usb.c` 与 `ap/cmsis_dap.c` 中的字符串。

## 产品定位

这是一款面向嵌入式开发和现场调试场景的多功能调试器。目标硬件使用 `LC-OPEN-BK7258-MOD` 模组，具备将控制、通信、存储和人机交互集中在一台设备中的硬件基础。

已预留的主要产品能力包括：

- MCU 串口调试与日志查看
- SWD/SWO 在线调试接口
- UART、CAN 总线通讯
- TF 卡存储和配置保存
- TFT 屏幕显示与按键交互
- EEPROM 参数存储
- 单片机供电控制、电池供电与电池电压检测
- 麦克风、扬声器和音频播放能力

以上能力需依据后续固件开发状态逐步启用。

## 目录结构

```text
.
├── ap/                         # AP 核应用和配置
│   ├── ap_main.c
│   ├── screen.c                 # ST7789 屏幕与五向按键菜单
│   └── config/bk7258_ap/
├── cp/                         # CP 核应用和配置
│   ├── cp_main.c
│   └── config/bk7258/
├── doc/                        # 原理图
├── partitions/bk7258/          # Flash 分区和 RAM/PSRAM 区域
├── CMakeLists.txt
├── Makefile
└── pj_config.mk
```

## 硬件参考

下表仅描述原理图上的硬件网络，不表示这些功能已在固件中实现。

主控为 `LC-OPEN-BK7258-MOD` 模组。板载及接口网络包括：

| 功能 | 原理图网络/器件 | 说明 |
|---|---|---|
| 主控供电 | `3V3`、`VCC`、`GND` | 模组和板载逻辑供电 |
| USB | `USB_DP`、`USB_DN`、USB Type-C、`USB_S` | P13 在 BK7258 原生 USB 与 CH340 之间切换，共用 USB-C 数据线 |
| 串口下载/调试 | `UART0_TX`、`UART0_RX`、CH340X | GPIO10 为 UART0_RX，GPIO11 为 UART0_TX |
| 外部调试串口 | `UART2_TX`、`UART2_RX` | UART2 接到 P41/TX、P40/RX；可通过 UART0/CH340 的系统 CLI 控制 |
| SWD 调试 | `T_SWCLK`/P9、`T_SWDIO`/P8、`T_RST`/P0、`T_SWO`/P1 | BK7258 作为外部 MCU 探针；BK7258 自身调试口 MCLK/MDIO 不同于此接口 |
| 复位 | `RST`、`MRST` | 模组复位网络 |
| 显示屏 | ST7789、FPC1、`TFT_*` | 240×320 SPI；P2/SCL、P4/SDA、P3/DC、P7/CS、P5/RST、P6/BL |
| TF 卡 | `SD_CLK`、`SD_CMD`、`SD_D0` 到 `SD_D3`、`SD_CD` | 1-bit/4-bit SDIO 接口及卡检测 |
| I2C/EEPROM | `I2C1_SCL`、`I2C1_SDA`、AT24C64 | GPIO42/43 分别为 SCL/SDA，EEPROM 地址为 `0x50` |
| CAN | `CAN_TX`、`CAN_RX`、`CAN_STBY`、`CANH`、`CANL` | XL65HVD231DR 收发器 |
| 电池 | `VBAT`、`BAT_AD`、`VBAT` 供电接插件 | 电池充电与电池电压检测 |
| 温度检测 | `TEMP` | 外部热敏网络 |
| 音频 | 麦克风、扬声器、`AULN`、`AULP`、`SPKP`、`SPK_CTL` | 模拟音频与功放控制 |
| 电源控制 | `PWR_EN`、`PWRGD`、`EN`、`SYS_VIN` | 系统升压、使能与供电状态 |
| 存储与按键 | AT24C64、五向开关 `K1` 至 `K5`、`KEY_IN` | EEPROM、屏幕菜单按键和电源按键输入 |

完整软件 GPIO 映射以 [AP GPIO 配置](ap/config/bk7258_ap/usr_gpio_cfg.h) 和 [CP GPIO 配置](cp/config/bk7258/usr_gpio_cfg.h) 为准。

## 已配置的关键 GPIO

| GPIO | AP 功能 | CP 功能 |
|---|---|---|
| P0 | SWD 目标 nRESET | 未配置 |
| P1 | SWO 输入（采集时由内部 UART1_RX 接收） | 未配置 |
| P8 | SWDIO | 未配置 |
| P9 | SWCLK | 未配置 |
| P10/P11 | UART0 RXD/TXD | UART0 RXD/TXD |
| P2/P3/P4 | TFT SCL/DC/SDA（屏幕初始化时由 SPI1/GPIO 使用） | 未配置 |
| P5/P6/P7 | TFT RST/BL/CS | 屏幕运行时配置为 GPIO |
| P13 | USB 数据开关 `USB_S`（硬件下拉默认低=CH340/UART0；固件启动时保持 CH340 路由，同时初始化 BK7258 USB Device 协议栈；由屏幕菜单手动切到 BK7258 原生 USB/CAN CDC 时置高） | 未配置 |
| P27/P30/P31/P48/P50 | 五向按键 K3/K1/K2/K5/K4（低电平有效） | 未配置 |
| P42/P43 | I2C1 SCL/SDA（AT24C64 EEPROM） | I2C1 SCL/SDA |
| P40/P41 | UART2 RXD/TXD | UART2 RXD/TXD |
| P44/P45/P46 | CAN TX/RX/STBY | 未配置 |
| P22 | TEMP 热敏电阻（ADC5，默认映射为 ADC5） | ADC5（默认映射；不再占用 QSPI0_CLK） |
| P23-P27 | 未配置 | QSPI0 CSN/IO0-IO3（默认映射；P22 已用于 TEMP，外部 QSPI0 Flash 不可用） |
| P28 | BAT_AD 电池电压（ADC4，默认映射为 ADC4） | ADC4（默认映射） |

屏幕运行时会将 TFT 和按键引脚切换为 GPIO。更完整的默认外设映射见两个 `usr_gpio_cfg.h` 文件。

### UART2 调试命令

UART0/CH340 的系统 shell 运行在 CP 核；AP 核命令需要加 `ap_cmd` 前缀，`ap_cmd` 会把该行后续内容转发到 AP 执行：

```text
ap_cmd target_uart status
ap_cmd target_uart baud 9600
ap_cmd target_uart send 48656C6C6F0D0A
ap_cmd target_uart read 1000
```

`send` 接收无空格的十六进制字节串（最多 48 字节）；`read` 等待指定毫秒数（默认 1000，最大 60000），并以十六进制输出最多 32 字节。UART2 的 TX/RX 接到扩展排针 U6，默认 115200 8N1。

### AT24C64 EEPROM 命令

通过 UART0/CH340 的系统 CLI（AP 核命令需要 `ap_cmd` 前缀），可查询 EEPROM 信息、读取或写入数据：

```text
ap_cmd eeprom info
ap_cmd eeprom read 0x0000 16
ap_cmd eeprom write 0x0000 01020304
```

地址范围为 `0x0000`–`0x1FFF`；单次读写最多 64 字节。写入按 32 字节页边界拆分，并等待 EEPROM 写周期完成。

### 电池与温度监测

通过 UART0/CH340 系统 CLI（AP 核命令需要 `ap_cmd` 前缀）可查询后台监测结果：

```text
ap_cmd battery status
ap_cmd battery voltage
ap_cmd battery temp
ap_cmd temp
```

`battery status` 同时输出电池电压、估算电量、板温和两路 ADC 引脚电压；`battery voltage` 只输出电池信息，`battery temp` 或 `temp` 只输出板温。电池电量百分比由单体锂离子电池电压表估算，NTC 温度按 10K、B=3950、3.3V 分压网络换算，实际读数需上板校准。在 CAN CDC 串口中运行 AP 命令不需要 `ap_cmd` 前缀，可直接输入 `battery` 或 `temp`。

### USB CDC CAN 调试命令

当 P13 选择 BK7258 USB Device 路径时，主机可同时使用 CMSIS-DAP HID 和 CAN CDC ACM 虚拟串口。在 CDC 串口中逐行发送：

```text
can status
can bitrate 500k
can send 0x123 11223344
can read 1000
```

发送命令使用标准 11 位 ID（十进制，或 `0x` 前缀十六进制），数据为无空格十六进制（最多 8 字节）；用 `-` 发送零长度帧。接收命令读取一帧，超时范围为 1–60000 ms。CAN 速率可设为 125k、250k、500k、800k 或 1m；目标总线节点必须配置为相同速率。

同一 CDC 串口还提供 CMSIS-DAP 诊断命令 `dap stat` 和 `dap hist`，分别输出 DAP 命令/SWD ACK 统计和最近命令历史，用于排查探针连接问题；也可用 `battery` 和 `temp` 查询电池与板温。

UART0/CH340 与 CAN CDC 是同一 USB-C 接口的两种互斥路由，不能同时通过该接口使用；选择 CH340 路径时，BK7258 原生 USB 上的 CAN CDC/HID 不可用。UART2 位于独立的外部串口，不由 P13 切换。

### ST7789 屏幕与五向按键

上电默认使用 CH340 UART0，便于下载和查看启动日志；固件启动时已初始化 BK7258 USB Device 协议栈，但 P13 保持低电平，BK7258 的 D+/D- 与 USB-C 断开。屏幕启动后显示 USB 路径选择菜单，底部状态行显示电池电压和板温；按键实测方向为 K5（上）、K3（下）、K4（左）、K1（右），K2 确认并切换 P13：`BK USB + CAN` 使用 CMSIS-DAP HID 与 CAN CDC；`CH340 UART0` 使用 UART0 下载/CLI。将 P13 切到高电平后，BK7258 的 D+/D- 接入 USB-C，主机应重新枚举出 CMSIS-DAP 与 CAN CDC。面板按 240×320 竖屏配置，实际屏幕方向与显示效果需上板确认。

## 构建环境

工程使用 AVDK SMP SDK，默认 Makefile 通过相对路径加载：

```text
../../opensource/bk_avdk_smp
```

从当前工程目录解析后，即为：

```text
/home/keiskuo/opensource/bk_avdk_smp
```

构建前确认 SDK 位于该路径，或按实际机器位置修改顶层 [Makefile](Makefile) 中的 `SDK_DIR`。

## 编译与固件

构建 BK7258 双核固件：

```bash
make bk7258
```

清理构建产物：

```bash
make clean
```

成功构建后，主要产物位于：

```text
build/bk7258/Debuger/package/all-app.bin
build/bk7258/Debuger/package/app_pack.rbl
build/bk7258/Debuger/package/all_final_qspi_dl.bin
```

其中 `all-app.bin` 为完整应用镜像，`app_pack.rbl` 为 OTA 镜像，`all_final_qspi_dl.bin` 为打包下载镜像。

## 分区

Flash 分区定义位于 [`partitions/bk7258/auto_partitions.csv`](partitions/bk7258/auto_partitions.csv)，RAM/PSRAM 布局位于 [`partitions/bk7258/ram_regions.csv`](partitions/bk7258/ram_regions.csv)。

- CP 应用：1360 KB
- AP 应用：1156 KB
- OTA 区：1428 KB
- EasyFlash：8 KB
- PSRAM：配置为 8 MB

## 烧录后验证

1. 烧录生成的完整镜像。
2. 将串口连接到 UART0（P10 RXD、P11 TXD）。
3. 复位板卡。
4. 应能看到：

```text
READY: BK7258 debugger ready
```

5. 上电默认走 CH340 路径（UART0 日志/下载）。在屏幕菜单用 K5/K3（或 K4/K1）选中 `BK USB + CAN` 并按 K2 应用后，P13 置高，BK7258 的 D+/D- 接入 USB-C，主机应重新枚举出 CMSIS-DAP 复合设备：

```text
$ lsusb | grep 0d28
Bus 001 Device 003: ID 0d28:0204 ... DAPLINK CMSIS-DAP
```

6. 用 Keil MDK、`pyocd list` 或 OpenOCD（`interface/cmsis-dap.cfg`）应能识别到该 DAP 探针，并能通过 SWD 连接目标芯片；Keil 的已验证配置见下文。CAN 调试则使用同设备枚举出的 CDC ACM 串口（`/dev/ttyACM*`）。
7. 在屏幕菜单再次切回 `CH340 UART0` 并按 K2 后，P13 拉低，主机重新枚举为 CH340 串口；再次切回 `BK USB + CAN` 后 CMSIS-DAP 与 CAN CDC 应重新出现。

### Keil MDK SWD 下载

已验证 Keil MDK 5.37 通过该 CMSIS-DAP 探针对 STM32F407VET6 进行擦除、编程和校验。`Options for Target → Debug → Settings` 中推荐设置：

- `Port`: `SW`
- `Max Clock`: `100kHz`
- `Connect`: `Normal`
- `Reset`: `HW RESET`
- 勾选 `Reset after Connect`

目标板需连接 `SWDIO`、`SWCLK`、`GND` 和 `NRST`，并与 BK7258 共地。使用 `Reset: HW RESET` 可避免目标应用运行后第二次下载出现 `Flash Timeout`；仅使用 `SYSRESETREQ` 时可能出现该问题。当前固件未实现无物理 NRST 的虚拟 nRESET，因此不接 NRST 时连续下载不能保证成功。
