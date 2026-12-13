# 基于 BK7258 的多功能调试器

本项目是基于 Beken BK7258 双核平台的最小启动工程，目标硬件为 `LC-OPEN-BK7258-MOD` 模组。当前工程仅完成双核初始化和串口启动日志，不包含调试器业务功能。

原理图：[`doc/SCH_SCH_1-ALL_2026-12-13.svg`](doc/SCH_SCH_1-ALL_2026-12-13.svg)（V1.0，2026-12-09）

## 当前状态

- AP 核调用 `bk_init()`，启动后通过 UART 输出 `READY: Hello Practical PI BK7258`。
- CP 核调用 `bk_init()`，并将 `user_app_main()` 注册为 CP 用户入口。
- CP 启动时打开 APP 的 CP1 电源模块。
- 已配置 BK7258 双核分区、40-pin 模组 GPIO 和 8 MB PSRAM。
- 已通过 `make bk7258` 完成完整固件打包。

## 目录结构

```text
.
├── ap/                         # AP 核应用和配置
│   ├── ap_main.c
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

## 已确认的硬件网络

原理图主控为单片 LC-OPEN-BK7258-MOD 模组。板载及接口网络包括：

| 功能 | 原理图网络/器件 | 说明 |
|---|---|---|
| 主控供电 | `3V3`、`VCC`、`GND` | 模组和板载逻辑供电 |
| USB | `USB_DP`、`USB_DN`、USB Type-C | USB 2.0 与数据切换 |
| 串口下载/调试 | `UART0_TX`、`UART0_RX`、CH340X | GPIO10 为 UART0_RX，GPIO11 为 UART0_TX |
| 外部调试串口 | `UART2_TX`、`UART2_RX` | 原理图预留接插件 |
| SWD/JTAG 调试 | `T_SWCLK`、`T_SWDIO`、`T_RST`、`T_SWO` | 调试接口 |
| 复位 | `RST`、`MRST` | 模组复位网络 |
| 显示屏 | `TFT_*`、FPC | 包含 DC、SCL、CS、RST、SDA、BL 等信号 |
| TF 卡 | `SD_CLK`、`SD_CMD`、`SD_D0` 到 `SD_D3`、`SD_CD` | 1-bit/4-bit SDIO 接口及卡检测 |
| I2C | `I2C1_SCL`、`I2C1_SDA` | GPIO0 为 SCL，GPIO1 为 SDA |
| CAN | `CAN_TX`、`CAN_RX`、`CAN_STBY`、`CANH`、`CANL` | XL65HVD231DR 收发器 |
| 电池 | `VBAT`、`BAT_AD`、`VBAT` 供电接插件 | 电池充电与电池电压检测 |
| 温度检测 | `TEMP` | 外部热敏网络 |
| 音频 | 麦克风、扬声器、`AULN`、`AULP`、`SPKP`、`SPK_CTL` | 模拟音频与功放控制 |
| 电源控制 | `PWR_EN`、`PWRGD`、`EN`、`SYS_VIN` | 系统升压、使能与供电状态 |
| 存储与按键 | AT24C64、按键 `K1` 至 `K5`、`KEY_IN` | EEPROM、独立按键和按键输入 |

以上为原理图现状。软件 GPIO 完整映射仍以 [AP GPIO 配置](ap/config/bk7258_ap/usr_gpio_cfg.h) 和 [CP GPIO 配置](cp/config/bk7258/usr_gpio_cfg.h) 为准。

## 已配置的关键 GPIO

| GPIO | AP 功能 | CP 功能 |
|---|---|---|
| P0 | I2C1 SCL | UART1 TXD |
| P1 | I2C1 SDA | UART1 RXD |
| P2/P3/P4 | SDIO 主机 CLK/CMD/DATA0 | 未配置 |
| P10/P11 | UART0 RXD/TXD | UART0 RXD/TXD |
| P14-P26 等 | LCD 显示控制和数据 | 未配置 |
| P22-P27 | 未配置 | QSPI0 时钟、片选和数据线 |

更完整的外设映射见两个 `usr_gpio_cfg.h` 文件。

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
READY: Hello Practical PI BK7258
```
