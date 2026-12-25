# MB 架构倒置电动显微镜控制系统（MKS DLC32 V2.2 定制版 FluidNC）

> **一句话看懂它是干嘛的**：这是一个基于开源 CNC 固件 **FluidNC v4.1.1** 魔改的倒置电动显微镜三轴载物台控制系统。它装在 MKS DLC32 V2.2 主板上，带一块中文彩色触摸屏（TS35-R），能通过 3 根串口线让 MaixCAM 视觉模块发指令控制载物台精确定位、自动归零和调光，还附带全套 V2 3D 打印结构件 STL。

---

## 1. 核心玩法 / 它是怎么运转的

你可以把它想象成 **「一台听话的微型精密搬运天车」**：

```text
  MaixCAM / 上位机 (CellVisionPro)         操作员手指（本地屏幕）
       │  3.3V TTL (115200 8N1)                  │
       │  M115 / M114 / G28 / G1 / LIGHT         ▼
       │  ($protocol=1 ASCII 行协议)      MKS TS35-R V2.0 触摸屏
       │                                  （LVGL 浅色中文界面）
       ▼                                         │
  ┌──────────────────────────────────────────────┴──────────┐
  │   MKS DLC32 V2.2 主板（ESP32-D0WD · 8MB Flash）          │
  │   运行本仓库定制版 FluidNC 固件（microscope_8mb.csv）     │
  │   ├─ 强制安全归零顺序：Y(向上→150) → X(向左→0) → Z(向下→0)│
  │   ├─ 左下/右下 10×20mm 禁入避让区自动折线绕行             │
  │   ├─ 常闭限位断线保护 + 非阻塞 PWM 照明调光（GPIO32）     │
  │   └─ 一键急停锁存（真失能电机、关灯、清归零状态）         │
  └──────────┬──────────────────┬──────────────────┬────────┘
             ▼                  ▼                  ▼
       X 轴 (0~150mm)     Y 轴 (0~150mm)     Z 轴 (0~53mm)
       80 步/mm · 同步带   80 步/mm · 同步带   1600 步/mm · 2mm丝杆
```

---

## 2. 怎么用 / 怎么跑起来

### 硬件快速要点（详细接线与协议请必读 [`README_MICROSCOPE.md`](README_MICROSCOPE.md)）
- **驱动拨码**：TMC2209 × 3，**必须设为 `1=ON, 2=ON, 3=OFF`（16 细分）**（否则距离变成 2 倍）。
- **限位开关**：三轴常闭（NC），接 `GND` 与 `S`，**`+5V` 空着不接**（ESP32 的 `GPIO34/35/36` 不耐 5V）。
- **TTL 串口（对接 MaixCAM `/dev/ttyS1`，115200 8N1，3.3V 共地）**：
  - `MaixCAM TX (A19)` → `J2 I2C 座 SCL (GPIO4, RX)`
  - `MaixCAM RX (A18)` ← `J12 Probe 座 S (GPIO22, TX)`
  - `GND` ↔ `GND`
- **常用配置文件**：[`FluidNC/data/scope-stage-v22-ttl.yaml`](FluidNC/data/scope-stage-v22-ttl.yaml)（当前生效版本）、[`FluidNC/data/dlc32-microscope.yaml`](FluidNC/data/dlc32-microscope.yaml)。

### 日常操作与串口查询
- **触屏操作**：上电默认释放电机、关灯。点「左上归零」自动退出报警 → 锁电机 → 按 `Y → X → Z` 归零。
- **USB 串口常用参数查询**：`$SM`（查看运动参数）、`$MS`、`$IS`（当前 Input Shaper 为 `OFF`）。
- **MaixCAM TTL 握手与控制示例**：`M115`（握手）→ `G90`（绝对坐标）→ `G28`（归零）→ `G1 X.. Y.. Z.. F..`（移动）→ `M400`（等待到位）→ `LIGHT 1`（开灯）。

### 3D 打印结构件
直接打开 [`hardware/stl-v2/`](hardware/stl-v2/) 目录，里面收录了全套 **11 个显微镜 V2 结构件 STL**（含清单说明 [`hardware/stl-v2/README.md`](hardware/stl-v2/README.md)）：
`YL块.stl`、`YR块.stl`、`Y限位.stl`、`Z固定总成.stl`、`主动轴座.stl`、`前梁抱座 · M3 中拉｜19 导槽.stl`、`后吊 · 42 电机座｜110 顶调 · 贯通双肋.stl`、`左 · 基准｜打印托座 · 三立板 H25.stl`、`张紧器.stl`、`打印件 · 相机与 MaixCAM 石墨双孔固定片 R3.stl`、`滑块.stl`。

---

## 3. 文件夹大白话地图

> 本仓库是在上游 FluidNC 基础上做的定制仓库，只列与你最相关的定制和核心目录：

```text
mb-microscope-dlc32/
├── README_MICROSCOPE.md       # ⭐ 最全中文交付与交接手册（接线、实测运动参数、TTL 协议 AC 全表）
├── microscope_8mb.csv         # MKS DLC32 8MB Flash 自定义分区表（app0/app1 各 3MB + spiffs 1.94MB）
├── platformio.ini             # PlatformIO 固件编译配置
├── platformio_override.ini    # 本地覆盖配置
├── hardware/
│   └── stl-v2/                # 显微镜 V2 全套 11 个 3D 打印结构件 STL 与清单 README
├── FluidNC/
│   ├── data/                  # 机器配置文件：scope-stage-v22-ttl.yaml、dlc32-microscope.yaml、config.yaml
│   ├── src/                   # FluidNC 主固件核心源码
│   ├── esp32/                 # ESP32 硬件驱动层
│   └── extras/Scope/          # 显微镜定制扩展模块（含触屏/控制相关代码）
├── tools/                     # 上游 FluidNC 辅助与校验工具
├── fluidterm/                 # 上游附带的串口终端工具（含上游原有的 fluidterm.exe）
└── example_configs/           # 上游 FluidNC 示例配置
```

---

## 4. 版本与未入库说明

- **仓库可见性**：`PUBLIC`（公开仓库，无敏感私钥或原机整片备份）
- **定制提交记录**：
  - `77a598b`：`MB microscope DLC32 V2.2 (FluidNC v4.1.1 base + TS35-R UI + TTL v1 + handoff docs)`
  - `c938125`：`feat(hardware): 添加显微镜 V2 3D 打印结构件 STL`（11 个 STL 文件，共约 1.22 MB）
- **刻意未入库的内容**：实机刷前 8 MB Flash 原始备份（含原机信息）、临时编译目录 `.pio/` 等构建产物仅本地留存，不上传公开仓库。

---

## 5. 给未来 AI 的接手卡片

- **核心必读文档**：[`README_MICROSCOPE.md`](README_MICROSCOPE.md)（所有实机参数、GPIO 映射、TTL 协议与待联调事项都在里面）
- **关键配置文件**：[`FluidNC/data/scope-stage-v22-ttl.yaml`](FluidNC/data/scope-stage-v22-ttl.yaml)、[`microscope_8mb.csv`](microscope_8mb.csv)
- **扩展源码位置**：`FluidNC/extras/Scope/`、`FluidNC/src/`
- **硬件结构清单**：[`hardware/stl-v2/README.md`](hardware/stl-v2/README.md)
- **待收尾的实机联调项**：
  1. MaixCAM 真实物理 TTL 3 线接入 `GPIO4/GPIO22` 后跑 115200 波形与长时扫描；
  2. ADXL345 到手后标定 Input Shaper（当前为 `$IS=OFF`）。
- **绝对不能踩的坑**：
  1. **严禁把限位开关或 TTL 接到 5V**：`GPIO34/35/36` 不耐 5V，限位只接 `GND` 与 `S`。
  2. **归零顺序必须维持 `Y → X → Z`**：防止倒置结构撞机。
  3. **公开仓库注意脱敏**：切勿把本地 8 MB Flash 原始备份或带 Wi-Fi 密码的配置文件提交进此仓库。
  4. **修改 YAML 前核对 TMC2209 拨码**：若改变细分，`80 步/mm`（X/Y）和 `1600 步/mm`（Z）会同步失准。

---

> 以下保留上游 **FluidNC** 原版英文 README 内容。

---

<img src="https://github.com/bdring/FluidNC/wiki/images/logos/FluidNC.svg" width="600">

## Introduction

**FluidNC** is a CNC firmware optimized for the ESP32 controller. It is the next generation of firmware from the creators of Grbl_ESP32. It includes a web based UI and the flexibility to operate a wide variety of machine types. This includes the ability to control machines with multiple tool types such as laser plus spindle or a tool changer.  

## Firmware Architecture

- Object-Oriented hierarchical design
- Hardware abstraction for machine features like spindles, motors, and stepper drivers
- Extensible - Adding new features is much easier for the firmware as well as gcode senders.

## Machine Definition Method

There is no need to compile the firmware. You use an installation script to upload the latest release of the firmware and then create [config file](http://wiki.fluidnc.com/en/config/overview) text file that describes your machine.  That file is uploaded to the FLASH on the ESP32 using the USB/Serial port or WIFI.

You can have multiple config files stored on the ESP32. The default is config.yaml, but you can change that with [**$Config/Filename=<myOtherConfig.yaml>**](http://wiki.fluidnc.com/en/features/commands_and_settings#config_filename)

### AI Config File Helpers

Writing a config file by hand (or with the help of an AI assistant) can be error-prone given how many sections and fields FluidNC supports. The [`tools/`](tools/) directory has a formal spec, a JSON Schema, a command-line validator, and an MCP server that an AI assistant can call directly to check its own work. See [AI Config File Helpers](http://wiki.fluidnc.com/en/config/overview#ai-config-file-helpers) on the wiki for details.

## Basic Grbl Compatibility

The intent is to maintain as much Grbl compatibility as possible. It is 100% compatible with the day to day operations of running gcode with a sender, so there is no change to the Grbl gcode send/response protocol, and all Grbl gcode are supported. Most of the $ settings have been replaced with easily readable items in the config file.


## WebUI

FluidNC includes a built-in browser-based Web UI (Esp32_WebUI) so you control the machine from a PC, phone, or tablet on the same Wifi network.

## Wiki

[Check out the wiki](http://wiki.fluidnc.com) if you want the learn more about the feature or how to use it.

## Credits

The original [Grbl](https://github.com/gnea/grbl) is an awesome project by Sungeon (Sonny) Jeon. I have known him for many years and he is always very helpful. I have used Grbl on many projects.

The Wifi and WebUI is based on [this project.](https://github.com/luc-github/ESP3D-WEBUI)  

## Discussion

<img src="http://wiki.fluidnc.com/discord-logo_trans.png" width="180">

We have a Discord server for the development this project. Ask for an invite


## Donations

This project requires a lot of work and often expensive items for testing. Please consider a safe, secure and highly appreciated donation via the PayPal link below or via the GitHub sponsor link at the top of the page.

[![](https://www.paypalobjects.com/en_US/i/btn/btn_donateCC_LG.gif)](https://www.paypal.com/donate/?hosted_button_id=8DYLB6ZYYDG7Y)
