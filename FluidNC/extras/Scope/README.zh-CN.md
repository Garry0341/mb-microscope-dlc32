# 显微镜触屏固件

这个移植基于 FluidNC v4.1.1，目标板是 MKS DLC32 V2.2，触屏是 TS35-R V2.0。当前配置用于只接 USB 和触屏的空板。

## 构建

- 使用 PlatformIO 运行 `pio run -e microscope_dlc32`。
- 使用 `pio run -e microscope_dlc32 -t buildfs` 生成 LittleFS 镜像，其中含 `dlc32-microscope.yaml`。
- ESP32 Flash 为 8 MB。固件在 `0x10000`，LittleFS 在 `0x610000`，分区表见 `microscope_8mb.csv`。
- Windows 下若 Xtensa 工具链无法从含中文的路径启动，将源码目录和 PlatformIO 工具目录放到纯 ASCII 路径或临时映射的盘符。

## IO 核对

| 功能 | V2.2 空板移植采用的映射 | 极性与验证边界 |
| --- | --- | --- |
| 74HC595 串行输出 | BCK GPIO16、WS GPIO17、DATA GPIO21 | 沿用公开 DLC32 资料中的信号组，插槽端仍待量测 |
| 共用电机使能 | Q0 / I2SO.0 | TMC2209 ENN 低有效，FluidNC 的 `shared_stepper_disable_pin` 是禁用信号，逻辑 true 输出高电平。应用初始化写入释放状态 |
| STEP 和 DIR | X Q1/Q2、Y Q5/Q6、Z Q3/Q4 | TMC2209 默认接受 STEP 上升沿。正向和反向需按接线与机械坐标验证 |
| XYZ 限位 | V2.1 参考值 GPIO36/35/34 | V2.1 原理图在开路时外部上拉。V2.2 针脚和开关极性均待量测，当前未配置限位、回零或软限位 |
| TS35-R 屏与触摸 | SCK GPIO18、MISO GPIO19、MOSI GPIO23、LCD CS GPIO25、DC GPIO33、RESET GPIO27、TOUCH CS GPIO26 | 按厂商 TS35-R 驱动的 ST7796 和 ADS7843 配置，片选和复位均低有效 |
| 背光 | GPIO5 | 默认按原厂公开代码的低有效分支。若实际主板为高有效，目标环境可定义 `SCOPE_BACKLIGHT_HIGH` |
| 蜂鸣器 | Q7 / I2SO.7 | TS35-R 原理图为高电平驱动，低电平静音。面板的触摸提示音可关闭 |
| 照明 PWM | 预留 `user_outputs.analog0_pin` | GPIO32 仅为 V2.1 参考值。当前 `NO_PIN`，实测确认后再配置，串口接口为 `M68 E0 Q0…100` |

- 开机和主动释放后，面板与串口均须先锁定电机再下发运动指令。串口锁定和释放分别为 `$ME` 和 `$MD`，报警解锁使用 `$X`。
- XY 拖动从工具头附近开始。松手时，有效归零且控制器空闲才提交一次绝对点动。四周的房子图标分别执行 X 或 Y 归零。
- Z 滑条用于显示位置，触摸滑条不发送运动指令。电机锁定且控制器空闲时，上下箭头按设置值各点动一步，绝对坐标输入需要 Z 归零。接电机后需确认 Z− 与实际下移方向一致。
- 照明滑条可预设百分比。PWM 未配置时界面显示「未配置」。
- 机台点动前需实测每毫米步数、方向、Z 行程和限位。当前 XY 150 mm，Z 10 mm 和 100 步/mm 是空板配置值。实机配置应按机械测量更新。
- 当前 Wi-Fi 是 FluidNC 自带通信模块。显微镜视频、局域网显微镜 API、视觉板 Wi-Fi 和蓝牙设置尚未接入实机。

## COM23 空板验收

- 串口以 115200 波特率通信。下发 `G90 G21 G1 X0.20 Y0.10 Z0.05 F60` 后，固件回报 `MPos:0.200,0.100,0.050`。
- 电机释放后，点动和串口移动指令均被拒绝。此读数来自控制器的位置计数。没有接入电机、限位和照明负载。
- 用户实测显示、触摸和普通提示音正常。最终版本按下急停时响一声并进入报警页，串口回报 `Alarm`。

资料见 [V2.1 原厂原理图](https://github.com/makerbase-mks/MKS-DLC32/blob/main/MKS-DLC32-main/hardware/MKS%20DLC32%20V2.1_003/MKS%20DLC32%20V2.1_003%20SCH.pdf)、[V2.2 硬件资料讨论](https://github.com/makerbase-mks/MKS-DLC32/issues/600)、[TS35-R V2.0 原理图](https://github.com/Macrobase-tech/MKS-DLC32/blob/main/MKS%20TS35-R%20V2.0_002%20SCH.pdf) 和 [TMC2209 数据手册](https://www.analog.com/media/en/technical-documentation/data-sheets/TMC2209_Datasheet_rev1.09.pdf)。
