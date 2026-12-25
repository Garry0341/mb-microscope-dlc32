> 当前版本使用 ESP32-S3 + ADXL345。请先阅读 [当前上机说明](START.zh-CN.md)。下面仅为早期 Pico 采集器的历史记录。

# MB 显微镜 · 测振与输入整形

本工程的目标是减少同一倍率下，显微镜从发出移动命令到画面稳定的总时间。控制器是 MKS DLC32 V2.2、ESP32 8 MB，使用已移植 TS35-R 的 FluidNC v4.1.1。当前升级包仅包含应用镜像，地址 0x10000，适用现有显微镜分区和 LittleFS 配置。旧空板固件另存。当前版本只完成本地构建与离线验证。

## 实机准备

- 本次没有改变电机电流、方向、引脚、步距或上限。现有空板配置缺限位，XY 100 步/mm、600 mm/min、50 mm/s² 和 Z 轴配置均须核实。切勿把仿真速度直接写回。
- 横梁重约 0.6–1 kg，滑块约 0.3–0.4 kg。移动质量不能单独确定共振频率，皮带、支承和镜头位置也会影响。X 和 Y 分开采，记录镜头、焦距位置、皮带状态、载荷和传感器位置。
- 独立测振器用 Raspberry Pi Pico RP2040（MicroPython）和 3.3 V 四线 SPI ADXL345 模块。Pico 只接电脑 USB，和主板之间无电连接。请按所购模块的供电和引脚标注核对。下表为 Pico 的 GP 编号。

| Pico | ADXL345 |
|---|---|
| 3V3 OUT、GND | 对应 3.3 V 供电与地 |
| GP10 | SCLK / SCL |
| GP11 | SDI / SDA |
| GP8 | SDO |
| GP9 | CS |

将加速度计刚性固定在随动的物镜座附近，线缆留出活动量并固定。Pico 固定在机架外。额外测一组横梁端或样品台的数据有助于区分局部振动和整机运动。保持工作时的机械约束与负载，移开标本，留足物镜间隙。切勿敲击镜头或载玻片。

## 采集和选型

在本目录使用 Python 3.11。仅采集 Pico 时需要 mpremote。命令里的 COM_PORT 替换为测振器端口，不要选 DLC32。脚本只在 Pico 上临时运行，采集期间不向主板发送指令。

```powershell
python -m pip install numpy mpremote
python capture.py --pico COM_PORT X-center.csv
python capture.py --pico COM_PORT Y-center.csv
python calibrate.py --x X-center.csv --y Y-center.csv --out profile.json
```

每次提示开始后，沿所选轴轻敲金属支架产生几次间隔足够的短促激励，让每次振动自然衰减。也可用已验证的外部激振装置。采集 9600 个三轴样本，标称 1600 Hz，按首尾时刻估算实际采样率，整批读完再通过 USB 输出。传感器 ID 错误、FIFO 满、饱和或采样不足应重采。建议另存静止底噪，对照排除风扇、电源和桌面固定频率。轻敲法用于初筛，仍需在真实移动中对比验证。这套工具没有自动驱动载台扫频。

实际选型优先使用左中右多个位置的数据。可多次运行 capture.py 改文件名。也可直接输入 Klipper 格式的无标题或 # 注释原始 CSV，依次为秒、ax、ay、az，三轴相同量纲。每段至少 3 秒、800 Hz。按运动方向分组，不要求传感器轴恰好对齐运动轴。

```powershell
python calibrate.py --x X-left.csv X-center.csv X-right.csv --y Y-left.csv Y-center.csv Y-right.csv --out profile.json
```

工具用 Klipper 的 Welch 频谱与候选评分，比较 ZV、MZV、ZVD、EI、2HUMP_EI、3HUMP_EI。按多个位置的最差结果选型。设计阻尼比 0.1，试算 0.03、0.075、0.1、0.15，评分参考拐角速度 5 mm/s。对 25 Hz 以下主峰扩展搜索。最高峰须在 10–150 Hz，功率超过分析频带中位数的 12 倍，候选振动评分不超过 0.25。这些是软件筛选条件，无法判定一个尖峰是否属于机架。频率和阻尼在仿真里均为假设。输出的 klipper_vibrs 和 smoothing 为选型指标，不能当成物镜实测位移或安全加速度。

## 启用与回退

1. 没有保存配置时默认关闭。标定前在主板空闲状态通过串口查询 `$IS`，保存原返回值。用 `$IS=OFF` 恢复原运动路径。
2. 校核实测峰值、方向和多位置重复性后，在主板空闲时发送 profile.json 的 command 一整行。再次查询 `$IS` 比较返回，重启后复核。参数存放在主板 NVS，可拔掉测振器和电脑。不提供预置示例参数，避免将模拟值写入机器。
3. `$IS=V1,...` 是 X、Y 两组连续整数。每组依次为抽头数和若干延迟、权重对，延迟单位 40 μs，权重之和必须是 32768。主板对齐两个轴的时间重心，Z 只施加共同延迟，不做振动整形。时间窗最大 2047 格，约 81.88 ms。系列指令共用同一延迟队列。原梯形规划保留，启用时按 4 ms 目标分段，25 kHz 整数运算，步频上限每轴 25000 步/s。低速分段按 FluidNC 最小步数延长。
4. 归零、探针、系统移动走原路径。普通停止等整形尾段结束。急停停止生成新脉冲并在重置时清队列。硬件 FIFO 残留和停止时延需用逻辑分析仪核实。触屏急停无法替代硬件断能。
5. 首次接板先空载复验急停、释放、上下单步、暂停续走和重启参数。用逻辑分析仪核对 STEP/DIR 时序、脉冲数和 I2S 满载抖动，再接电机逐级测试。开环位置回报无法检测机械丢步。高速验收前核实限位、方向、行程与电流。

## 实机评价与静音

交替开关整形，在相同工况反复定位。固定标尺、倍率、曝光和帧率，用图像配准比较到位后偏移量、返回原点误差及首次持续稳定时间，报告中位数和第 95 百分位。稳定阈值按目标像素精度与静止噪声确定，时间从下发命令开始计。配合加速度计对比余振。若加速后总等待更长、反向偏差变大或出现丢步，回退速度和加速度。换镜头、重新张紧皮带或改变运动质量后重测。

按前文 TMC2209 处理。现用 stepstick 配置只输出 STEP/DIR。确认实际型号、PDN_UART 通路、地址、采样电阻、额定电流及模块 SPREAD 电平后，才考虑使用原生 tmc_2209 配置。新增 interpolate 控制 256 微步插值，tpwmthrs 是芯片原始 20 位阈值，0 保持原模式。使用可读 UART 和 stallguard_debug 时，日志增加 TSTEP 和 stealth。先分别评估低速 StealthChop 和高速 SpreadCycle。确有收益时才在 StealthChop 运行模式下设置切换点，参考目标速度下实测的 TSTEP，检查切换有无顿挫。回零期间不使用该阈值。未写 OTP。噪声需用固定位置的麦克风在相同速度下比较，余振结果不等于声压降幅。

## 本地复现

在源码包 tools/scope 下，用有 NumPy 的 Python 和 C++17 编译器运行。模拟输入无须硬件。Windows 使用 x64 Native Tools 命令行，保持 assert 启用。

```text
cl /std:c++17 /EHsc /O2 /D_CRT_SECURE_NO_WARNINGS replay.cpp
cl /std:c++17 /EHsc /O2 /D_CRT_SECURE_NO_WARNINGS /I../../FluidNC/extras/Scope stepper_test.cpp
python test_sensor.py
python validate.py replay.exe stepper_test.exe results
```

replay 复用固件定点核，测试 2000 个随机运动及非法参数。stepper_test 直接编译 Stepper.cpp，用模拟的规划块、计时器和引脚运行梯形分段及脉冲回调。仿真比较包含 4 ms 分段和输出时钟变化在内的整条启用路径与原始路径。结果仅反映二阶模型，未覆盖 ESP32 中断负载、驱动和真实结构。

## 上游与资料

- klipper 子目录是 [Klipper 9ef7a5b](https://github.com/Klipper3d/klipper/tree/9ef7a5b018ce7e5c35ea1a5f25ffe332d9bf9247/klippy) 的原版 mathutil.py、queuelogger.py、extras/shaper_calibrate.py、extras/shaper_defs.py 和 COPYING，遵循 GPLv3。
- [Klipper 测振](https://www.klipper3d.org/Measuring_Resonances.html) · [RP2040 SPI](https://docs.micropython.org/en/latest/rp2/quickref.html) · [ADXL345](https://www.analog.com/media/en/technical-documentation/data-sheets/adxl345.pdf) · [TMC2209](https://www.analog.com/media/en/technical-documentation/data-sheets/TMC2209_Datasheet_rev1.09.pdf)
