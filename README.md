# 智能救援小车 · 电控固件与通信协议

> 2027 年中国大学生工程实践与创新能力大赛 · 智能+工程创新赛道 · **智能救援**
> 队伍：北京理工大学 ｜ 模块：底层控制（电控）

本仓库收录电控侧的全部交付物：**比赛固件、与决策侧（树莓派）的串口协议、上位机参考实现**。

---

## 目录结构

```
.
├── 05_firmware_v3/              比赛固件（ESP32 / Arduino）
│   ├── 05_firmware_v3.ino
│   └── transport_config.h      选择 UART2 或经典蓝牙 SPP
├── docs/
│   └── 通信协议_电控与决策_v3.md   协议规范（给决策侧）
├── host/
│   ├── bluetooth_remote/       Linux 蓝牙遥控界面
│   └── serial_agent.py          树莓派端 Python 参考实现（含自检）
├── double___recode.ino          早期版本（保留，勿删）
└── README.md
```

---

## 硬件配置

| 项 | 型号 | 说明 |
|---|---|---|
| 主控 | ESP32-WROOM-32E（38 针） | Arduino core **2.0.17** |
| 电机驱动 | D1534C | 双路 H 桥，STBY 固定接 5V |
| 电机 | MG513XP28 | 12 V，1:28，13 线霍尔 AB 相编码器 |
| 编码器 | 与电机一体 | 四倍频后 **1456 脉冲/输出轴圈** |
| 轮径 | 65 mm | 可参数配置 |
| 电源 | 单块 3S 锂电 + 5 V UBEC | 符合"单电源"规则 |

### 接线

| 功能 | ESP32 | 备注 |
|---|---|---|
| 左电机 PWM / IN1 / IN2 | GPIO25 / 26 / 27 | |
| 右电机 PWM / IN1 / IN2 | GPIO32 / 33 / 14 | |
| 左编码器 A / B | GPIO34 / 35 | ★外部 10 kΩ 上拉到 3.3 V |
| 右编码器 A / B | GPIO36 / 39 | ★外部 10 kΩ 上拉到 3.3 V |
| 驱动 STBY | 5 V | 常使能，MCU 不控制 |
| 急停按钮 | GPIO13 → GND | 低电平触发，内部上拉 |
| 与树莓派通信 | GPIO17(TX) / GPIO16(RX) | **UART2**，115200 8N1，需共地 |
| 调试 | USB | UART0，只输出日志 |

> ⚠️ GPIO34–39 无内部上拉；编码器若 5 V 输出必须分压到 3.3 V。
> ⚠️ 建议 IN1/IN2/PWM 各加 10 kΩ 下拉到 GND，防止上电瞬间电机抽动。

---

## 快速开始

### 1. 烧录固件

```bash
# 用 Arduino IDE 打开 05_firmware_v3/05_firmware_v3.ino
# 开发板选 ESP32 Dev Module，端口选对应 COM，上传
```

或命令行（需已安装 ESP32 板级包）：

```bash
arduino-cli compile --fqbn esp32:esp32:esp32 05_firmware_v3
arduino-cli upload  --fqbn esp32:esp32:esp32 -p COM3 05_firmware_v3
```

### 2. 上位机自检（无需硬件）

```bash
pip install pyserial
python host/serial_agent.py --selftest
```

### 3. 联调

```bash
python host/serial_agent.py /dev/ttyUSB0
```

```python
from serial_agent import Car
car = Car("/dev/ttyUSB0")
car.straight(500)          # 前进 500 mm
car.wait_arrive(8)
car.turn(90)               # 左转 90°
car.wait_arrive(8)
```

---

## 电脑蓝牙遥控

ESP32-WROOM-32E 可以使用内置经典蓝牙与 Linux 电脑直连，无需外接蓝牙模块。固件默认使用树莓派 UART2。要启用蓝牙，在 `05_firmware_v3/transport_config.h` 中将 `RESCUE_BLUETOOTH_SPP` 设为 `1`，再编译上传。每次构建使用一种控制通道。

在电脑运行下面的命令。界面自动寻找 `Rescue-ESP32` 并读取它公布的串口通道。首次配对时按住小车的物理急停按钮，按桌面提示确认配对。使用 `--demo` 可先体验离线遥控。[安装与联调说明](host/bluetooth_remote/README.md)

```bash
python3 host/bluetooth_remote/remote.py
```

## 固件能力

**协议层**
- 帧格式 `AA 55 | LEN | SEQ | CMD | DATA | CRC8`（CRC-8/ATM）
- 12 条指令：速度 / 位移 / 转向 / 直线 / 停车 / 急停 / 舵机 / 读参数 / 写参数 / 心跳 / 复位 / 解急停
- 逐字节状态机收帧，错帧丢弃，连续 5 帧错报警
- 100 ms 自动上报状态帧（速度、里程、航向、PWM、故障位）

**运动控制**
- 速度闭环 50 Hz（20 ms 周期）
- 位移闭环：±4 mm 到位，末段自动限速
- 转向闭环：±2° 到位（正 = 左转）
- **走直线**：左右里程差 PI 修正，抑制跑偏
- S 曲线限加速，防起步打滑

**安全机制**
- 急停按钮（锁存，需 `0x0C` 解除）
- 通信超时 300 ms 自动停车，且**不自动续跑**
- 堵转检测（PWM 高 + 速度≈0 持续 800 ms）
- 指令超时保护、上电先刹车

**工程特性**
- 12 个参数存 NVS，串口改完**掉电不丢**，现场不用重烧
- 状态灯：慢闪=就绪 / 常亮=运行 / 快闪=故障或急停

---

## 文档

- 协议规范：[`docs/通信协议_电控与决策_v3.md`](docs/通信协议_电控与决策_v3.md)

---

## 开发状态

| 项 | 状态 |
|---|---|
| 固件编译验证 | ESP32 Dev Module / Core 2.0.17：UART2 和蓝牙 SPP 两种构建均通过，适配默认分区 |
| 上位机自检 | ✅ 通过（CRC、组帧、抗干扰、篡改拒绝） |
| 实机联调 | ⏳ 待完成 |
| 推板舵机 | ⏳ 接口已留（`0x07`），硬件待定 |
| IMU 航向 | ⏳ 当前用编码器里程差推算 |

---

## 团队

| 模块 | 负责人 |
|---|---|
| 机械设计、3D 打印、装配 | 杨涛涛 |
| **底层控制、运动控制** | **史亦炫** |
| 识别、定位、路径规划 | 姚志远 |
| 电路、PCB、焊接 | 李毅奇 |
