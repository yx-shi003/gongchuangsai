# Linux 电脑蓝牙遥控

ESP32-WROOM-32E 使用片上经典蓝牙串口（SPP）收发 v3 帧。电脑端可自动发现小车、配对、查询 RFCOMM 通道和完成握手。

## 在电脑上运行

在 Ubuntu 桌面安装系统依赖，然后从仓库根目录启动界面。

```bash
sudo apt install bluez python3-pyqt5 python3-dbus python3-gi
python3 host/bluetooth_remote/remote.py
```

尚未连接硬件时可启动离线演示。模拟底盘支持点动、急停和遥测反馈。

```bash
python3 host/bluetooth_remote/remote.py --demo
```

## 准备 ESP32

1. 用 Arduino IDE 打开 `05_firmware_v3/05_firmware_v3.ino` 并选择 **ESP32 Dev Module**。
2. 在 [transport_config.h](../../05_firmware_v3/transport_config.h) 中将 `RESCUE_BLUETOOTH_SPP` 设为 `1`，编译并上传。在蓝牙模式下，由 SPP 独占 v3 控制通道；USB 串口仍以 115200 输出调试日志。需要恢复树莓派 UART2 控制时，将开关设回 `0` 并重新上传固件。

使用 Arduino CLI 时，也可在编译命令中选择蓝牙模式，将烧录文件输出到独立目录。

```bash
arduino-cli compile --fqbn esp32:esp32:esp32 --build-property compiler.cpp.extra_flags=-DRESCUE_BLUETOOTH_SPP=1 --output-dir build/spp 05_firmware_v3
```

## 首次连接

1. 架空驱动轮，给小车上电。首次配对前按住车上的 GPIO13 物理急停按钮，再打开电脑界面。界面搜索名为 **Rescue-ESP32** 的设备，并对未配对的目标发起配对。按桌面提示确认，完成后松开按钮。完成首次配对后可以直接启动遥控。
2. 只有一台目标时，电脑会查询其 SPP 通道并连接；发现多台时，根据蓝牙地址选择目标，再点「连接所选设备」。没有发现目标时会继续搜索，点击「取消搜索」可停止。
3. 界面收到停车应答、心跳应答和有效的状态帧后，显示「蓝牙已连接 · v3」。若底盘显示「急停」，确认物理按钮已松开后点击「解除急停」。
4. 状态为「就绪」、故障位为零后，按住方向按钮点动，松开停车。默认轮速为 100 mm/s，可在 20–300 mm/s 之间设置。底盘反馈显示实测左右轮速、累计里程、航向和故障位。里程按 v3 协议以有符号 16 位毫米数回绕。

首次实车联调请在架空状态下验证方向、松手和窗口失焦停车、急停锁存与断链停车。目标板每 100 ms 上报状态。电脑正常空闲时每 100 ms 发心跳，检测到状态或应答超时后关闭连接。重连后需重新按下方向按钮才会发出轮速指令。

## 连接排查

- 搜索不到目标时，检查主机蓝牙开关、板端构建模式和 USB 启动日志。自动搜索使用固件名 `Rescue-ESP32` 和经典蓝牙。
- 首次配对被拒绝时，按住物理急停按钮，重新发起配对。也可以先在桌面蓝牙设置中配对，再回到界面点击「搜索并连接」。
- 自定义设备名可通过「手动连接」指定 MAC 和通道。使用 `sdptool search --bdaddr <设备MAC> SP` 可查询串口服务的 RFCOMM Channel。
- 已连接但握手失败时，检查板端是否正在使用本仓库的 v3 协议。

## 离线回归

在仓库根目录运行。测试使用模拟设备，覆盖搜索、SPP 通道选择、握手、点动、急停、断链和重连。

```bash
python3 tests/bluetooth_discovery_smoke.py
python3 tests/bluetooth_remote_smoke.py
```
