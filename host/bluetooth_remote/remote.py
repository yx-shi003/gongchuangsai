"""Linux desktop remote for the competition car's v3 Bluetooth SPP build."""
import argparse
import struct
import sys
import time

from PyQt5 import QtCore, QtWidgets as W

import protocol as p
from discovery import Discovery
from link import BluetoothLink, DemoLink


class Remote(W.QWidget):
    def __init__(self, demo=False):
        super().__init__()
        self.setWindowTitle("救援小车 · 蓝牙遥控")
        self.link = None
        self.driving = False
        self.discovery = None
        self.retry_scan = QtCore.QTimer(self)
        self.retry_scan.setSingleShot(True)
        self.retry_scan.setInterval(3000)
        self.retry_scan.timeout.connect(self.scan_again)
        self.setMinimumWidth(480)

        self.mode = W.QComboBox()
        self.mode.addItem("自动寻找 ESP32", "auto")
        self.mode.addItem("手动连接", "manual")
        self.mode.addItem("离线演示", "demo")
        self.mode.setCurrentIndex(2 if demo else 0)
        self.candidates = W.QComboBox()
        self.candidates.currentIndexChanged.connect(self.update_controls)
        self.address = W.QLineEdit()
        self.address.setPlaceholderText("ESP32 的蓝牙 MAC 地址")
        self.channel = W.QSpinBox()
        self.channel.setRange(1, 30)
        self.channel.setPrefix("通道 ")
        self.connect_button = W.QPushButton("连接")
        self.connect_button.clicked.connect(self.toggle_link)
        self.mode.currentIndexChanged.connect(self.mode_changed)
        connection = W.QHBoxLayout()
        for widget in (self.mode, self.candidates, self.address, self.channel, self.connect_button):
            connection.addWidget(widget)

        self.connection = W.QLabel("未连接")
        self.connection.setWordWrap(True)
        self.feedback = W.QLabel("—")
        self.feedback.setWordWrap(True)
        self.speed = W.QSpinBox()
        self.speed.setRange(20, 300)
        self.speed.setValue(100)
        self.speed.setSuffix(" mm/s")
        self.directions = []
        pad = W.QGridLayout()
        for label, wheels, row, col in [
            ("前进", (1, 1), 0, 1), ("左转", (-1, 1), 1, 0),
            ("右转", (1, -1), 1, 2), ("后退", (-1, -1), 2, 1),
        ]:
            button = W.QPushButton(label)
            button.setMinimumHeight(46)
            button.pressed.connect(lambda pair=wheels: self.drive(pair))
            button.released.connect(self.release)
            self.directions.append(button)
            pad.addWidget(button, row, col)
        self.stop = W.QPushButton("停车")
        self.stop.clicked.connect(lambda: self.command(p.STOP))
        pad.addWidget(self.stop, 1, 1)
        self.estop = W.QPushButton("急停")
        self.estop.setStyleSheet("background:#a32e32;color:white;font-weight:bold;padding:8px")
        self.estop.clicked.connect(lambda: self.command(p.ESTOP))
        self.clear = W.QPushButton("解除急停")
        self.clear.clicked.connect(lambda: self.command(p.CLEAR_ESTOP))
        actions = W.QHBoxLayout()
        for widget in (W.QLabel("目标轮速"), self.speed, self.estop, self.clear):
            actions.addWidget(widget)

        self.status = W.QLabel("—")
        self.status.setWordWrap(True)
        layout = W.QVBoxLayout(self)
        layout.setContentsMargins(20, 18, 20, 18)
        layout.setSpacing(12)
        layout.addLayout(connection)
        layout.addWidget(self.connection)
        group = W.QGroupBox("手动驾驶 · 按住方向，松开停车")
        controls = W.QVBoxLayout(group)
        controls.addLayout(actions)
        controls.addLayout(pad)
        layout.addWidget(group)
        group = W.QGroupBox("底盘反馈")
        telemetry = W.QVBoxLayout(group)
        telemetry.addWidget(self.status)
        telemetry.addWidget(self.feedback)
        layout.addWidget(group)

        self.timer = QtCore.QTimer(self)
        self.timer.setInterval(20)
        self.timer.timeout.connect(self.tick)
        self.update_controls()
        self.toggle_link()

    def update_controls(self):
        connected = self.link is not None
        active = connected and self.started
        drive = (active and self.handshake and self.pending is None
                 and self.state in (1, 2) and self.fault == 0
                 and time.monotonic() - self.last_status < 0.3)
        for button in self.directions:
            # Keep a pressed button active so its release always reaches us.
            button.setEnabled(bool(drive or self.driving))
        self.speed.setEnabled(not self.driving)
        self.stop.setEnabled(bool(active))
        self.estop.setEnabled(bool(active))
        self.clear.setEnabled(bool(active and self.handshake and self.pending is None and self.state == 7))
        self.mode.setEnabled(not connected)
        manual = self.mode.currentData() == "manual"
        for widget in (self.address, self.channel):
            widget.setVisible(manual)
            widget.setEnabled(not connected)
        self.candidates.setVisible(bool(self.discovery and self.candidates.count()))
        if connected:
            label = "断开"
        elif self.discovery:
            label = "连接所选设备" if self.candidates.currentData() else "取消搜索"
        else:
            label = "搜索并连接" if self.mode.currentData() == "auto" else "连接"
        self.connect_button.setText(label)

    def mode_changed(self):
        self.end_search()
        self.connection.setText("未连接")
        self.feedback.setText("—")
        self.update_controls()
        if self.mode.currentData() == "auto":
            self.toggle_link()

    def end_search(self):
        search, self.discovery = self.discovery, None
        self.retry_scan.stop()
        if search:
            search.cancel()
            search.deleteLater()
        self.candidates.clear()

    def scan_again(self):
        if self.discovery:
            self.connection.setText("正在寻找 Rescue-ESP32…")
            self.discovery.start()

    def search_progress(self, message):
        if self.sender() is self.discovery:
            self.connection.setText(message)

    def found_devices(self, devices):
        if self.sender() is not self.discovery:
            return
        if len(devices) == 1:
            self.discovery.resolve(devices[0][0])
        elif devices:
            self.candidates.clear()
            self.candidates.addItem("选择小车…", None)
            for address, name in devices:
                self.candidates.addItem(f"{name} · {address}", address)
            self.connection.setText("找到多台同名小车，请选择要连接的设备。")
            self.update_controls()
        else:
            self.connection.setText("还没有找到 Rescue-ESP32，3 秒后继续搜索。请确认小车已上电并运行蓝牙固件。")
            self.retry_scan.start()

    def search_failed(self, message):
        if self.sender() is self.discovery:
            self.end_search()
            self.connection.setText(message)
            self.update_controls()

    def found_endpoint(self, address, channel):
        if self.sender() is self.discovery:
            self.end_search()
            self.open_link(address, channel)

    def toggle_link(self):
        if self.link:
            self.disconnect("已断开")
            return
        if self.discovery:
            selected = self.candidates.currentData()
            if selected:
                self.candidates.clear()
                self.discovery.resolve(selected)
            else:
                self.disconnect("已取消搜索")
            return
        if self.mode.currentData() == "auto":
            self.discovery = Discovery(self)
            self.discovery.devices_found.connect(self.found_devices)
            self.discovery.progress.connect(self.search_progress)
            self.discovery.failed.connect(self.search_failed)
            self.discovery.endpoint.connect(self.found_endpoint)
            self.feedback.setText("首次配对请按住小车的物理急停按钮，并确认电脑上的配对提示。")
            self.update_controls()
            self.scan_again()
            return
        self.open_link(self.address.text().strip(), self.channel.value())

    def open_link(self, address, channel):
        try:
            demo = self.mode.currentData() == "demo"
            self.link = DemoLink() if demo else BluetoothLink(address, channel)
        except (OSError, ValueError) as error:
            self.connection.setText(f"连接失败 · {error}")
            self.update_controls()
            return
        self.device_label = "离线演示 · 模拟底盘" if demo else f"蓝牙已连接 · v3 · {address} · 通道 {channel}"
        self.started = self.handshake = self.stop_ok = False
        self.state = None
        self.fault = self.seq = 0
        self.last_status = self.last_ping = self.last_ping_ack = 0
        self.pending = None
        self.opened = time.monotonic()
        self.decoder = p.Decoder()
        self.connection.setText("正在连接…")
        self.feedback.setText("—")
        self.timer.start()
        self.update_controls()

    def send(self, cmd, payload=b""):
        self.seq = (self.seq + 1) % 256
        self.link.write(p.encode(self.seq, cmd, payload))

    def command(self, cmd, payload=b""):
        if not self.link or not self.started:
            return
        try:
            self.send(cmd, payload)
        except OSError as error:
            self.disconnect(f"发送失败 · {error}")
            return
        self.driving = cmd == p.VELOCITY
        self.pending = (cmd, time.monotonic())
        self.update_controls()

    def drive(self, wheels):
        if (self.link and self.handshake and not self.driving and self.pending is None
                and self.state in (1, 2) and not self.fault and time.monotonic() - self.last_status < 0.3):
            speed = self.speed.value()
            self.command(p.VELOCITY, struct.pack("<hh", wheels[0] * speed, wheels[1] * speed))

    def release(self):
        if self.driving:
            self.command(p.STOP)

    def receive(self, cmd, data, now):
        if cmd == p.STATUS and len(data) == p.TELEMETRY.size:
            self.state, vl, vr, dist, yaw, _, _, self.fault, _ = p.TELEMETRY.unpack(data)
            self.last_status = now
            name = p.STATES.get(self.state, f"未知 {self.state}")
            self.status.setText(f"{name}　·　故障位 0x{self.fault:02X}\n"
                                f"左轮 {vl} mm/s　　右轮 {vr} mm/s\n"
                                f"里程 {dist} mm　　航向 {yaw / 10:.1f}°")
            if self.driving and (self.fault or self.state not in (1, 2)):
                self.release()
        elif cmd == p.ACK and len(data) == 2:
            target, result = data
            if target == p.PING and not result:
                self.last_ping_ack = now
            elif self.pending and self.pending[0] == target:
                self.pending = None
                if result:
                    raise ConnectionError(f"指令 0x{target:02X} 返回 {result}")
                if target == p.STOP:
                    self.stop_ok = True
                if target in (p.ESTOP, p.CLEAR_ESTOP):
                    self.state = None  # Wait for the next telemetry sample.
                self.feedback.setText(f"指令 0x{target:02X} 已确认")
        elif cmd == p.EVENT and len(data) == 3:
            self.feedback.setText(p.EVENTS.get(data[0], f"事件 0x{data[0]:02X}"))

    def tick(self):
        now = time.monotonic()
        try:
            if not self.started:
                if now - self.opened > 10:
                    raise ConnectionError("连接超时，请检查地址、配对及 SPP 通道")
                if not self.link.connected():
                    return
                self.started = True
                self.opened = now
                self.connection.setText("已连接，正在核对 v3 应答和状态…")
                self.command(p.STOP)
                if not self.link:
                    return
            # Test freshness before consuming buffered packets after a GUI stall.
            if self.handshake and now - self.last_status >= 0.3:
                raise ConnectionError("底盘状态超时")
            if self.handshake and now - self.last_ping_ack >= 0.5:
                raise ConnectionError("心跳应答超时")
            if not self.handshake and now - self.opened > 2:
                raise ConnectionError("未收到完整的 v3 握手")
            for cmd, data in self.decoder.feed(self.link.read()):
                self.receive(cmd, data, now)
                if not self.link:
                    return
            if self.pending and now - self.pending[1] >= 0.25:
                raise ConnectionError("控制指令应答超时")
            if not self.handshake and self.stop_ok and self.last_ping_ack and self.last_status:
                self.handshake = True
                self.connection.setText(self.device_label)
            if self.pending is None and now - self.last_ping >= 0.1:
                self.send(p.PING)
                self.last_ping = now
            self.update_controls()
        except OSError as error:
            self.disconnect(f"已断开 · {error}")

    def disconnect(self, message):
        self.timer.stop()
        self.end_search()
        if self.link:
            try:
                if self.started:
                    self.send(p.STOP)
            except OSError:
                pass
            self.link.close()
        self.link = None
        self.driving = False
        self.status.setText("—")
        self.feedback.setText("—")
        self.connection.setText(message)
        self.update_controls()

    def changeEvent(self, event):
        super().changeEvent(event)
        if event.type() == QtCore.QEvent.ActivationChange and not self.isActiveWindow():
            self.release()

    def closeEvent(self, event):
        self.disconnect("已断开")
        super().closeEvent(event)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--demo", action="store_true", help="打开离线模拟底盘")
    args = parser.parse_args()
    app = W.QApplication(sys.argv[:1])
    window = Remote(args.demo)
    window.show()
    sys.exit(app.exec_())
