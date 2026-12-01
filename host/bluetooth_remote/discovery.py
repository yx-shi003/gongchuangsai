"""BlueZ discovery and SPP service lookup for the rescue remote."""
import json
import re
import signal
import sys
import time
from pathlib import Path

from PyQt5 import QtCore


TARGET = "Rescue-ESP32"
ADAPTER = "org.bluez.Adapter1"
DEVICE = "org.bluez.Device1"
MAC = re.compile(r"(?:[0-9A-Fa-f]{2}:){5}[0-9A-Fa-f]{2}")


def target_devices(objects, adapter_path, new_paths=()):
    live, paired = set(), set()
    for path, interfaces in objects.items():
        device = interfaces.get(DEVICE, {})
        if device.get("Adapter") != adapter_path or device.get("Name") != TARGET:
            continue
        address = str(device.get("Address", "")).upper()
        if not MAC.fullmatch(address):
            continue
        if path in new_paths or "RSSI" in device or device.get("Connected"):
            live.add((address, TARGET))
        elif device.get("Paired"):
            paired.add((address, TARGET))
    return sorted(live or paired)


def spp_channel(text):
    channels = set()
    for record in text.split("Service RecHandle:")[1:]:
        classes = re.search(r"Service Class ID List:((?:\n[ \t]+[^\n]*)+)", record)
        if not classes or "(0x1101)" not in classes[1]:
            continue
        for channel in re.findall(r'"RFCOMM" \(0x0003\)\s+Channel:\s*(\d+)', record):
            if 1 <= int(channel) <= 30:
                channels.add(int(channel))
    if not channels:
        raise ValueError("目标设备没有公布经典蓝牙 SPP 通道，请确认已烧录蓝牙遥控固件。")
    if len(channels) > 1:
        raise ValueError("目标设备公布了多个 SPP 通道，请使用手动连接。")
    return channels.pop()


def bluez_worker(action, address=None):
    # The worker owns its system-bus connection. BlueZ releases its discovery
    # session automatically if the user cancels and the worker exits.
    import dbus
    if action == "pair":
        from dbus.mainloop.glib import DBusGMainLoop
        DBusGMainLoop(set_as_default=True)

    bus = dbus.SystemBus()
    manager = dbus.Interface(bus.get_object("org.bluez", "/"), "org.freedesktop.DBus.ObjectManager")
    objects = manager.GetManagedObjects(timeout=5)
    paths = sorted(path for path, data in objects.items() if data.get(ADAPTER, {}).get("Powered"))
    if not paths:
        raise ValueError("没有已开启的蓝牙适配器，请在系统设置中打开蓝牙。")
    adapter_path = paths[0]
    if action == "scan":
        adapter = dbus.Interface(bus.get_object("org.bluez", adapter_path), ADAPTER)
        adapter.SetDiscoveryFilter(dbus.Dictionary({"Transport": dbus.String("bredr")}, signature="sv"),
                                   timeout=5)
        adapter.StartDiscovery(timeout=5)
        try:
            time.sleep(10)
            # Read RSSI while discovery still owns it; BlueZ can invalidate it on stop.
            updated = manager.GetManagedObjects(timeout=5)
            return target_devices(updated, adapter_path, updated.keys() - objects.keys())
        finally:
            adapter.StopDiscovery(timeout=5)

    for path, interfaces in objects.items():
        device = interfaces.get(DEVICE, {})
        if (device.get("Address") != address or device.get("Name") != TARGET
                or device.get("Adapter") != adapter_path):
            continue
        if not device.get("Paired"):
            peer = dbus.Interface(bus.get_object("org.bluez", path), DEVICE)
            pair_device(peer)
        return None
    raise ValueError("目标设备已不在蓝牙列表中，请重新搜索。")


def pair_device(peer):
    from gi.repository import GLib

    loop = GLib.MainLoop()
    errors = []

    def failed(error):
        if error.get_dbus_name() != "org.bluez.Error.AlreadyExists":
            errors.append(error)
        loop.quit()

    def cancel():
        try:
            peer.CancelPairing(timeout=2)
        finally:
            loop.quit()
        return GLib.SOURCE_REMOVE

    GLib.unix_signal_add(GLib.PRIORITY_DEFAULT, signal.SIGTERM, cancel)
    peer.Pair(reply_handler=loop.quit, error_handler=failed, timeout=50)
    loop.run()
    if errors:
        raise ValueError(f"配对失败，请按住车上急停并确认系统配对提示后重试。{errors[0]}")


class Discovery(QtCore.QObject):
    progress = QtCore.pyqtSignal(str)
    devices_found = QtCore.pyqtSignal(list)
    endpoint = QtCore.pyqtSignal(str, int)
    failed = QtCore.pyqtSignal(str)

    def __init__(self, parent=None):
        super().__init__(parent)
        self.process = None
        self.targets = set()

    def cancel(self):
        self.targets.clear()
        process, self.process = self.process, None
        if process and process.state() != QtCore.QProcess.NotRunning:
            # The GUI may discard Discovery immediately. Let a pending Pair
            # send CancelPairing on its own bus connection before retiring.
            process.setParent(QtCore.QCoreApplication.instance())
            kill_timer = QtCore.QTimer(process)
            kill_timer.setSingleShot(True)
            kill_timer.timeout.connect(process.kill)
            kill_timer.start(2500)
            process.terminate()

    def start(self):
        self.cancel()
        self.progress.emit(f"正在搜索 {TARGET}（约 10 秒）… 首次配对请按住车上急停按钮。")
        self._worker(["scan"], 30, self._found)

    def _found(self, output):
        devices = [tuple(device) for device in json.loads(output)]
        self.targets = {address for address, _ in devices}
        self.devices_found.emit(devices)

    def resolve(self, address):
        if address not in self.targets or self.process is not None:
            self.failed.emit("请选择本次搜索找到的救援车。")
            return
        self.progress.emit(f"正在检查 {address} 的配对状态，首次配对请按住车上急停并确认系统提示…")
        self._worker(["pair", address], 60, lambda _: self._lookup(address))

    def _worker(self, args, timeout, callback):
        self._run(sys.executable, [str(Path(__file__).resolve()), *args], timeout, callback)

    def _lookup(self, address):
        self.progress.emit("正在读取设备公布的 SPP 通道…")
        self._run("sdptool", ["search", "--bdaddr", address, "SP"], 15,
                  lambda output: self.endpoint.emit(address, spp_channel(output)), retry_radio=True)

    def _run(self, program, args, seconds, on_success, retry_radio=False):
        process = QtCore.QProcess(self)
        self.process = process
        environment = QtCore.QProcessEnvironment.systemEnvironment()
        environment.insert("LC_ALL", "C")
        process.setProcessEnvironment(environment)
        timer = QtCore.QTimer(process)
        timer.setSingleShot(True)

        def fail(message):
            if process is self.process:
                self.cancel()
                self.failed.emit(message)

        def finished(code, status):
            timer.stop()
            process.deleteLater()
            if process is not self.process:
                return
            self.process = None
            output = bytes(process.readAllStandardOutput()).decode("utf-8", "replace")
            error = bytes(process.readAllStandardError()).decode("utf-8", "replace").strip()
            diagnostic = (error + output).lower()
            # Some sdptool releases print a connection error and exit zero.
            if retry_radio and any(cause in diagnostic for cause in
                    ("host is down", "no route to host", "timed out", "connection refused",
                     "connection reset", "network is unreachable", "not connected")):
                self.devices_found.emit([])
                return
            if code or status != QtCore.QProcess.NormalExit:
                self.failed.emit(error or output.strip() or "蓝牙查询失败，请确认设备已开机并重试。")
                return
            try:
                on_success(output)
            except ValueError as exc:
                self.failed.emit(str(exc))

        def process_error(error):
            if error == QtCore.QProcess.FailedToStart:
                process.deleteLater()
                fail(f"无法启动 {program}，请检查系统蓝牙工具。")

        process.finished.connect(finished)
        process.errorOccurred.connect(process_error)
        def timed_out():
            if retry_radio and process is self.process:
                self.cancel()
                self.devices_found.emit([])
            else:
                fail("蓝牙操作超时，请确认目标设备已开机并重试。")

        timer.timeout.connect(timed_out)
        process.start(program, args)
        timer.start(seconds * 1000)


if __name__ == "__main__":
    try:
        result = bluez_worker(*sys.argv[1:])
        print(json.dumps(result))
    except Exception as exc:
        print(exc, file=sys.stderr)
        sys.exit(1)
