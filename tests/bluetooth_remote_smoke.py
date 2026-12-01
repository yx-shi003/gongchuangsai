"""Run the Linux desktop remote against its offline peer (no radio required)."""
import os
import struct
import sys
from pathlib import Path

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
host = Path(__file__).resolve().parents[1] / "host"
sys.path[:0] = [str(host / "bluetooth_remote"), str(host)]

from PyQt5 import QtCore, QtTest, QtWidgets
import serial_agent
import protocol as p
from remote import Remote


def until(predicate, timeout=1.5):
    timer = QtCore.QElapsedTimer()
    timer.start()
    while not predicate():
        assert timer.elapsed() < 1000 * timeout, "界面状态转换超时"
        QtTest.QTest.qWait(10)


def check_serial_wire_format():
    commands = [(p.PING, b""), (p.STOP, b""), (p.ESTOP, b""), (p.CLEAR_ESTOP, b""),
                (p.VELOCITY, struct.pack("<hh", -80, 150))]
    for seq in (0, 1, 127, 255):
        for cmd, data in commands:
            assert p.encode(seq, cmd, data) == serial_agent.build_frame(cmd, data, seq)
    payload = p.TELEMETRY.pack(2, 100, -150, 1240, -256, 23, -127, 16, 12000)
    status = serial_agent.decode_status(payload)
    assert [status[field] for field in ("state", "vL", "vR", "dist", "yaw", "pwmL", "pwmR", "fault", "vbat")] == [
        2, 100, -150, 1240, -25.6, 23, -127, 16, 12000
    ]


def main():
    check_serial_wire_format()
    ping = bytes.fromhex("AA 55 00 03 0A 09")
    assert p.crc8(b"123456789") == 0xF4 and p.encode(3, p.PING) == ping
    decoder = p.Decoder()
    frames = []
    for byte in b"\x99\xaa" + ping[:-1] + b"\xff" + ping:
        frames.extend(decoder.feed(bytes([byte])))
    assert frames == [(p.PING, b"")]

    app = QtWidgets.QApplication([])
    window = Remote(demo=True)
    window.show()
    until(lambda: window.directions[0].isEnabled())
    for button, wheels in zip(window.directions, [(100, 100), (-100, 100), (100, -100), (-100, -100)]):
        QtTest.QTest.mousePress(button, QtCore.Qt.LeftButton)
        until(lambda: window.state == 2)
        assert (window.link.left, window.link.right) == wheels
        QtTest.QTest.mouseRelease(button, QtCore.Qt.LeftButton)
        until(lambda: window.state == 1 and window.pending is None)
        assert window.link.left == window.link.right == 0

    window.estop.click()
    until(window.clear.isEnabled)
    assert window.state == 7 and not window.directions[0].isEnabled()
    window.clear.click()
    until(window.directions[0].isEnabled)

    QtTest.QTest.mousePress(window.directions[0], QtCore.Qt.LeftButton)
    until(lambda: window.state == 2)
    other = QtWidgets.QWidget()
    other.show()
    other.activateWindow()
    until(lambda: not window.driving and window.link.state == 1)
    other.close()

    window.link.read = lambda: b""
    until(lambda: window.link is None)
    assert not window.directions[0].isEnabled() and "超时" in window.connection.text()

    window.toggle_link()
    until(window.directions[0].isEnabled)
    assert window.state == 1 and not window.driving
    window.close()
    app.processEvents()
    print("v3 编解码、点动、松手停车、急停、失焦停车、超时及重连通过")


if __name__ == "__main__":
    main()
