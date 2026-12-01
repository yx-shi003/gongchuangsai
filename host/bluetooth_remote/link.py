import errno
import os
import re
import select
import socket
import struct
import time

import protocol as p


class BluetoothLink:
    def __init__(self, address, channel):
        if not re.fullmatch(r"(?:[0-9a-fA-F]{2}:){5}[0-9a-fA-F]{2}", address):
            raise ValueError("请输入蓝牙设备的 MAC 地址")
        self.socket = socket.socket(socket.AF_BLUETOOTH, socket.SOCK_STREAM, socket.BTPROTO_RFCOMM)
        try:
            self.socket.setblocking(False)
            result = self.socket.connect_ex((address, channel))
            if result not in (0, errno.EINPROGRESS, errno.EWOULDBLOCK, errno.EALREADY):
                raise OSError(result, os.strerror(result))
        except Exception:
            self.close()
            raise

    def connected(self):
        _, ready, errors = select.select([], [self.socket], [self.socket], 0)
        if not (ready or errors):
            return False
        error = self.socket.getsockopt(socket.SOL_SOCKET, socket.SO_ERROR)
        if error:
            raise OSError(error, os.strerror(error))
        return True

    def read(self):
        try:
            data = self.socket.recv(4096)
        except BlockingIOError:
            return b""
        if not data:
            raise ConnectionError("设备已断开")
        return data

    def write(self, data):
        # A partial write invalidates this session. Never queue delayed motion.
        if self.socket.send(data) != len(data):
            raise ConnectionError("指令未能完整发送")

    def close(self):
        self.socket.close()


class DemoLink:
    """An in-process v3 peer for exercising the controls without a radio."""
    def __init__(self):
        self.decoder = p.Decoder()
        self.output = bytearray()
        self.seq = 0
        self.state = 1
        self.left = self.right = 0
        self.distance = self.yaw = 0.0
        self.last_report = self.last_rx = time.monotonic()

    def connected(self):
        return True

    def reply(self, cmd, data):
        self.output.extend(p.encode(self.seq, cmd, data))
        self.seq = (self.seq + 1) % 256

    def write(self, data):
        for cmd, payload in self.decoder.feed(data):
            self.last_rx = time.monotonic()
            result = 0
            if cmd == p.VELOCITY and self.state != 7 and len(payload) == 4:
                self.left, self.right = struct.unpack("<hh", payload)
                self.state = 2
            elif cmd in (p.STOP, p.ESTOP, p.CLEAR_ESTOP):
                self.left = self.right = 0
                self.state = 7 if cmd == p.ESTOP or (self.state == 7 and cmd == p.STOP) else 1
            elif cmd != p.PING:
                result = 2
            self.reply(p.ACK, bytes((cmd, result)))

    def read(self):
        now = time.monotonic()
        dt = now - self.last_report
        if dt >= 0.1:
            if self.state == 2 and now - self.last_rx > 0.3:
                self.state = 1
                self.left = self.right = 0
            self.distance += (self.left + self.right) * dt / 2
            self.yaw += (self.right - self.left) * dt / 150 * 572.958
            def int16(value):
                return (int(value) + 32768) % 65536 - 32768
            self.reply(p.STATUS, p.TELEMETRY.pack(self.state, self.left, self.right,
                       int16(self.distance), int16(self.yaw), 0, 0, 16 if self.state == 7 else 0, 0))
            self.last_report = now
        data = bytes(self.output)
        self.output.clear()
        return data

    def close(self):
        self.output.clear()
