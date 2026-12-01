"""gongchuangsai v3 wire format. Multi-byte quantities are little-endian."""
import struct

VELOCITY, STOP, ESTOP, PING, CLEAR_ESTOP = 1, 5, 6, 10, 12
STATUS, ACK, EVENT = 0x81, 0x82, 0x84
TELEMETRY = struct.Struct("<BhhhhbbBh")
HEADER = b"\xaa\x55"
STATES = {0: "初始化", 1: "就绪", 2: "轮速控制", 3: "位移控制", 4: "转向", 6: "故障", 7: "急停"}
EVENTS = {0: "上电", 1: "动作到位", 2: "通信超时", 3: "堵转", 4: "指令超时", 5: "急停触发"}


def crc8(data):
    crc = 0
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = ((crc << 1) ^ (7 if crc & 0x80 else 0)) & 0xff
    return crc


def encode(seq, cmd, data=b""):
    if len(data) > 24:
        raise ValueError("v3 数据区最多 24 字节")
    body = bytes((len(data), seq, cmd)) + data
    return HEADER + body + bytes((crc8(body),))


class Decoder:
    def __init__(self):
        self.buffer = bytearray()

    def feed(self, data):
        self.buffer.extend(data)
        while self.buffer:
            start = self.buffer.find(HEADER)
            if start < 0:
                self.buffer[:] = b"\xaa" if self.buffer.endswith(b"\xaa") else b""
                return
            del self.buffer[:start]
            if len(self.buffer) < 3:
                return
            length = self.buffer[2]
            if length > 24:
                del self.buffer[0]
                continue
            end = 6 + length
            if len(self.buffer) < end:
                return
            frame = self.buffer[:end]
            if crc8(frame[2:-1]) != frame[-1]:
                del self.buffer[0]
                continue
            del self.buffer[:end]
            yield frame[4], bytes(frame[5:-1])
