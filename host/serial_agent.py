"""
电控 <-> 决策 串口协议 · 参考实现
================================================
用法（树莓派上）：
    pip install pyserial
    python serial_agent.py /dev/ttyUSB0        # 联调
    python serial_agent.py --selftest          # 无硬件自检（验证帧格式）

本文件只依赖 pyserial；--selftest 不需要 pyserial。
"""
import struct
import sys
import time

# ============================ 帧格式 ============================
#  AA 55 | LEN | SEQ | CMD | DATA[LEN] | CRC8
#  LEN  = DATA 字节数 (0..24)
#  CRC8 = CRC-8/ATM (poly 0x07, init 0x00)，覆盖 LEN,SEQ,CMD,DATA

HEAD0, HEAD1 = 0xAA, 0x55


def crc8(data: bytes) -> int:
    c = 0
    for b in data:
        c ^= b
        for _ in range(8):
            c = ((c << 1) ^ 0x07) & 0xFF if (c & 0x80) else ((c << 1) & 0xFF)
    return c


def build_frame(cmd: int, data: bytes = b"", seq: int = 0) -> bytes:
    body = bytes([len(data), seq & 0xFF, cmd & 0xFF]) + data
    return bytes([HEAD0, HEAD1]) + body + bytes([crc8(body)])


# ============================ 指令 ============================
CMD_SET_VEL   = 0x01   # int16 vL, int16 vR  (mm/s)   直接速度
CMD_MOVE      = 0x02   # int32 mm                    前进距离（带里程同步）
CMD_TURN      = 0x03   # int16 0.1°                  转向（正=左转）
CMD_STRAIGHT  = 0x04   # int32 mm                    走直线
CMD_STOP      = 0x05   # -                           停车
CMD_ESTOP     = 0x06   # -                           急停（锁存）
CMD_SERVO     = 0x07   # uint8 角度                   推板（预留）
CMD_SET_PARAM = 0x08   # uint8 id, float32           设置参数
CMD_GET_PARAM = 0x09   # uint8 id                    读取参数
CMD_PING      = 0x0A   # -                           心跳
CMD_RESET     = 0x0B   # -                           清零里程/航向/故障
CMD_CLEAR_ESTOP = 0x0C # -                           解除急停（按钮须已松开）

RSP_STATUS = 0x81      # 状态，100 ms 一帧
RSP_ACK    = 0x82      # uint8 cmd, uint8 result     result: 0=ok 1=busy 2=reject
RSP_PARAM  = 0x83      # uint8 id, float32
RSP_EVENT  = 0x84      # uint8 code, int16 param

EVT_ARRIVE    = 0x01   # param: 0=位移到位 1=转向到位
EVT_COMM_LOST = 0x02
EVT_STALL     = 0x03
EVT_CMD_TMO   = 0x04
EVT_ESTOP     = 0x05

STATE_NAMES = {0: "INIT", 1: "READY", 2: "VEL", 3: "DIST", 4: "TURN", 6: "FAULT", 7: "ESTOP"}

FAULT_BITS = {
    0x01: "堵转", 0x02: "通信超时", 0x04: "限位",
    0x08: "编码器", 0x10: "急停", 0x20: "CRC", 0x40: "低压",
}


# ============================ 参数 ID ============================
PARAM_NAMES = {
    1: "wheel_d(mm)", 2: "wheel_base(mm)",
    3: "kp_v", 4: "ki_v", 5: "kd_v",
    6: "kp_pos", 7: "kp_turn",
    8: "ksync_p", 9: "ksync_i",
    10: "max_speed(mm/s)", 11: "accel(mm/s^2)", 12: "deadzone",
}


# ============================ 解析器 ============================
class FrameParser:
    def __init__(self):
        self.buf = bytearray()
        self.rx_seq = 0
        self.frames = []          # (cmd, data, seq)

    def feed(self, chunk: bytes):
        self.buf += chunk
        out = []
        while True:
            i = self.buf.find(bytes([HEAD0, HEAD1]))
            if i < 0:
                if len(self.buf) > 1:
                    del self.buf[:-1]
                break
            if i > 0:
                del self.buf[:i]
            if len(self.buf) < 5:
                break
            length = self.buf[2]
            if length > 24:
                del self.buf[0]
                continue
            total = 6 + length
            if len(self.buf) < total:
                break
            frame = bytes(self.buf[:total])
            body = frame[2:5 + length]
            if crc8(body) != frame[5 + length]:
                del self.buf[0]
                continue
            seq, cmd, data = frame[3], frame[4], frame[5:5 + length]
            out.append((cmd, data, seq))
            del self.buf[:total]
        if out:
            self.frames.extend(out)
        return out


def decode_status(data: bytes):
    if len(data) < 14:
        return None
    return {
        "state": data[0],
        "state_name": STATE_NAMES.get(data[0], f"?{data[0]}"),
        "vL": struct.unpack("<h", data[1:3])[0],
        "vR": struct.unpack("<h", data[3:5])[0],
        "dist": struct.unpack("<h", data[5:7])[0],
        "yaw": struct.unpack("<h", data[7:9])[0] / 10.0,
        "pwmL": struct.unpack("<b", data[9:10])[0],
        "pwmR": struct.unpack("<b", data[10:11])[0],
        "fault": data[11],
        "faults_text": [t for b, t in FAULT_BITS.items() if data[11] & b],
        "vbat": struct.unpack("<h", data[12:14])[0],
    }


# ============================ 上位机客户端 ============================
class Car:
    def __init__(self, port=None, baud=115200, timeout=1.0):
        self.ser = None
        self.parser = FrameParser()
        self.seq = 0
        self.last_status = None
        if port:
            import serial
            self.ser = serial.Serial(port, baud, timeout=timeout)
            time.sleep(0.2)

    # --- 底层 ---
    def _send(self, cmd, data=b""):
        if not self.ser:
            return None
        self.seq = (self.seq + 1) & 0xFF
        self.ser.write(build_frame(cmd, data, self.seq))
        return self.seq

    def poll(self, duration=0.0):
        end = time.time() + duration
        got = []
        while True:
            if self.ser:
                n = self.ser.in_waiting
                if n:
                    got += self.parser.feed(self.ser.read(n))
            elif duration <= 0:
                break
            if time.time() >= end and duration > 0:
                break
            if not self.ser:
                break
            time.sleep(0.005)
        for cmd, data, _ in got:
            if cmd == RSP_STATUS:
                self.last_status = decode_status(data)
        return got

    # --- 高层接口 ---
    def ping(self):
        return self._send(CMD_PING)

    def set_velocity(self, v_left_mm_s, v_right_mm_s):
        return self._send(CMD_SET_VEL, struct.pack("<hh", int(v_left_mm_s), int(v_right_mm_s)))

    def move(self, mm):
        return self._send(CMD_MOVE, struct.pack("<i", int(mm)))

    def straight(self, mm):
        return self._send(CMD_STRAIGHT, struct.pack("<i", int(mm)))

    def turn(self, deg):
        return self._send(CMD_TURN, struct.pack("<h", int(round(deg * 10))))

    def stop(self):
        return self._send(CMD_STOP)

    def estop(self):
        return self._send(CMD_ESTOP)

    def clear_estop(self):
        return self._send(CMD_CLEAR_ESTOP)

    def reset(self):
        return self._send(CMD_RESET)

    def set_param(self, pid, value):
        return self._send(CMD_SET_PARAM, bytes([pid]) + struct.pack("<f", float(value)))

    def get_param(self, pid):
        return self._send(CMD_GET_PARAM, bytes([pid]))

    def wait_arrive(self, timeout=10.0):
        """阻塞等待到位事件，返回 True/False。"""
        end = time.time() + timeout
        while time.time() < end:
            for cmd, data, _ in self.poll(0.05):
                if cmd == RSP_EVENT and data[0] == EVT_ARRIVE:
                    return True
                if cmd == RSP_EVENT and data[0] in (EVT_STALL, EVT_CMD_TMO):
                    return False
        return False

    def close(self):
        if self.ser:
            self.ser.close()


# ============================ 自检 ============================
def selftest():
    ok = True

    # 1) CRC 标准测试向量：CRC-8/ATM("123456789") = 0xF4
    v = crc8(b"123456789")
    print(f"[1] CRC-8/ATM('123456789') = 0x{v:02X}  期望 0xF4  {'OK' if v == 0xF4 else 'FAIL'}")
    ok &= (v == 0xF4)

    # 2) 组帧/解帧往返
    for cmd, payload in [
        (CMD_MOVE, struct.pack("<i", 500)),
        (CMD_TURN, struct.pack("<h", -900)),
        (CMD_SET_VEL, struct.pack("<hh", 200, -150)),
        (CMD_SET_PARAM, bytes([3]) + struct.pack("<f", 0.55)),
        (CMD_STOP, b""),
    ]:
        f = build_frame(cmd, payload, seq=7)
        p = FrameParser()
        got = p.feed(f)
        good = len(got) == 1 and got[0][0] == cmd and got[0][1] == payload
        print(f"[2] 往返 cmd=0x{cmd:02X} len={len(f)}  {'OK' if good else 'FAIL ' + repr(got)}")
        ok &= good

    # 3) 抗干扰：前面塞垃圾、中间改一个字节
    f = build_frame(CMD_MOVE, struct.pack("<i", 1000))
    p = FrameParser()
    got = p.feed(b"\x00\x11\x22" + f)
    good = len(got) == 1
    print(f"[3] 前置垃圾后仍能解出  {'OK' if good else 'FAIL'}")
    ok &= good

    bad = bytearray(f)
    bad[6] ^= 0xFF
    p = FrameParser()
    got = p.feed(bytes(bad))
    good = len(got) == 0
    print(f"[4] 篡改数据被 CRC 拒绝  {'OK' if good else 'FAIL'}")
    ok &= good

    # 4) 状态帧解码
    st = bytes([3]) + struct.pack("<h", 250) + struct.pack("<h", 248) + \
         struct.pack("<h", 1234) + struct.pack("<h", -155) + \
         bytes([180]) + bytes([(256 - 175) & 0xFF]) + bytes([0x01]) + struct.pack("<h", 11800)
    s = decode_status(st)
    good = s["state_name"] == "DIST" and s["vL"] == 250 and s["yaw"] == -15.5 and "堵转" in s["faults_text"]
    print(f"[5] 状态帧解码 {s}  {'OK' if good else 'FAIL'}")
    ok &= good

    print("\n=== 自检", "全部通过 ===", "有失败项 ===" if not ok else "")
    return 0 if ok else 1


# ============================ 联调示例 ============================
def demo(port):
    car = Car(port)
    print("PING ...")
    car.ping()
    car.poll(0.3)

    print("直行 500 mm ...")
    car.straight(500)
    print("到位:", car.wait_arrive(8))

    print("左转 90° ...")
    car.turn(90)
    print("到位:", car.wait_arrive(8))

    print("后退 300 mm ...")
    car.move(-300)
    print("到位:", car.wait_arrive(8))

    if car.last_status:
        print("最终状态:", car.last_status)
    car.close()


if __name__ == "__main__":
    if "--selftest" in sys.argv or len(sys.argv) < 2:
        sys.exit(selftest())
    demo(sys.argv[1])
