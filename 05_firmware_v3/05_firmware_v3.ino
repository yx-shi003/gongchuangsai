/*
 * ============================================================================
 * 智能救援 · 电控固件 v3.0（比赛交付版）
 * ----------------------------------------------------------------------------
 * 平台：ESP32（Arduino core 2.0.17）  驱动：D1534C  电机：MG513XP28（1:28，13 线 AB）
 *
 * 本固件对决策侧（树莓派）只暴露一件事：**串口帧协议**。
 * 决策侧发"走多远、转多少度、推板到哪"，本固件保证"准确执行 + 出问题自己停"。
 *
 * 串口分工（重要）：
 *   UART2  GPIO17=TX / GPIO16=RX  →  接树莓派，走本协议
 *   UART0  USB                    →  接电脑，只输出调试日志，不参与协议
 *
 * 帧：AA 55 | LEN | SEQ | CMD | DATA[LEN] | CRC8
 *
 * ============================ 接线表 ============================
 *  功能            ESP32      D1534C/电机         备注
 *  --------------------------------------------------------------
 *  左电机 PWM      GPIO25     PWMA
 *  左电机 方向1    GPIO26     AIN1
 *  左电机 方向2    GPIO27     AIN2
 *  右电机 PWM      GPIO32     PWMB
 *  右电机 方向1    GPIO33     BIN1
 *  右电机 方向2    GPIO14     BIN2
 *  左编码器 A/B    GPIO34/35  E1A/E1B             ★外部 10 kΩ 上拉到 3.3 V
 *  右编码器 A/B    GPIO36/39  E2A/E2B             ★外部 10 kΩ 上拉到 3.3 V
 *  驱动 STBY       5 V        STBY                 常使能，MCU 不控制
 *  急停按钮        GPIO13     另一端接 GND         低电平触发，内部上拉
 *  状态灯          GPIO2      —                    板载 LED
 *
 * ⚠️ GPIO34–39 无内部上拉，编码器若开漏必须外接上拉。
 * ⚠️ 编码器 5 V 输出必须分压到 3.3 V 再进 GPIO。
 * ⚠️ IN1/IN2/PWM 建议各加 10 kΩ 下拉到 GND，防止上电瞬间电机抽动。
 * ============================================================================
 */

#include <Arduino.h>
#include <Preferences.h>
#include "transport_config.h"
#if RESCUE_BLUETOOTH_SPP
#include "rescue_spp.h"
#endif

// ============================ 1. 引脚 ============================
#define PWMA 25
#define AIN1 26
#define AIN2 27
#define PWMB 32
#define BIN1 33
#define BIN2 14

#define E1A 34
#define E1B 35
#define E2A 36
#define E2B 39

#define ESTOP_PIN 13
#define LED_PIN   2

// 协议串口：UART2（与树莓派对接）
#define PROTO     Serial2
#define PROTO_RX  16
#define PROTO_TX  17

// ============================ 2. 控制节拍 ============================
#define CTRL_MS      20
#define STATUS_MS    100
#define COMM_TIMEOUT 300      // 上层 300 ms 无帧 -> 停车
#define PWM_MAX      255

// ============================ 3. 故障位 ============================
#define F_STALL   0x01
#define F_COMM    0x02
#define F_LIMIT   0x04
#define F_ENC     0x08
#define F_ESTOP   0x10
#define F_CRC     0x20
#define F_BATT    0x40

// ============================ 4. 状态 ============================
enum MotionState : uint8_t {
  ST_INIT = 0, ST_READY = 1, ST_VEL = 2, ST_DIST = 3, ST_TURN = 4,
  ST_FAULT = 6, ST_ESTOP = 7
};

enum Mode : uint8_t { M_IDLE, M_VEL, M_DIST, M_TURN };
void stopMotion(MotionState st);
void beginMotion(Mode m);

// ============================ 5. 可调参数（NVS 保存） ============================
struct Params {
  float wheel_d;      // 轮径 mm
  float wheel_base;   // 轮距 mm
  float kp_v, ki_v, kd_v;
  float kp_pos;       // 位置环 mm -> mm/s
  float kp_turn;      // 转向环 deg -> deg/s
  float ksync_p, ksync_i;
  float max_speed;    // mm/s
  float accel;        // mm/s^2
  float deadzone;     // PWM
};

Params P;
Preferences prefs;

void loadDefaults() {
  P.wheel_d     = 65.0f;
  P.wheel_base  = 150.0f;
  P.kp_v        = 0.55f;
  P.ki_v        = 0.35f;
  P.kd_v        = 0.0f;
  P.kp_pos      = 1.20f;
  P.kp_turn     = 3.00f;
  P.ksync_p     = 0.35f;
  P.ksync_i     = 0.08f;
  P.max_speed   = 600.0f;
  P.accel       = 1200.0f;
  P.deadzone    = 18.0f;
}

void loadParams() {
  loadDefaults();
  if (prefs.begin("car", false)) {
    Params tmp;
    if (prefs.getBytesLength("p") == sizeof(Params)) {
      prefs.getBytes("p", &tmp, sizeof(tmp));
      if (tmp.wheel_d > 20 && tmp.wheel_d < 200 &&
          tmp.wheel_base > 50 && tmp.wheel_base < 400 &&
          tmp.max_speed > 50 && tmp.max_speed < 2000) {
        P = tmp;
      }
    }
    prefs.end();
  }
}

void saveParams() {
  if (prefs.begin("car", false)) {
    prefs.putBytes("p", &P, sizeof(P));
    prefs.end();
  }
}

// ============================ 6. 编码器 ============================
volatile long cntL = 0, cntR = 0;
long lastCntL = 0, lastCntR = 0;

void IRAM_ATTR isrL_A() { cntL += (digitalRead(E1A) == digitalRead(E1B)) ? 1 : -1; }
void IRAM_ATTR isrL_B() { cntL += (digitalRead(E1A) != digitalRead(E1B)) ? 1 : -1; }
void IRAM_ATTR isrR_A() { cntR += (digitalRead(E2A) == digitalRead(E2B)) ? 1 : -1; }
void IRAM_ATTR isrR_B() { cntR += (digitalRead(E2A) != digitalRead(E2B)) ? 1 : -1; }

inline float countsPerMM() {
  const float ppr = 13.0f * 4.0f * 28.0f;              // 1456
  return ppr / (3.1415926f * P.wheel_d);
}

// ============================ 7. 运行量 ============================
float vL = 0, vR = 0;            // mm/s 实测
float tgtL = 0, tgtR = 0;        // mm/s 目标（斜坡后）
int   pwmL = 0, pwmR = 0;

float odoL = 0, odoR = 0;        // mm
float distAvg = 0;
float yawDeg  = 0;               // 由左右里程差推算

Mode  mode = M_IDLE;
uint8_t state = ST_INIT;
uint8_t faults = 0;

bool estopLatched = false;
bool commLost     = false;
unsigned long lastRxMs = 0, lastCtrlMs = 0, lastStatusMs = 0, cmdStartMs = 0, stallSince = 0;

// 位移/转向命令上下文
float cmdStartDist = 0, cmdTargetDist = 0, cmdStartYaw = 0, cmdTargetYaw = 0;
unsigned long cmdTimeoutMs = 0;

// 同步环
float syncInteg = 0;

// VEL 模式的临时目标
float vCmdL = 0, vCmdR = 0;

// ============================ 8. PID ============================
struct PID {
  float integ = 0, prevMeas = 0;
  bool first = true;
  float update(float target, float meas, float dt, float kp, float ki, float kd) {
    float err = target - meas;
    if (first) { prevMeas = meas; first = false; }
    float d = -kd * (meas - prevMeas) / dt;   // 微分作用于测量值
    prevMeas = meas;
    float iTry = integ + ki * err * dt;
    float outTry = kp * err + iTry + d;
    bool sat = (outTry >= PWM_MAX && err > 0) || (outTry <= -PWM_MAX && err < 0);
    if (!sat) integ = iTry;
    integ = constrain(integ, -2.0f * PWM_MAX, 2.0f * PWM_MAX);
    return constrain(kp * err + integ + d, -PWM_MAX, PWM_MAX);
  }
  void reset() { integ = 0; prevMeas = 0; first = true; }
};

PID pidL, pidR;

// ============================ 9. 电机输出 ============================
void writeMotorPwm(uint8_t channel, uint32_t duty) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWriteChannel(channel, duty);
#else
  ledcWrite(channel, duty);
#endif
}

void setMotor(int ch, int in1, int in2, int pwm) {
  pwm = constrain(pwm, -PWM_MAX, PWM_MAX);
  if (pwm > 0)      pwm = min(PWM_MAX, pwm + (int)P.deadzone);
  else if (pwm < 0) pwm = max(-PWM_MAX, pwm - (int)P.deadzone);

  if (pwm > 0) {
    digitalWrite(in1, HIGH); digitalWrite(in2, LOW);  writeMotorPwm(ch, pwm);
  } else if (pwm < 0) {
    digitalWrite(in1, LOW);  digitalWrite(in2, HIGH); writeMotorPwm(ch, -pwm);
  } else {
    digitalWrite(in1, LOW);  digitalWrite(in2, LOW);  writeMotorPwm(ch, 0);
  }
}

void brakeAll() {
  digitalWrite(AIN1, HIGH); digitalWrite(AIN2, HIGH); writeMotorPwm(0, 0);
  digitalWrite(BIN1, HIGH); digitalWrite(BIN2, HIGH); writeMotorPwm(1, 0);
  pwmL = pwmR = 0;
  tgtL = tgtR = 0;
}

void stopMotion(MotionState st) {
  mode = M_IDLE;
  brakeAll();
  state = st;
}

// ============================ 10. 协议 ============================
static uint8_t crc8(const uint8_t *d, uint8_t n) {
  uint8_t c = 0;
  while (n--) {
    c ^= *d++;
    for (uint8_t i = 0; i < 8; i++) c = (c & 0x80) ? (uint8_t)((c << 1) ^ 0x07) : (uint8_t)(c << 1);
  }
  return c;
}

inline void put16(uint8_t *p, int16_t v) { p[0] = (uint8_t)(v & 0xFF); p[1] = (uint8_t)((v >> 8) & 0xFF); }
inline int16_t get16(const uint8_t *p) { return (int16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8)); }
inline int32_t get32(const uint8_t *p) {
  return (int32_t)((uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24));
}

uint8_t txSeq = 0;

void sendFrame(uint8_t cmd, const uint8_t *data, uint8_t len) {
  uint8_t buf[32];
  if (len > 24) return;
  buf[0] = 0xAA; buf[1] = 0x55;
  buf[2] = len;  buf[3] = txSeq++;
  buf[4] = cmd;
  if (len) memcpy(buf + 5, data, len);
  buf[5 + len] = crc8(buf + 2, 3 + len);
#if RESCUE_BLUETOOTH_SPP
  RescueSpp::send(buf, 6 + len);
#else
  PROTO.write(buf, 6 + len);
#endif
}

void sendAck(uint8_t cmd, uint8_t result) {
  uint8_t d[2] = { cmd, result };
  sendFrame(0x82, d, 2);
}

void sendEvent(uint8_t code, int16_t param) {
  uint8_t d[3] = { code, 0, 0 };
  put16(d + 1, param);
  sendFrame(0x84, d, 3);
}

void sendStatus() {
  uint8_t d[14];
  d[0] = state;
  put16(d + 1, (int16_t)vL);
  put16(d + 3, (int16_t)vR);
  put16(d + 5, (int16_t)distAvg);
  put16(d + 7, (int16_t)(yawDeg * 10.0f));
  d[9]  = (uint8_t)(int8_t)constrain(pwmL, -128, 127);
  d[10] = (uint8_t)(int8_t)constrain(pwmR, -128, 127);
  d[11] = faults;
  put16(d + 12, 0);            // 电池电压：未接采样，预留
  sendFrame(0x81, d, 14);
}

void sendParam(uint8_t id, float v) {
  uint8_t d[5];
  d[0] = id;
  memcpy(d + 1, &v, 4);
  sendFrame(0x83, d, 5);
}

// --- 参数表 ---
float *paramPtr(uint8_t id) {
  switch (id) {
    case 1:  return &P.wheel_d;
    case 2:  return &P.wheel_base;
    case 3:  return &P.kp_v;
    case 4:  return &P.ki_v;
    case 5:  return &P.kd_v;
    case 6:  return &P.kp_pos;
    case 7:  return &P.kp_turn;
    case 8:  return &P.ksync_p;
    case 9:  return &P.ksync_i;
    case 10: return &P.max_speed;
    case 11: return &P.accel;
    case 12: return &P.deadzone;
    default: return nullptr;
  }
}

// --- 命令处理 ---
void beginMotion(Mode m) {
  mode = m;
  cmdStartMs = millis();
  syncInteg = 0;
  pidL.reset(); pidR.reset();
}

void handleCommand(uint8_t cmd, const uint8_t *d, uint8_t len) {
  switch (cmd) {

    case 0x01: {                       // 直接设定左右轮速 mm/s
      if (len < 4) return sendAck(cmd, 2);
      if (estopLatched) return sendAck(cmd, 2);
      vCmdL = (float)get16(d);
      vCmdR = (float)get16(d + 2);
      vCmdL = constrain(vCmdL, -P.max_speed, P.max_speed);
      vCmdR = constrain(vCmdR, -P.max_speed, P.max_speed);
      state = ST_VEL;
      beginMotion(M_VEL);
      sendAck(cmd, 0);
    } break;

    case 0x02: {                       // 前进指定距离 mm（带里程同步）
      if (len < 4) return sendAck(cmd, 2);
      if (estopLatched) return sendAck(cmd, 2);
      int32_t mm = get32(d);
      if (mm > 20000 || mm < -20000) return sendAck(cmd, 2);
      cmdStartDist = distAvg;
      cmdTargetDist = cmdStartDist + mm;
      cmdTimeoutMs = max(3000UL, (unsigned long)(fabs((float)mm) / P.max_speed * 1000.0f * 3.0f) + 2000UL);
      state = ST_DIST;
      beginMotion(M_DIST);
      sendAck(cmd, 0);
    } break;

    case 0x03: {                       // 转向指定角度 0.1°（正=左转）
      if (len < 2) return sendAck(cmd, 2);
      if (estopLatched) return sendAck(cmd, 2);
      int16_t dd = get16(d);
      cmdStartYaw  = yawDeg;
      cmdTargetYaw = cmdStartYaw + dd / 10.0f;
      cmdTimeoutMs = max(3000UL, (unsigned long)(fabs(dd / 10.0f) * 100.0f) + 2000UL);
      state = ST_TURN;
      beginMotion(M_TURN);
      sendAck(cmd, 0);
    } break;

    case 0x04: {                       // 走直线（同 0x02，明确语义）
      if (len < 4) return sendAck(cmd, 2);
      if (estopLatched) return sendAck(cmd, 2);
      int32_t mm = get32(d);
      cmdStartDist = distAvg;
      cmdTargetDist = cmdStartDist + mm;
      cmdTimeoutMs = max(3000UL, (unsigned long)(fabs((float)mm) / P.max_speed * 1000.0f * 3.0f) + 2000UL);
      state = ST_DIST;
      beginMotion(M_DIST);
      sendAck(cmd, 0);
    } break;

    case 0x05:                         // 停车
      stopMotion(ST_READY);
      sendAck(cmd, 0);
      break;

    case 0x06:                         // 急停
      estopLatched = true;
      faults |= F_ESTOP;
      state = ST_ESTOP;
      mode = M_IDLE;
      brakeAll();
      sendAck(cmd, 0);
      break;

    case 0x07:                         // 推板舵机（预留）
      sendAck(cmd, 0);
      break;

    case 0x08: {                       // 设置参数 id + float
      if (len < 5) return sendAck(cmd, 2);
      float *pp = paramPtr(d[0]);
      if (!pp) return sendAck(cmd, 2);
      float v; memcpy(&v, d + 1, 4);
      *pp = v;
      saveParams();
      sendAck(cmd, 0);
    } break;

    case 0x09: {                       // 读取参数
      if (len < 1) return sendAck(cmd, 2);
      float *pp = paramPtr(d[0]);
      if (!pp) return sendAck(cmd, 2);
      sendParam(d[0], *pp);
    } break;

    case 0x0A:                         // PING
      sendAck(cmd, 0);
      break;

    case 0x0B:                         // 清零里程 / 航向 / 故障
      odoL = odoR = 0; distAvg = 0; yawDeg = 0;
      lastCntL = cntL; lastCntR = cntR;
      faults = 0; commLost = false;
      if (!estopLatched) state = ST_READY;
      sendAck(cmd, 0);
      break;

    case 0x0C:                         // 解除急停（需按钮已松开）
      if (digitalRead(ESTOP_PIN) == LOW) return sendAck(cmd, 2);
      estopLatched = false;
      faults &= ~F_ESTOP;
      state = ST_READY;
      sendAck(cmd, 0);
      break;

    default:
      sendAck(cmd, 2);
      break;
  }
}

// --- 收帧 ---
enum RxState : uint8_t { RX_AA, RX_55, RX_LEN, RX_SEQ, RX_CMD, RX_DATA, RX_CRC };
RxState rxState = RX_AA;
uint8_t rxLen = 0, rxSeq = 0, rxCmd = 0, rxIdx = 0;
uint8_t rxData[24];
uint8_t rxCrc = 0;
uint8_t crcFailCount = 0;

void pollSerial() {
  for (int budget = 64; budget > 0; --budget) {
#if RESCUE_BLUETOOTH_SPP
    if (RescueSpp::sessionChanged()) {
      rxState = RX_AA;
      crcFailCount = 0;
      stopMotion(estopLatched ? ST_ESTOP : ST_READY);
    }
    int value = RescueSpp::readByte();
#else
    int value = PROTO.read();
#endif
    if (value < 0) break;
    uint8_t b = (uint8_t)value;
    switch (rxState) {
      case RX_AA:   if (b == 0xAA) rxState = RX_55; break;
      case RX_55:   rxState = (b == 0x55) ? RX_LEN : RX_AA; break;
      case RX_LEN:
        if (b > 24) { rxState = RX_AA; break; }
        rxLen = b; rxState = RX_SEQ; break;
      case RX_SEQ:  rxSeq = b; rxState = RX_CMD; break;
      case RX_CMD:  rxCmd = b; rxIdx = 0;
                    rxState = (rxLen == 0) ? RX_CRC : RX_DATA; break;
      case RX_DATA:
        rxData[rxIdx++] = b;
        if (rxIdx >= rxLen) rxState = RX_CRC;
        break;
      case RX_CRC: {
        uint8_t buf[28];
        buf[0] = rxLen; buf[1] = rxSeq; buf[2] = rxCmd;
        memcpy(buf + 3, rxData, rxLen);
        uint8_t calc = crc8(buf, 3 + rxLen);
        if (calc == b) {
          crcFailCount = 0;
          lastRxMs = millis();
          commLost = false;
          faults &= ~(uint8_t)F_COMM;
          handleCommand(rxCmd, rxData, rxLen);
        } else {
          if (++crcFailCount > 5) { faults |= F_CRC; }
        }
        rxState = RX_AA;
      } break;
    }
  }
}

// ============================ 11. 控制 ============================
float rampTo(float cur, float goal, float maxStep) {
  if (goal > cur) return min(goal, cur + maxStep);
  return max(goal, cur - maxStep);
}

void controlStep() {
  unsigned long now = millis();
  float dt = (now - lastCtrlMs) / 1000.0f;
  lastCtrlMs = now;
  if (dt <= 0 || dt > 0.5f) dt = CTRL_MS / 1000.0f;

  // --- 采样 ---
  long cL, cR;
  noInterrupts();
  cL = cntL; cR = cntR;
  interrupts();
  long dL = cL - lastCntL, dR = cR - lastCntR;
  lastCntL = cL; lastCntR = cR;

  float cpm = countsPerMM();
  vL = dL / cpm / dt;
  vR = dR / cpm / dt;
  odoL += dL / cpm;
  odoR += dR / cpm;
  distAvg = (odoL + odoR) * 0.5f;
  yawDeg = (odoR - odoL) / P.wheel_base * (180.0f / 3.1415926f);

  // --- 急停优先 ---
  if (estopLatched) { brakeAll(); state = ST_ESTOP; return; }

  // --- 通信超时 ---
  if (now - lastRxMs > COMM_TIMEOUT && !commLost) {
    commLost = true;
    faults |= F_COMM;
    stopMotion(ST_READY);
    sendEvent(0x02, 0);
  }

  // --- 模式计算 ---
  float goalL = 0, goalR = 0;

  switch (mode) {
    case M_IDLE:
      goalL = goalR = 0;
      break;

    case M_VEL:
      goalL = vCmdL;
      goalR = vCmdR;
      break;

    case M_DIST: {
      float err = cmdTargetDist - distAvg;
      float v = P.kp_pos * err;
      v = constrain(v, -P.max_speed, P.max_speed);
      // 最后 30 mm 限速，防止冲过
      if (fabs(err) < 30.0f) {
        v = constrain(v, -120.0f, 120.0f);
        if (fabs(v) < 50.0f && fabs(err) > 4.0f) v = (err > 0 ? 50.0f : -50.0f);
      }
      // 里程同步
      float dOdo = odoL - odoR;
      syncInteg += dOdo * dt;
      syncInteg = constrain(syncInteg, -800.0f, 800.0f);
      float corr = constrain(P.ksync_p * dOdo + P.ksync_i * syncInteg, -60.0f, 60.0f);
      goalL = v - corr;
      goalR = v + corr;

      if (fabs(err) < 4.0f) {
        stopMotion(ST_READY);
        sendEvent(0x01, 0);
        goalL = goalR = 0;
      }
      break;
    }

    case M_TURN: {
      float errDeg = cmdTargetYaw - yawDeg;
      float w = constrain(P.kp_turn * errDeg, -90.0f, 90.0f);   // deg/s
      float vr = w * (3.1415926f / 180.0f) * (P.wheel_base * 0.5f);
      goalL = -vr;
      goalR =  vr;
      if (fabs(errDeg) < 2.0f) {
        stopMotion(ST_READY);
        sendEvent(0x01, 1);
        goalL = goalR = 0;
      }
      break;
    }
  }

  // --- 斜坡 ---
  float step = P.accel * dt;
  tgtL = rampTo(tgtL, goalL, step);
  tgtR = rampTo(tgtR, goalR, step);

  // --- 速度环 ---
  pwmL = (int)pidL.update(tgtL, vL, dt, P.kp_v, P.ki_v, P.kd_v);
  pwmR = (int)pidR.update(tgtR, vR, dt, P.kp_v, P.ki_v, P.kd_v);

  // --- 堵转 ---
  bool stall = (abs(pwmL) > 110 && fabs(vL) < 15.0f) ||
               (abs(pwmR) > 110 && fabs(vR) < 15.0f);
  if (stall && mode != M_IDLE) {
    if (stallSince == 0) stallSince = now;
    if (now - stallSince > 800) {
      faults |= F_STALL;
      stopMotion(ST_FAULT);
      sendEvent(0x03, 0);
    }
  } else {
    stallSince = 0;
  }

  // --- 命令超时 ---
  if ((mode == M_DIST || mode == M_TURN) && now - cmdStartMs > cmdTimeoutMs) {
    stopMotion(ST_READY);
    sendEvent(0x04, 0);
  }

  // --- 输出 ---
  if (mode == M_IDLE) {
    brakeAll();
  } else {
    setMotor(0, AIN1, AIN2, pwmL);
    setMotor(1, BIN1, BIN2, pwmR);
  }
}

// ============================ 12. 初始化 ============================
void setup() {
  Serial.begin(115200);                                  // USB：调试日志
#if !RESCUE_BLUETOOTH_SPP
  PROTO.begin(115200, SERIAL_8N1, PROTO_RX, PROTO_TX);    // UART2：对接树莓派
#endif
  delay(100);

  pinMode(E1A, INPUT); pinMode(E1B, INPUT);
  pinMode(E2A, INPUT); pinMode(E2B, INPUT);
  attachInterrupt(digitalPinToInterrupt(E1A), isrL_A, CHANGE);
  attachInterrupt(digitalPinToInterrupt(E1B), isrL_B, CHANGE);
  attachInterrupt(digitalPinToInterrupt(E2A), isrR_A, CHANGE);
  attachInterrupt(digitalPinToInterrupt(E2B), isrR_B, CHANGE);

  pinMode(AIN1, OUTPUT); pinMode(AIN2, OUTPUT);
  pinMode(BIN1, OUTPUT); pinMode(BIN2, OUTPUT);
  pinMode(LED_PIN, OUTPUT);
  pinMode(ESTOP_PIN, INPUT_PULLUP);

#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttachChannel(PWMA, 20000, 8, 0);
  ledcAttachChannel(PWMB, 20000, 8, 1);
#else
  ledcSetup(0, 20000, 8); ledcAttachPin(PWMA, 0);
  ledcSetup(1, 20000, 8); ledcAttachPin(PWMB, 1);
#endif

  brakeAll();
#if RESCUE_BLUETOOTH_SPP
  if (!RescueSpp::begin(ESTOP_PIN)) {
    Serial.println("Bluetooth SPP startup failed");
    for (;;) delay(1000);  // Motors are braked.
  }
#endif
  loadParams();

  lastRxMs = millis();
  lastCtrlMs = millis();
  lastStatusMs = millis();
  lastCntL = cntL; lastCntR = cntR;
  state = ST_READY;

  Serial.println();
  Serial.println("=== 电控固件 v3.0 ===");
  Serial.printf("轮径 %.1f mm  轮距 %.1f mm  counts/mm %.3f\n",
                P.wheel_d, P.wheel_base, countsPerMM());
#if RESCUE_BLUETOOTH_SPP
  Serial.println("Rescue-ESP32 蓝牙 SPP 协议就绪");
#else
  Serial.println("UART2(17/16) 协议就绪 @115200；USB 输出调试日志");
#endif
  sendEvent(0x00, 0);      // 上电事件（0x00 = BOOT）
}

void loop() {
  // 急停按钮
  if (!estopLatched && digitalRead(ESTOP_PIN) == LOW) {
    estopLatched = true;
    faults |= F_ESTOP;
    state = ST_ESTOP;
    mode = M_IDLE;
    brakeAll();
    sendEvent(0x05, 0);
  }

  pollSerial();

  unsigned long now = millis();
  if (now - lastCtrlMs >= CTRL_MS) controlStep();
  if (now - lastStatusMs >= STATUS_MS) { sendStatus(); lastStatusMs = now; }

  // 状态灯
  static unsigned long blinkMs = 0;
  bool on = false;
  switch (state) {
    case ST_READY: on = (now / 500) & 1; break;
    case ST_ESTOP:
    case ST_FAULT: on = (now / 80) & 1;  break;
    default:       on = true;            break;
  }
  digitalWrite(LED_PIN, on);
}
