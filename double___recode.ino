/*
 * 双编码器测速  —  ESP32 + D153C + 两个 MG513 带编码器电机
 * 板级包：arduino-esp32 2.0.17
 *
 * 左轮编码器 E1A/E1B → GPIO34/35
 * 右轮编码器 E2A/E2B → GPIO36(VN)/39(VP)
 * 四个都是"只读输入脚"，天生适合中断测速
 *
 * 想手动验证：把 loop 里两个 setMotor 的油门改成 0，
 *             用手转轮子，看串口"累计脉冲"变不变。
 */

// ===== 编码器引脚 =====
#define E1A 34      // 左轮 A相
#define E1B 35      // 左轮 B相
#define E2A 36      // 右轮 A相（板子丝印 VN）
#define E2B 39      // 右轮 B相（板子丝印 VP）

// ===== 电机引脚（和双电机差速代码一致）=====
#define PWMA 25
#define AIN1 26
#define AIN2 27
#define PWM2 32
#define BIN1 33
#define BIN2 14

// ===== 参数（按你的 MG513 实测）=====
#define PPR 1456.0    // 13线 × 28:1 减速 × 4倍频 = 1456 脉冲/圈（输出轴，MG513XP28）
                      // ⚠️ 铭牌"28"即减速比1:28；线数资料有11/13两说，实测最准（见下）
#define SAMPLE_MS 500 // 每 500ms 算一次转速

// 中断里改的变量必须加 volatile
volatile long cntL = 0;   // 左轮累计脉冲
volatile long cntR = 0;   // 右轮累计脉冲

// ---- 中断服务函数：A/B 两相每个跳变都数一次（4倍频），查另一相判方向 ----
// 四倍频方向判据：中断触发时，触发相已是新电平。
//   A 相边沿：A、B 同电平 → +1，不同 → -1
//   B 相边沿：A、B 不同 → +1，相同 → -1（与 A 相相反，因为触发相不同）
// ⚠️ 不能"只看另一相电平"——那样上升沿和下降沿会给出相反符号，一圈下来净计数为 0！
void IRAM_ATTR isrE1A() { if (digitalRead(E1A) == digitalRead(E1B)) cntL++; else cntL--; }
void IRAM_ATTR isrE1B() { if (digitalRead(E1A) != digitalRead(E1B)) cntL++; else cntL--; }
void IRAM_ATTR isrE2A() { if (digitalRead(E2A) == digitalRead(E2B)) cntR++; else cntR--; }
void IRAM_ATTR isrE2B() { if (digitalRead(E2A) != digitalRead(E2B)) cntR++; else cntR--; }

// 统一电机控制：速度 >0 前进，<0 后退，0 刹车
void setMotor(int ch, int in1, int in2, int speed) {
  if (speed > 0) {
    digitalWrite(in1, HIGH); digitalWrite(in2, LOW);  ledcWrite(ch, speed);
  } else if (speed < 0) {
    digitalWrite(in1, LOW);  digitalWrite(in2, HIGH); ledcWrite(ch, -speed);
  } else {
    digitalWrite(in1, LOW);  digitalWrite(in2, LOW);  ledcWrite(ch, 0);
  }
}

void setup() {
  Serial.begin(115200);
  Serial.println("=== 双编码器测速启动 ===");

  // 编码器脚设为输入
  pinMode(E1A, INPUT); pinMode(E1B, INPUT);
  pinMode(E2A, INPUT); pinMode(E2B, INPUT);

  // 四个中断，CHANGE=电平变化就触发（4倍频的关键）
  attachInterrupt(digitalPinToInterrupt(E1A), isrE1A, CHANGE);
  attachInterrupt(digitalPinToInterrupt(E1B), isrE1B, CHANGE);
  attachInterrupt(digitalPinToInterrupt(E2A), isrE2A, CHANGE);
  attachInterrupt(digitalPinToInterrupt(E2B), isrE2B, CHANGE);

  // 电机脚 + 两个独立 PWM 通道
  pinMode(AIN1, OUTPUT); pinMode(AIN2, OUTPUT);
  pinMode(BIN1, OUTPUT); pinMode(BIN2, OUTPUT);
  ledcSetup(0, 20000, 8); ledcAttachPin(PWMA, 0);  // 左轮
  ledcSetup(1, 20000, 8); ledcAttachPin(PWM2, 1);  // 右轮

  // 两轮都以 50% 油门直行（想手转验证就改成 0）
  setMotor(0, AIN1, AIN2, 128);
  setMotor(1, BIN1, BIN2, 128);
}

void loop() {
  static unsigned long last = 0;
  static long lastL = 0, lastR = 0;

  if (millis() - last >= SAMPLE_MS) {
    // 读脉冲时短暂关中断，防止读到一半被改（读两个 long 很快）
    noInterrupts();
    long cL = cntL, cR = cntR;
    interrupts();

    float dL = cL - lastL;   // 这 500ms 内左轮涨了多少脉冲
    float dR = cR - lastR;
    lastL = cL; lastR = cR;

    // 脉冲数 → 转速：脉冲 / 每圈脉冲 / 采样秒数 × 60
    float rpmL = dL / PPR / (SAMPLE_MS / 1000.0) * 60.0;
    float rpmR = dR / PPR / (SAMPLE_MS / 1000.0) * 60.0;

    Serial.print("左轮 RPM: "); Serial.print(rpmL, 1);
    Serial.print("   右轮 RPM: "); Serial.print(rpmR, 1);
    Serial.print("   累计脉冲 L/R: "); Serial.print(cL); Serial.print("/"); Serial.println(cR);

    last = millis();
  }
}
