// 組み立て後の点検（USB でつなぎ、パソコンの画面に結果を出す）。本番のファームとは別に書き込む: pio run -e check -t upload
// 1 秒ごとに 電池の電圧・IMU の傾き・左右のエンコーダを表示する。キー l / r で左 / 右のモータを少しだけ回す。
#include <Arduino.h>
#include <Wire.h>
#include <ESP32Encoder.h>
#include <SparkFun_LSM6DSV16X.h>
#include "config.h"
#include "control.h"
#include "imu_begin.h"

static SparkFun_LSM6DSV16X imu;
static ESP32Encoder enc_l, enc_r;
static bool imu_ok = false;

static void i2c_scan() {
  Serial.println("\n--- I2C（IMU の SDA=D10・SCL=D9）---");
  int found = 0;
  for (uint8_t a = 1; a < 127; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) {
      Serial.printf("  0x%02X に応答あり%s\n", a, (a == 0x6A || a == 0x6B) ? "（IMU）" : a == 0x7E ? "（I3C 用の番地。異常ではない）" : "");
      if (a == 0x6A || a == 0x6B) {
        // WHO_AM_I（0x0F）は 0x70 が正しい。読めなければ、やり取りの途中で線が不安定
        Wire.beginTransmission(a);
        Wire.write(0x0F);
        int e = Wire.endTransmission(false);
        int n = Wire.requestFrom((int)a, 1);
        int v = n == 1 ? Wire.read() : -1;
        Serial.printf("    型番のレジスタ: %s0x%02X（正しくは 0x70）、送信の結果 %d\n", v < 0 ? "読めない " : "", v & 0xFF, e);
      }
      found++;
    }
  }
  if (found) return;
  Serial.println("  応答なし");
  // IMU の基板のプルアップ（10k、ジャンパ J1 をつないだとき）は、電気が来ていれば内部のプルダウンに勝って H になる
  Wire.end();
  pinMode(PIN_SDA, INPUT_PULLDOWN);
  pinMode(PIN_SCL, INPUT_PULLDOWN);
  delay(5);
  int sda = digitalRead(PIN_SDA), scl = digitalRead(PIN_SCL);
  Serial.printf("  線の電圧: SDA %s・SCL %s\n", sda ? "H" : "L", scl ? "H" : "L");
  if (!sda && !scl) Serial.println("  → 両方 L: IMU の基板のジャンパ J1 がつながっていない（プルアップなし）か、IMU に電気が来ていない（3V3・GND の線）");
  else if (!sda || !scl) Serial.printf("  → %s だけ L: その線がつながっていない\n", sda ? "SCL" : "SDA");
  // XIAO の内部プルアップで引き上げても L なら GND とショート、H なら線が切れている（IMU の抵抗まで届いていない）
  if (!digitalRead(PIN_SDA) && digitalRead(PIN_SCL)) {
    // IMU がやり取りの途中で止まり SDA を握っているなら、SCL を 9 回動かすと放す
    pinMode(PIN_SDA, INPUT_PULLUP);
    pinMode(PIN_SCL, OUTPUT_OPEN_DRAIN);
    for (int i = 0; i < 9 && !digitalRead(PIN_SDA); i++) {
      digitalWrite(PIN_SCL, LOW); delayMicroseconds(10);
      digitalWrite(PIN_SCL, HIGH); delayMicroseconds(10);
    }
    pinMode(PIN_SCL, INPUT_PULLDOWN);
    Serial.printf("  SCL を 9 回動かした後の SDA: %s\n", digitalRead(PIN_SDA) ? "H → IMU が SDA を握って止まっていた（i で探し直す）" : "L のまま");
  }
  for (int pin : {PIN_SDA, PIN_SCL}) {
    if (digitalRead(pin)) continue;
    pinMode(pin, INPUT_PULLUP);
    delay(5);
    Serial.printf("  %s を XIAO の中で引き上げると %s → %s\n", pin == PIN_SDA ? "SDA（D10）" : "SCL（D9）", digitalRead(pin) ? "H" : "L",
                  digitalRead(pin) ? "XIAO から IMU までの線が切れている" : "GND（または L の何か）とつながっている");
  }
  Wire.begin(PIN_SCL, PIN_SDA, 100000);   // 入れ違いを試す
  Wire.beginTransmission(0x6A);
  bool a = Wire.endTransmission() == 0;
  Wire.beginTransmission(0x6B);
  bool b = Wire.endTransmission() == 0;
  if (a || b) Serial.println("  → SDA と SCL を入れ替えると応答あり: 2 本の線が入れ違っている");
  Wire.end();
  Wire.begin(PIN_SDA, PIN_SCL, 100000);
}

static void imu_setup() {
  imu_ok = imu_begin(imu);
  if (!imu_ok) { Serial.println("  IMU を初期化できません"); return; }
  imu.deviceReset();
  while (!imu.getDeviceReset()) delay(1);
  imu.enableBlockDataUpdate();
  imu.setAccelDataRate(LSM6DSV16X_ODR_AT_120Hz);
  imu.setAccelFullScale(LSM6DSV16X_4g);
  imu.setGyroDataRate(LSM6DSV16X_ODR_AT_120Hz);
  imu.setGyroFullScale(LSM6DSV16X_1000dps);
  Serial.println("  IMU OK");
}

static void motor_raw(int en_pin, int ph_pin, float u) {
  digitalWrite(ph_pin, u < 0 ? HIGH : LOW);
  ledcWrite(en_pin, (uint32_t)(fabsf(u) * ((1 << PWM_BITS) - 1)));
}

// 片方のモータを前・後ろに 0.4 秒ずつ回し、エンコーダの動きを表示する
static void motor_test(const char* name, int en_pin, int ph_pin, ESP32Encoder& enc) {
  Serial.printf("\n--- %sのモータ（車輪を浮かせておく）---\n", name);
  for (float u : {0.5f, -0.5f}) {
    int64_t c0 = enc.getCount();
    motor_raw(en_pin, ph_pin, u);
    delay(400);
    motor_raw(en_pin, ph_pin, 0);
    delay(300);
    int64_t d = enc.getCount() - c0;
    Serial.printf("  出力 %+.1f: エンコーダ %+lld カウント%s\n", u, (long long)d,
                  d == 0 ? " → 回らない、またはエンコーダが数えない" : "");
  }
  Serial.println("  2 回で符号が逆なら正しい。回った向きは調整画面の向きの確かめで合わせる");
}

// 両輪を同時に、前へ 3 秒・後ろへ 3 秒回し、左右のエンコーダの動きを表示する
static void both_test() {
  Serial.println("\n--- 両輪: 前へ 3 秒 → 後ろへ 3 秒（車輪を浮かせておく）---");
  for (float u : {0.5f, -0.5f}) {
    int64_t l0 = enc_l.getCount(), r0 = enc_r.getCount();
    motor_raw(PIN_MOT_L_EN, PIN_MOT_L_PH, u);
    motor_raw(PIN_MOT_R_EN, PIN_MOT_R_PH, u);
    delay(3000);
    motor_raw(PIN_MOT_L_EN, PIN_MOT_L_PH, 0);
    motor_raw(PIN_MOT_R_EN, PIN_MOT_R_PH, 0);
    delay(500);
    long long dl = enc_l.getCount() - l0, dr = enc_r.getCount() - r0;
    Serial.printf("  出力 %+.1f: 左 %+lld カウント（%.1f 回転）、右 %+lld カウント（%.1f 回転）\n", u, dl,
                  dl / COUNTS_PER_WHEEL_REV, dr, dr / COUNTS_PER_WHEEL_REV);
  }
  Serial.println("  前と後ろで符号が逆、左右で回転数が近ければ正しい");
}

void setup() {
  Serial.begin(115200);
  pinMode(PIN_MOT_L_PH, OUTPUT);
  pinMode(PIN_MOT_R_PH, OUTPUT);
  ledcAttach(PIN_MOT_L_EN, PWM_FREQ, PWM_BITS);
  ledcAttach(PIN_MOT_R_EN, PWM_FREQ, PWM_BITS);
  motor_raw(PIN_MOT_L_EN, PIN_MOT_L_PH, 0);
  motor_raw(PIN_MOT_R_EN, PIN_MOT_R_PH, 0);
  analogReadResolution(12);
  delay(2000);   // パソコンの画面がつながるのを待つ

  Serial.println("\n=== 組み立ての点検 ===  l: 左のモータ  r: 右のモータ  b: 両輪 3 秒ずつ  s: モータのピンを切り離す  i: IMU を探し直す");
  Wire.begin(PIN_SDA, PIN_SCL, 100000);
  i2c_scan();
  imu_setup();

  ESP32Encoder::useInternalWeakPullResistors = puType::up;
  enc_l.attachFullQuad(PIN_ENC_L_A, PIN_ENC_L_B);
  enc_r.attachFullQuad(PIN_ENC_R_A, PIN_ENC_R_B);
}

// エンコーダの A・B それぞれが何回変わったか（片方の線が切れていると、もう片方だけが変わる）
static const int ENC_PINS[4] = {PIN_ENC_L_A, PIN_ENC_L_B, PIN_ENC_R_A, PIN_ENC_R_B};
static int edges[4], last_level[4] = {-1, -1, -1, -1};

void loop() {
  // 起動して 5 秒後に 1 回だけ両輪を回す（PC がなくても試せるように）
  static bool auto_done = false;
  if (!auto_done && millis() > 5000) { auto_done = true; both_test(); }
  for (int i = 0; i < 4; i++) {
    int v = digitalRead(ENC_PINS[i]);
    if (last_level[i] >= 0 && v != last_level[i]) edges[i]++;
    last_level[i] = v;
  }

  if (Serial.available()) {
    char c = Serial.read();
    if (c == 'l') motor_test("左", PIN_MOT_L_EN, PIN_MOT_L_PH, enc_l);
    if (c == 'r') motor_test("右", PIN_MOT_R_EN, PIN_MOT_R_PH, enc_r);
    if (c == 'b') both_test();
    if (c == 'i') { i2c_scan(); imu_setup(); }
    if (c == 's' || c == 'p') {
      // モータの 4 本を XIAO から切り離す（DRV8835 の入力は中で L に引かれるので、XIAO が原因なら止まる）
      ledcDetach(PIN_MOT_L_EN);
      ledcDetach(PIN_MOT_R_EN);
      const int pins[4] = {PIN_MOT_R_EN, PIN_MOT_R_PH, PIN_MOT_L_EN, PIN_MOT_L_PH};
      const char* names[4] = {"D3 右の速さ（BIN2）", "D4 右の向き（BIN1）", "D5 左の速さ（AIN2）", "D6 左の向き（AIN1）"};
      for (int p : pins) pinMode(p, INPUT);
      delay(20);
      Serial.println("\n--- モータの 4 本を切り離した（止まらなければ配線が原因）---");
      for (int i = 0; i < 4; i++)
        Serial.printf("  %s: %s\n", names[i], digitalRead(pins[i]) ? "H ← 外から H に引かれている（3.3 V か電池とつながっている）" : "L");
    }
  }

  static uint32_t last = 0;
  if (millis() - last < 1000) { delay(1); return; }
  last = millis();

  float bat = analogReadMilliVolts(PIN_BATTERY) * BATTERY_DIVIDER / 1000.0f;
  char tilt[48] = "IMU なし";
  if (imu_ok && imu.checkStatus()) {
    sfe_lsm_data_t acc, gyro;
    imu.getAccel(&acc);
    imu.getGyro(&gyro);
    // 本番と同じ向き: IMU の y = 上、z = 後ろ
    snprintf(tilt, sizeof(tilt), "傾き %+5.1f° 角速度 %+6.1f°/s", tilt_from_accel(-acc.zData / 1000.0f, acc.yData / 1000.0f),
             -gyro.xData / 1000.0f);
  }
  Serial.printf("電池 %.2f V | %s | 左 %lld（A %d・B %d 回） 右 %lld（A %d・B %d 回）\n", bat, tilt,
                (long long)enc_l.getCount(), edges[0], edges[1], (long long)enc_r.getCount(), edges[2], edges[3]);
  for (int& e : edges) e = 0;
}
