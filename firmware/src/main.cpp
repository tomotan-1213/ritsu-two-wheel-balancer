// 二輪倒立振子: 制御（コア1、200 Hz）とブラウザからの調整（コア0、Wi-Fi）
#include <Arduino.h>
#include <functional>
#include <cstddef>
#include <Wire.h>
#include <WiFi.h>
#include <ESPmDNS.h>
#include <Preferences.h>
#include <ESPAsyncWebServer.h>
#include <ArduinoJson.h>
#include <ESP32Encoder.h>
#include <SparkFun_LSM6DSV16X.h>
#include "config.h"
#include "control.h"
#include "imu_begin.h"
#include "page.h"
#if __has_include("secrets.h")
#include "secrets.h"
#else
#warning "secrets.h がありません。secrets.example.h の値で作ります（機体の Wi-Fi だけを使います）"
#include "secrets.example.h"
#endif

static SparkFun_LSM6DSV16X imu;
static ESP32Encoder enc_l, enc_r;
static Balancer balancer;
static Preferences prefs;
static AsyncWebServer server(80);
static AsyncWebSocket ws("/ws");

// コアをまたいで使う値（spinlock で守る）
static portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
static Params params;               // ブラウザが変える
static volatile int command = 0;    // 1 = 開始, 2 = 停止
static float drive_cmd = 0, turn_cmd = 0;   // 前後・旋回の指令（状態フィードバックのとき）。ブラウザが押している間 0.1 秒ごとに送る
static uint32_t drive_ms = 0;               // 最後に指令が来た時刻。0.5 秒来なければ 0 に戻す（通信が切れたら止まる）
struct Telemetry { uint32_t ms; float acc_angle, angle, target, u, speed, battery, disturbance, bias, yaw; State state; uint32_t loop_us; };
static Telemetry telemetry;
static bool imu_ok = false;

// ---------- モータ ----------
#if ESP_ARDUINO_VERSION_MAJOR >= 3
static void pwm_setup(int pin, int) { ledcAttach(pin, PWM_FREQ, PWM_BITS); }
static void pwm_write(int pin, int, uint32_t d) { ledcWrite(pin, d); }
#else
static void pwm_setup(int pin, int ch) { ledcSetup(ch, PWM_FREQ, PWM_BITS); ledcAttachPin(pin, ch); }
static void pwm_write(int, int ch, uint32_t d) { ledcWrite(ch, d); }
#endif

static void motor(int en_pin, int ch, int ph_pin, float u) {
  digitalWrite(ph_pin, u < 0 ? HIGH : LOW);
  pwm_write(en_pin, ch, (uint32_t)(fminf(fabsf(u), 1.0f) * MOTOR_MAX_DUTY * ((1 << PWM_BITS) - 1)));
}

static void motors(float ul, float ur, const Params& p) {
  ul = apply_deadband(ul, p.deadband) * (p.motor_flip_l ? -1 : 1);
  ur = apply_deadband(ur, p.deadband) * (p.motor_flip_r ? -1 : 1);
  if (ul == 0 && ur == 0) {  // 止めるときは補償を足さない
    motor(PIN_MOT_L_EN, 0, PIN_MOT_L_PH, 0);
    motor(PIN_MOT_R_EN, 1, PIN_MOT_R_PH, 0);
    return;
  }
  motor(PIN_MOT_L_EN, 0, PIN_MOT_L_PH, ul);
  motor(PIN_MOT_R_EN, 1, PIN_MOT_R_PH, ur);
}

// ---------- 制御（コア1） ----------
static void control_task(void*) {
  const TickType_t period = pdMS_TO_TICKS(1000 / CONTROL_HZ);
  const float dt = 1.0f / CONTROL_HZ;
  const float m_per_count = PI * WHEEL_DIAMETER_M / COUNTS_PER_WHEEL_REV;
  TickType_t last = xTaskGetTickCount();
  int64_t prev_l = enc_l.getCount(), prev_r = enc_r.getCount();
  float fwd = 0, up = 1, gx = 0, gy = 0, speed = 0, battery = 0, enc_pos = 0, yaw = 0;
  sfe_lsm_data_t acc, gyro;

  for (;;) {
    vTaskDelayUntil(&last, period);
    uint32_t t_start = micros();
    Params p;
    portENTER_CRITICAL(&mux);
    p = params;
    int cmd = command;
    command = 0;
    bool fresh = millis() - drive_ms < 500;
    float drive = fresh ? drive_cmd : 0, turn = fresh ? turn_cmd : 0;
    portEXIT_CRITICAL(&mux);
    if (cmd == 1) balancer.start();
    if (cmd == 2) balancer.stop();

    if (imu_ok && imu.checkStatus()) {
      imu.getAccel(&acc);   // mg
      imu.getGyro(&gyro);   // mdps
      // IMU は基板ごと縦に立てて付ける: IMU の x = 右、y = 上、z = 後ろ
      fwd = -acc.zData / 1000.0f;   // 前向きの成分
      up = acc.yData / 1000.0f;     // 上向きの成分
      gx = gyro.xData / 1000.0f;
      gy = gyro.yData / 1000.0f;   // IMU の y = 上なので、上から見て左回りが +
    }
    // 前に倒れる向きは x 軸まわりの負の回転なので符号を反転する
    float acc_angle = tilt_from_accel(fwd, up);
    float rate = -gx;

    yaw += gy * dt;   // 曲がった角度の合計 [度]（表示用。制御には使わない）

    int64_t cl = enc_l.getCount(), cr = enc_r.getCount();
    float vl = (cl - prev_l) * m_per_count / dt * (p.enc_flip_l ? -1 : 1);
    float vr = (cr - prev_r) * m_per_count / dt * (p.enc_flip_r ? -1 : 1);
    prev_l = cl;
    prev_r = cr;
    speed += 0.3f * ((vl + vr) / 2 - speed);   // ばらつきをならす
    enc_pos += (vl + vr) / 2 * dt;               // エンコーダの位置（カルマンフィルタが使う。ならさない）

    float bv = analogReadMilliVolts(PIN_BATTERY) * BATTERY_DIVIDER / 1000.0f;
    battery = battery == 0 ? bv : battery + 0.01f * (bv - battery);

    Outputs o = balancer.step(Inputs{acc_angle, rate, speed, battery, dt, gy, drive, turn, enc_pos}, p);
    if (!imu_ok) o.u_left = o.u_right = 0;
    motors(o.u_left, o.u_right, p);
    if (o.offset_rate != 0) {   // 位置のずれを積分して傾きの基準を動かす（調整画面の［保存］で残る）
      portENTER_CRITICAL(&mux);
      params.offset = fmaxf(-10.0f, fminf(10.0f, params.offset + o.offset_rate * dt));   // kLimits の offset の範囲
      portEXIT_CRITICAL(&mux);
    }

    portENTER_CRITICAL(&mux);
    telemetry = Telemetry{millis(), acc_angle, o.angle, o.target, o.u_left, speed, battery, o.disturbance, o.bias, yaw, imu_ok ? o.state : State::Stopped, micros() - t_start};
    portEXIT_CRITICAL(&mux);
  }
}

// ---------- 保存 ----------
static constexpr uint32_t PARAMS_VERSION = 4;   // Params の並びを変えたら増やす
static void load_params() {
  prefs.begin("pendulum", true);
  uint32_t ver = prefs.getUInt("ver", 0);
  size_t len = prefs.getBytesLength("p");
  if (ver == PARAMS_VERSION && len == sizeof(Params)) prefs.getBytes("p", &params, sizeof(Params));
  // 版 2 の保存は lq_int の手前までと同じ並び。そこだけ読み、lq_int は初期値のまま
  else if (ver == 2 && len == offsetof(Params, lq_int)) prefs.getBytes("p", &params, len);
  // 版 3 の保存は kf の手前まで。kf は初期値（0 = 切る）のまま
  else if (ver == 3 && len == offsetof(Params, kf)) prefs.getBytes("p", &params, len);
  prefs.end();
}
static void save_params() {
  Params p;
  portENTER_CRITICAL(&mux);
  p = params;
  portEXIT_CRITICAL(&mux);
  prefs.begin("pendulum", false);
  prefs.putUInt("ver", PARAMS_VERSION);
  prefs.putBytes("p", &p, sizeof(Params));
  prefs.end();
}

// ---------- ブラウザとのやりとり ----------
static const char* kParamNames[] = {"kp", "ki", "kd", "vkp", "vki", "offset", "deadband", "alpha",
                                    "mode", "lq_ang", "lq_rate", "lq_pos", "lq_vel", "turn_kp",
                                    "imu_flip", "motor_flip_l", "motor_flip_r", "enc_flip_l", "enc_flip_r", "lq_int", "kf"};

static String params_json() {
  JsonDocument d;
  Params p;
  portENTER_CRITICAL(&mux);
  p = params;
  portEXIT_CRITICAL(&mux);
  for (const char* n : kParamNames) d["params"][n] = get_param(p, n);
  for (int i = 0; i < kLimitCount; i++) {
    d["limits"][kLimits[i].name][0] = kLimits[i].lo;
    d["limits"][kLimits[i].name][1] = kLimits[i].hi;
  }
  String s;
  serializeJson(d, s);
  return s;
}

// 返事の送り先（ブラウザの WebSocket か、USB の線）
using Reply = std::function<void(const String&)>;
static bool serial_active = false;   // USB の線から一度でも話しかけられたら、様子も USB へ流す

static void broadcast(const String& s) {
  ws.textAll(s);
  if (serial_active) Serial.println(s);
}

static void on_message(const Reply& reply, const char* text) {
  JsonDocument d;
  if (deserializeJson(d, text)) return;
  if (d["set"].is<const char*>()) {
    const char* name = d["set"];
    float v = d["v"] | NAN;
    portENTER_CRITICAL(&mux);
    // 立っている間に制御のしかたを変えると出力が跳ぶので断る（保存と同じ）
    bool busy = strcmp(name, "mode") == 0 && telemetry.state == State::Running;
    bool ok = !busy && set_param(params, name, v);
    portEXIT_CRITICAL(&mux);
    JsonDocument r;
    r["ack"] = name;
    r["ok"] = ok;
    if (busy) r["why"] = "running";
    String s;
    serializeJson(r, s);
    reply(s);
    if (!ok) reply(params_json());   // 受け付けなかったら今の値に戻させる
    return;
  }
  if (d["drive"].is<float>() || d["turn"].is<float>()) {
    float v = d["drive"] | 0.0f, w = d["turn"] | 0.0f;
    if (isnan(v) || isnan(w)) return;
    portENTER_CRITICAL(&mux);
    drive_cmd = v;   // 上限は Balancer が切る
    turn_cmd = w;
    drive_ms = millis();
    portEXIT_CRITICAL(&mux);
    return;
  }
  const char* cmd = d["cmd"] | "";
  if (!strcmp(cmd, "start")) command = 1;
  else if (!strcmp(cmd, "stop")) command = 2;
  else if (!strcmp(cmd, "save")) {
    // フラッシュに書く間は制御も一瞬止まるので、立っている間は保存しない
    portENTER_CRITICAL(&mux);
    bool running = telemetry.state == State::Running;
    portEXIT_CRITICAL(&mux);
    if (running) { reply("{\"saved\":false}"); return; }
    save_params();
    reply("{\"saved\":true}");
  }
  else if (!strcmp(cmd, "defaults")) {
    portENTER_CRITICAL(&mux);
    reset_params(params);
    portEXIT_CRITICAL(&mux);
    broadcast(params_json());
  }
}

static void on_ws(AsyncWebSocket*, AsyncWebSocketClient* client, AwsEventType type, void* arg, uint8_t* data, size_t len) {
  if (type == WS_EVT_CONNECT) {
    client->text(params_json());
  } else if (type == WS_EVT_DATA) {
    auto* info = (AwsFrameInfo*)arg;
    if (info->final && info->index == 0 && info->len == len && info->opcode == WS_TEXT && len < 256) {
      char buf[256];
      memcpy(buf, data, len);
      buf[len] = 0;
      on_message([client](const String& s) { client->text(s); }, buf);
    }
  }
}

static constexpr uint32_t WIFI_RETRY_MS = 15000;   // 家の Wi-Fi に入れていないとき、入り直す間隔
static uint32_t wifi_try_ms = 0;
static bool wifi_up = false;

static void wifi_connected() {
  Serial.printf("Wi-Fi につながりました: http://%s/ または http://pendulum.local/\n", WiFi.localIP().toString().c_str());
  MDNS.end();
  MDNS.begin("pendulum");
}

static void start_wifi() {
  // 自分の Wi-Fi をいつも出す。家の Wi-Fi は PC からの調整用
  WiFi.mode(WIFI_SSID[0] ? WIFI_AP_STA : WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);
  Serial.printf("Wi-Fi「%s」を出しました: http://%s/\n", AP_SSID, WiFi.softAPIP().toString().c_str());
  MDNS.begin("pendulum");
  if (!WIFI_SSID[0]) return;   // 家の Wi-Fi の名前が空なら、自分の Wi-Fi だけを使う
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  wifi_try_ms = millis();
}

// loop から呼ぶ。家の Wi-Fi から外れていたら WIFI_RETRY_MS ごとに入り直す。
// スマホが直接つながっている間は入り直さない（電波は 1 つなので、探す間スマホとの通信が途切れる）
static void keep_wifi() {
  if (!WIFI_SSID[0]) return;
  static bool paused = false;
  bool up = WiFi.status() == WL_CONNECTED;
  if (up && !wifi_up) wifi_connected();
  wifi_up = up;
  bool pause = !up && WiFi.softAPgetStationNum() > 0;
  if (pause != paused) {
    paused = pause;
    WiFi.setAutoReconnect(!pause);
    if (pause) WiFi.disconnect();
  }
  if (!up && !pause && millis() - wifi_try_ms > WIFI_RETRY_MS) {
    wifi_try_ms = millis();
    WiFi.disconnect();
    WiFi.begin(WIFI_SSID, WIFI_PASS);
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, LOW);   // 電源が入っている印（XIAO のランプは L で点く）
  pinMode(PIN_MOT_L_PH, OUTPUT);
  pinMode(PIN_MOT_R_PH, OUTPUT);
  pwm_setup(PIN_MOT_L_EN, 0);
  pwm_setup(PIN_MOT_R_EN, 1);
  motors(0, 0, params);
  analogReadResolution(12);

  Wire.begin(PIN_SDA, PIN_SCL, 400000);
  imu_ok = imu_begin(imu);
  if (imu_ok) {
    imu.deviceReset();
    while (!imu.getDeviceReset()) delay(1);
    imu.enableBlockDataUpdate();
    imu.setAccelDataRate(LSM6DSV16X_ODR_AT_480Hz);
    imu.setAccelFullScale(LSM6DSV16X_4g);
    imu.setGyroDataRate(LSM6DSV16X_ODR_AT_480Hz);
    imu.setGyroFullScale(LSM6DSV16X_1000dps);
    imu.enableFilterSettling();
    imu.enableAccelLP2Filter();
    imu.setAccelLP2Bandwidth(LSM6DSV16X_XL_STRONG);
  } else {
    Serial.println("IMU が見つかりません。配線（SDA=D10、SCL=D9、3.3V、GND）を確かめてください。モータは止めたままにします");
  }

  ESP32Encoder::useInternalWeakPullResistors = puType::up;
  enc_l.attachFullQuad(PIN_ENC_L_A, PIN_ENC_L_B);
  enc_r.attachFullQuad(PIN_ENC_R_A, PIN_ENC_R_B);

  load_params();
  xTaskCreatePinnedToCore(control_task, "control", 4096, nullptr, configMAX_PRIORITIES - 2, nullptr, 1);

  start_wifi();
  ws.onEvent(on_ws);
  server.addHandler(&ws);
  server.on("/", HTTP_GET, [](AsyncWebServerRequest* r) { r->send(200, "text/html; charset=utf-8", PAGE_HTML); });
  server.begin();
}

// USB の線からの 1 行（ブラウザと同じ JSON）。"hello" には今の値を返す
static void serial_poll() {
  static char line[256];
  static size_t n = 0;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\r') continue;
    if (c != '\n') {
      if (n < sizeof(line) - 1) line[n++] = c;
      continue;
    }
    line[n] = 0;
    n = 0;
    serial_active = true;
    if (!strcmp(line, "hello")) Serial.println(params_json());
    else on_message([](const String& s) { Serial.println(s); }, line);
  }
}

void loop() {
  serial_poll();
  keep_wifi();
  static uint32_t last = 0;
  if (millis() - last >= 1000 / TELEMETRY_HZ) {
    last = millis();
    bool to_ws = ws.count() > 0 && ws.availableForWriteAll();
    if (to_ws || serial_active) {
      Telemetry t;
      portENTER_CRITICAL(&mux);
      t = telemetry;
      portEXIT_CRITICAL(&mux);
      char buf[200];
      snprintf(buf, sizeof(buf), "{\"t\":%lu,\"aa\":%.2f,\"a\":%.2f,\"g\":%.2f,\"u\":%.3f,\"v\":%.3f,\"b\":%.2f,\"d\":%.3f,\"bi\":%.2f,\"y\":%.1f,\"s\":%d,\"imu\":%d,\"us\":%lu}",
               (unsigned long)t.ms, t.acc_angle, t.angle, t.target, t.u, t.speed, t.battery, t.disturbance, t.bias, t.yaw, (int)t.state, imu_ok ? 1 : 0, (unsigned long)t.loop_us);
      if (to_ws) ws.textAll(buf);
      if (serial_active) Serial.println(buf);
    }
    ws.cleanupClients();
  }
  delay(1);
}
