// 制御計算の単体テスト（PC 上で動く。ctest --test-dir build）
#include <unity.h>
#include <math.h>
#include "control.h"
#include <initializer_list>

void setUp() {}
void tearDown() {}

// 式の確かめに使う素の値（傾きの基準 0・推定や積分を切る・PID 制御）。機体の初期値そのものは test_defaults_* で見る
static Params plain() {
  Params p;
  p.mode = p.offset = p.lq_int = p.kf = 0;
  p.turn_kp = 0.0005f;
  p.deadband = 0.08f;
  return p;
}

static Inputs upright(float acc = 0, float rate = 0, float speed = 0) { return Inputs{acc, rate, speed, 3.9f, 0.005f}; }

// 起動の待ち時間と、起こしてからの待ち時間を過ぎるまで回す
static Outputs run_until_armed(Balancer& b, const Params& p) {
  Outputs o{};
  for (int i = 0; i < 1000 && o.state != State::Running; i++) o = b.step(upright(), p);
  return o;
}

void test_tilt_from_accel() {
  TEST_ASSERT_FLOAT_WITHIN(0.01, 0, tilt_from_accel(0, 1));
  // 前に 30 度倒れると、重力は y の負の向きに sin30 だけ出る
  TEST_ASSERT_FLOAT_WITHIN(0.01, 30, tilt_from_accel(-0.5f, 0.866f));
  TEST_ASSERT_FLOAT_WITHIN(0.01, -30, tilt_from_accel(0.5f, 0.866f));
}

void test_filter_follows_gyro_and_converges_to_accel() {
  TiltFilter f;
  TEST_ASSERT_FLOAT_WITHIN(1e-4, 10, f.update(10, 0, 0.005f, 0.98f));  // 最初は加速度の値
  for (int i = 0; i < 2000; i++) f.update(0, 0, 0.005f, 0.98f);        // 静止していれば加速度の値へ寄る
  TEST_ASSERT_FLOAT_WITHIN(0.01, 0, f.angle);
  for (int i = 0; i < 200; i++) f.update(0, 10, 0.005f, 1.0f);        // ジャイロだけなら積分（10 度/秒 x 1 秒）
  TEST_ASSERT_FLOAT_WITHIN(0.01, 10, f.angle);
}

void test_waits_after_boot_then_arms() {
  Balancer b;
  Params p = plain();
  Outputs o = b.step(upright(), p);
  TEST_ASSERT_EQUAL(State::Waiting, o.state);
  TEST_ASSERT_EQUAL_FLOAT(0, o.u_left);
  int n = 1;
  while (o.state != State::Running && n < 1000) { o = b.step(upright(), p); n++; }
  TEST_ASSERT_EQUAL(State::Running, o.state);
  // 起動 2 秒 + 起こしてから 0.5 秒 = 2.5 秒 = 500 回前後
  TEST_ASSERT_INT_WITHIN(3, 500, n);
}

void test_falls_and_stops_motor() {
  Balancer b;
  Params p = plain();
  run_until_armed(b, p);
  Outputs o{};
  for (int i = 0; i < 2000; i++) o = b.step(upright(60), p);   // 60 度に倒れたまま
  TEST_ASSERT_EQUAL(State::Fallen, o.state);
  TEST_ASSERT_EQUAL_FLOAT(0, o.u_left);
  TEST_ASSERT_EQUAL_FLOAT(0, o.u_right);
  // 起こせばまた始まる
  for (int i = 0; i < 2000 && o.state != State::Running; i++) o = b.step(upright(0), p);
  TEST_ASSERT_EQUAL(State::Running, o.state);
}

void test_leaning_forward_drives_forward() {
  Balancer b;
  Params p = plain();
  run_until_armed(b, p);
  Outputs o = b.step(upright(3, 0), p);
  TEST_ASSERT_TRUE(o.u_left > 0);
  p.imu_flip = true;   // 前後逆に付けたら向きも逆
  Balancer b2;
  run_until_armed(b2, p);
  o = b2.step(upright(3, 0), p);
  TEST_ASSERT_TRUE(o.u_left < 0);
}

void test_moving_forward_sets_backward_target() {
  Balancer b;
  Params p = plain();
  run_until_armed(b, p);
  Outputs o = b.step(upright(0, 0, 0.2f), p);
  TEST_ASSERT_TRUE(o.target < 0);
  for (int i = 0; i < 10000; i++) o = b.step(upright(0, 0, 1.0f), p);   // 速く流れ続けても目標は上限まで
  TEST_ASSERT_FLOAT_WITHIN(1e-4, -Balancer::kTargetLimit, o.target);
}

void test_stop_button_and_low_battery() {
  Balancer b;
  Params p = plain();
  run_until_armed(b, p);
  b.stop();
  Outputs o = b.step(upright(3), p);
  TEST_ASSERT_EQUAL(State::Stopped, o.state);
  TEST_ASSERT_EQUAL_FLOAT(0, o.u_left);
  b.start();
  o = run_until_armed(b, p);
  TEST_ASSERT_EQUAL(State::Running, o.state);
  Inputs low = upright(3);
  low.battery_v = 3.1f;
  o = b.step(low, p);
  TEST_ASSERT_EQUAL(State::LowBattery, o.state);
  TEST_ASSERT_EQUAL_FLOAT(0, o.u_left);
}

void test_param_limits() {
  Params p = plain();
  TEST_ASSERT_TRUE(set_param(p, "kp", 0.1f));
  TEST_ASSERT_EQUAL_FLOAT(0.1f, p.kp);
  TEST_ASSERT_FALSE(set_param(p, "kp", 5.0f));      // 範囲外は受け付けず、値も変えない
  TEST_ASSERT_EQUAL_FLOAT(0.1f, p.kp);
  TEST_ASSERT_FALSE(set_param(p, "kp", NAN));
  TEST_ASSERT_FALSE(set_param(p, "nothing", 1));
  TEST_ASSERT_TRUE(set_param(p, "motor_flip_l", 1));
  TEST_ASSERT_TRUE(p.motor_flip_l);
  bool ok;
  TEST_ASSERT_EQUAL_FLOAT(0.1f, get_param(p, "kp", &ok));
  TEST_ASSERT_TRUE(ok);
}

void test_deadband() {
  TEST_ASSERT_EQUAL_FLOAT(0, apply_deadband(0, 0.1f));
  TEST_ASSERT_FLOAT_WITHIN(1e-4, 0.1f + 0.9f * 0.5f, apply_deadband(0.5f, 0.1f));
  TEST_ASSERT_FLOAT_WITHIN(1e-4, -1, apply_deadband(-3, 0.1f));
}

// 簡単な倒立振子のモデルで、初期のゲインのまま立ち続けるかを見る（実機の代わりではない、符号と桁の確認）
// 3 秒目に傾きを push_rad だけ急に足し（押された代わり）、10 秒後の傾きと位置を返す
struct SimResult { float th, x; State state; float offset; };
static SimResult simulate(Params p, float push_rad, float drive = 0, int steps = 2000) {
  // 剛体の振子: 角加速度 = (g sinθ - a cosθ) / l、l = 慣性 / (質量 x 重心の高さ)。
  // l は約 50 mm（胴体を一様な箱とみた見積もり）。
  // design/params.json の機体では 54 mm。design/lqr_design.py は 37〜60 mm で安定を確かめている
  const float g = 9.81f, l = 0.050f;
  const float r = 0.0215f, wheel_vmax = 1.87f;  // 車輪の半径、出力 1 での速度（3V 10:1 の 780 rpm を 3.2 V で回した値）
  // 時定数 = 速さ / 最大の加速度。2 個 x 停動トルク 0.085 kg·cm（MG12E.pdf の 3V 10:1 を 3.2 V に換算）/ 半径 / 146 g で 5.3 m/s²
  const float tau = 0.35f;
  const float m_per_count = 2 * 3.14159265f * r / 280;   // エンコーダは車輪 1 回転 280 カウント
  Balancer b;
  float th = 0, om = 0, v = 0, x = 0, dt = 0.005f, speed = 0;
  long prev_count = 0;
  Outputs o{};
  for (int i = 0; i < steps; i++) {
    float acc_angle = th * 57.29578f, rate = om * 57.29578f;
    if (i == 600) th += push_rad;
    long count = lroundf(floorf(x / m_per_count));          // エンコーダの粗さ（差から速さを出してならす）
    speed += 0.3f * ((count - prev_count) * m_per_count / dt - speed);
    prev_count = count;
    o = b.step(Inputs{acc_angle, rate, speed, 3.9f, dt, 0, i >= 800 && i < 1400 ? drive : 0, 0, count * m_per_count}, p);   // 4〜7 秒目に前後の指令
    p.offset = fmaxf(-10, fminf(10, p.offset + o.offset_rate * dt));   // 呼ぶ側の仕事: offset_rate を offset に足す
    float u = fmaxf(-1, fminf(1, o.u_left));
    float a = (u * wheel_vmax - v) / tau;    // 車輪の加速度
    v += a * dt;
    x += v * dt;
    float alpha = (g * sinf(th) - a * cosf(th)) / l;   // 台車の加速度で振子が戻る
    om += alpha * dt;
    th += om * dt;
    if (fabsf(th) > 1.2f) break;   // 床に当たった（シミュレーションには床が無いので、ここで止める）
  }
  return SimResult{th, x, o.state, p.offset};
}

static void assert_recovers(const Params& p, float push_deg) {
  SimResult s = simulate(p, push_deg / 57.29578f);
  TEST_ASSERT_EQUAL(State::Running, s.state);
  TEST_ASSERT_TRUE(fabsf(s.th) < 0.05f);   // 3 度以内
  TEST_ASSERT_TRUE(fabsf(s.x) < 0.2f);     // 20 cm 以内
}

void test_closed_loop_pid() {
  Params p = plain();
  assert_recovers(p, 3);
  assert_recovers(p, 10);
}

void test_closed_loop_state_feedback() {
  Params p = plain();
  p.mode = 1;
  assert_recovers(p, 3);
  assert_recovers(p, 10);
  // ゲインを 0 にすると倒れる（シミュレーションに制御の効果が表れていることの確認）
  p.lq_ang = p.lq_rate = p.lq_pos = p.lq_vel = 0;
  TEST_ASSERT_EQUAL(State::Fallen, simulate(p, 3 / 57.29578f).state);
}

// カルマンフィルタ: 両輪・片輪モデルとも、ずれた所から始めても、止まっている測定値に推定が寄る
void test_kalman_converges() {
  for (int model = 0; model < 4; model++) {
    Kalman k;
    k.step(model, 0, 2, 0, 0.01f);   // 最初は測定値（傾き 2 度、位置 1 cm）から
    k.s[1] = 20;                     // 傾きの角速度もずらす
    for (int i = 0; i < 2000; i++) k.step(model, 0, 0, 0, 0);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 0, k.s[0]);
    TEST_ASSERT_FLOAT_WITHIN(0.1f, 0, k.s[1]);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0, k.s[2]);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 0, k.s[3]);
  }
}

// kf = 0 ならカルマンフィルタは出力に効かない（エンコーダの位置を変えても同じ）。kf の値は 0〜8 の整数だけ
void test_kalman_off_and_limits() {
  Params p = plain();
  p.mode = 1;
  Balancer b1, b2;
  run_until_armed(b1, p);
  run_until_armed(b2, p);
  Inputs a = upright(2, 5, 0.1f), c = a;
  c.enc_pos = 0.3f;
  TEST_ASSERT_EQUAL_FLOAT(b1.step(a, p).u_left, b2.step(c, p).u_left);
  TEST_ASSERT_TRUE(set_param(p, "kf", 2));
  TEST_ASSERT_FALSE(set_param(p, "kf", 1.5f));
  TEST_ASSERT_FALSE(set_param(p, "kf", 9));
  TEST_ASSERT_EQUAL_FLOAT(2, p.kf);
}

// 簡単なシミュレーション（設計に使った運動方程式とは違う式）でも、カルマンフィルタを入れて 3 度・10 度から立ち直る
void test_closed_loop_kalman() {
  for (int kf = 1; kf <= 8; kf++) {
    Params p = plain();
    p.mode = 1;
    p.kf = kf;
    assert_recovers(p, 3);
    assert_recovers(p, 10);
  }
}

// 坂のシミュレーション。モータの反動が胴体に返る式（上の簡単な式には無い）で、値は設計と同じ（design/params.json）。
// th は鉛直から、x は坂に沿って前が +。3 秒目から 2 秒かけて slope_deg の上り坂にする。60 秒後の様子を返す（推定の最も遅い時定数は約 14 秒）
struct SlopeResult { Outputs o; float th_deg, x, x_max; };
static SlopeResult simulate_slope(int kf, float slope_deg, float offset = 0) {
  const float g = 9.81f, M = 0.151f, h = 0.0237f, J = 1.092e-4f, mw = 0.01435f, Iw = 4.194e-6f, r = 0.02195f;
  const float stall = 2 * 0.008336f, w0 = 1.87f / r, dt = 0.005f;
  const int sub = 10;
  Params p = plain();
  p.mode = 1;
  p.kf = kf;
  p.offset = offset;
  Balancer b;
  float th = 0, om = 0, x = 0, v = 0, x_max = 0, prev = 0, speed = 0;
  Outputs o{};
  for (int i = 0; i < 12000; i++) {
    float al = slope_deg / 57.29578f * fmaxf(0, fminf(1, (i * dt - 3) / 2));
    speed += 0.3f * ((x - prev) / dt - speed);
    prev = x;
    o = b.step(Inputs{th * 57.29578f, om * 57.29578f, speed, 3.9f, dt, 0, 0, 0, x}, p);
    float u = fmaxf(-1, fminf(1, o.u_left));
    if (o.state != State::Running) { om = v = 0; if (o.state == State::Fallen) break; continue; }   // 手で支えている
    for (int k = 0; k < sub; k++) {
      float tau = stall * (u - (v / r - om) / w0);
      float a11 = M + mw + Iw / (r * r), a12 = M * h * cosf(th + al), a22 = J + M * h * h;
      float f1 = tau / r - (M + mw) * g * sinf(al) + M * h * sinf(th + al) * om * om, f2 = M * g * h * sinf(th) - tau;
      float det = a11 * a22 - a12 * a12;
      v += (a22 * f1 - a12 * f2) / det * dt / sub;
      om += (a11 * f2 - a12 * f1) / det * dt / sub;
      x += v * dt / sub;
      th += om * dt / sub;
    }
    x_max = fmaxf(x_max, fabsf(x));
  }
  return SlopeResult{o, th * 57.29578f, x, x_max};
}

// 外乱オブザーバ: 上り・下り 10 度の坂で止まり、推定した外乱が「全質量·g·r·sin(坂) / 停動トルク」に寄る
void test_disturbance_slope() {
  for (int kf = 7; kf <= 8; kf++) {
    for (float slope : {10.0f, -10.0f}) {
      SlopeResult s = simulate_slope(kf, slope);
      float need = 0.16535f * 9.81f * 0.02195f * sinf(slope / 57.29578f) / (2 * 0.008336f);
      TEST_ASSERT_EQUAL(State::Running, s.o.state);
      TEST_ASSERT_FLOAT_WITHIN(0.03f, need, s.o.disturbance);
      TEST_ASSERT_FLOAT_WITHIN(0.03f, need, s.o.u_left);
      TEST_ASSERT_FLOAT_WITHIN(1.0f, slope * 1.01f, s.th_deg);   // 坂の上へ、坂とほぼ同じ角度だけ傾く
      TEST_ASSERT_TRUE(fabsf(s.x) < 0.02f);
      TEST_ASSERT_TRUE(s.x_max < 0.1f);
      TEST_ASSERT_TRUE(s.x_max < simulate_slope(6, slope).x_max);   // kf 6 より流れない
    }
  }
}

// 傾きの基準が 2 度ずれていても、推定したずれ b で補って元の場所に立つ。offset は動かさない
void test_disturbance_bias() {
  SlopeResult s = simulate_slope(7, 0, 2);
  TEST_ASSERT_EQUAL(State::Running, s.o.state);
  TEST_ASSERT_TRUE(fabsf(s.x) < 0.02f);
  TEST_ASSERT_TRUE(s.o.bias < -0.5f);   // 測定した傾き − offset = −2 度の側へ
  Params p = plain();
  p.mode = 1;
  p.kf = 7;
  p.lq_int = 2;
  Balancer b;
  run_until_armed(b, p);
  Outputs o{};
  for (int i = 0; i < 100; i++) o = b.step(upright(0, 0, 0.2f), p);
  TEST_ASSERT_EQUAL_FLOAT(0, o.offset_rate);
}

// 車輪が進み続ける（持ち上げた）と外乱の推定が増えるが頭打ちになり、立て直すと 0 から始まる
void test_disturbance_limit_and_reset() {
  Params p = plain();
  p.mode = 1;
  p.kf = 8;
  Balancer b;
  run_until_armed(b, p);
  Inputs in = upright(3, 0);
  float peak = 0;
  for (int i = 0; i < 4000; i++) {
    in.enc_pos += 0.5f * 0.005f * (i < 2000 ? 1 : -1);
    Outputs o = b.step(in, p);
    peak = fmaxf(peak, fabsf(o.disturbance));
    TEST_ASSERT_TRUE(fabsf(o.disturbance) <= DisturbanceObserver::kMaxDisturbance);
    TEST_ASSERT_TRUE(fabsf(o.bias) <= DisturbanceObserver::kMaxBias);
  }
  TEST_ASSERT_TRUE(peak > 0.1f);
  b.stop();
  b.step(in, p);
  b.start();
  in.acc_angle = 0;
  Outputs o{};
  for (int i = 0; i < 1000 && o.state != State::Running; i++) o = b.step(in, p);
  TEST_ASSERT_EQUAL(State::Running, o.state);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 0, o.disturbance);
}

void test_state_feedback_signs() {
  Params p = plain();
  p.mode = 1;
  Balancer b;
  run_until_armed(b, p);
  TEST_ASSERT_TRUE(b.step(upright(3, 0), p).u_left > 0);       // 前に傾いたら前へ出る
  Balancer b2;
  run_until_armed(b2, p);
  // 前へ流れているときは、いったん前へ強く出て後ろへ傾ける（PID の外側と同じ向き）
  TEST_ASSERT_TRUE(b2.step(upright(0, 0, 0.2f), p).u_left > 0);
  p.lq_ang = p.lq_rate = p.lq_pos = p.lq_vel = 0;
  Balancer b3;
  run_until_armed(b3, p);
  TEST_ASSERT_EQUAL_FLOAT(0, b3.step(upright(3, 10, 0.2f), p).u_left);   // ゲインが 0 なら出力も 0
}

// 位置のずれを積分して傾きの基準を動かす: 前へ流れたら基準を下げ、0 なら動かさず、前後の指令の間は積分しない
void test_offset_rate() {
  Params p = plain();
  p.mode = 1;
  Balancer b;
  run_until_armed(b, p);
  TEST_ASSERT_EQUAL_FLOAT(0, b.step(upright(0, 0, 0.2f), p).offset_rate);   // lq_int = 0 なら動かさない
  p.lq_int = 2;
  Outputs o{};
  for (int i = 0; i < 100; i++) o = b.step(upright(0, 0, 0.1f), p);       // 0.5 秒前へ流れた（目標を寄せ始める上限の内側）
  TEST_ASSERT_TRUE(o.offset_rate < 0);
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, -p.lq_int * o.position, o.offset_rate);
  Inputs in = upright(0, 0, 0.2f);
  in.drive = 0.1f;
  TEST_ASSERT_EQUAL_FLOAT(0, b.step(in, p).offset_rate);
  TEST_ASSERT_FALSE(set_param(p, "lq_int", 11));
  TEST_ASSERT_TRUE(set_param(p, "lq_int", 2));
}

// 片寄りの補正の閉ループ: 基準が本当の釣り合いから 1 度ずれていても、lq_int を入れると基準が寄り、位置のずれも戻る
void test_offset_rate_closed_loop() {
  Params p = plain();
  p.mode = 1;
  p.offset = 1;   // シミュレーションの釣り合いは 0 度
  SimResult off = simulate(p, 0, 0, 12000);
  TEST_ASSERT_EQUAL(State::Running, off.state);
  TEST_ASSERT_TRUE(fabsf(off.x) > 0.03f);   // 補正なしでは位置がずれたまま
  p.lq_int = 2;
  SimResult on = simulate(p, 0, 0, 12000);  // 60 秒
  TEST_ASSERT_EQUAL(State::Running, on.state);
  TEST_ASSERT_FLOAT_WITHIN(0.3f, 0, on.offset);   // 基準が釣り合いの 0 度に寄る
  TEST_ASSERT_TRUE(fabsf(on.x) < 0.01f);          // 位置のずれも 1 cm 以内に戻る
  p.offset = 2;                                   // 位置のずれが上限を超える片寄り: 寄せられた目標の位置で止まる
  on = simulate(p, 0, 0, 12000);
  TEST_ASSERT_EQUAL(State::Running, on.state);
  TEST_ASSERT_FLOAT_WITHIN(0.3f, 0, on.offset);
  TEST_ASSERT_TRUE(fabsf(on.x) < 0.1f);
  p.lq_int = 10;                                  // 範囲の上限でも倒れない
  TEST_ASSERT_EQUAL(State::Running, simulate(p, 3 / 57.29578f, 0, 12000).state);
}

void test_drive_and_turn() {
  Params p = plain();
  p.mode = 1;
  // 4〜7 秒目に前へ 0.2 m/s の指令: 立ったまま約 0.6 m 進んで止まる
  SimResult s = simulate(p, 0, 0.2f);
  TEST_ASSERT_EQUAL(State::Running, s.state);
  TEST_ASSERT_TRUE(fabsf(s.th) < 0.05f);
  TEST_ASSERT_FLOAT_WITHIN(0.15f, 0.6f, s.x);
  // 左旋回の指令なら右の車輪を速く。曲がっていればそのぶん差を減らす
  Balancer b;
  run_until_armed(b, p);
  Inputs in = upright();
  in.turn = 90;
  Outputs o = b.step(in, p);
  TEST_ASSERT_TRUE(o.u_right > o.u_left);
  float diff = o.u_right - o.u_left;
  in.yaw_rate = 90;
  o = b.step(in, p);
  TEST_ASSERT_TRUE(o.u_right - o.u_left < diff);
  in.turn = 1e6f;   // 上限で切る
  in.yaw_rate = 0;
  o = b.step(in, p);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 2 * (Balancer::kTurnFF + p.turn_kp) * Balancer::kMaxTurn, o.u_right - o.u_left);
  // PID 制御では前後・旋回の指令を使わない
  Params q = plain();
  Balancer b2;
  run_until_armed(b2, q);
  in = upright();
  in.turn = 90;
  in.drive = 0.3f;
  o = b2.step(in, q);
  TEST_ASSERT_EQUAL_FLOAT(o.u_left, o.u_right);
  TEST_ASSERT_EQUAL_FLOAT(0, o.u_left);
}

// reset_params: 制御のしかただけ残し、左右の向き・傾きの基準も実機で立った値に戻る
void test_reset_restores_robot() {
  Params p = plain();
  p.lq_ang = 0.5f;
  p.kp = 0.2f;
  p.motor_flip_r = p.enc_flip_l = false;
  reset_params(p);
  TEST_ASSERT_EQUAL_FLOAT(0, p.mode);
  TEST_ASSERT_EQUAL_FLOAT(Params{}.lq_ang, p.lq_ang);
  TEST_ASSERT_EQUAL_FLOAT(Params{}.kp, p.kp);
  TEST_ASSERT_TRUE(p.motor_flip_r && p.enc_flip_l && !p.motor_flip_l && !p.enc_flip_r && !p.imu_flip);
  TEST_ASSERT_EQUAL_FLOAT(5.79f, p.offset);
  TEST_ASSERT_EQUAL_FLOAT(6, p.kf);
}

// 初期値はどれも受け付ける範囲の中で、2 つの制御とも 3 度・10 度から立ち直る
void test_defaults_recover() {
  Params d;
  for (int i = 0; i < kLimitCount; i++) TEST_ASSERT_TRUE(set_param(d, kLimits[i].name, get_param(Params{}, kLimits[i].name)));
  for (int mode = 0; mode <= 1; mode++) {
    Params p;
    p.mode = mode;
    p.offset = 0;   // このシミュレーションの釣り合いは 0 度
    assert_recovers(p, 3);
    assert_recovers(p, 10);
  }
}

// 押されて 30 cm 動かされても、元の位置へ戻す分は出力を使い切らない
void test_pushed_away_moves_target() {
  Params p = plain();
  p.mode = 1;
  Balancer b;
  run_until_armed(b, p);
  Outputs o{};
  for (int i = 0; i < 200; i++) {   // 0.3 m/s で 1 秒押される
    o = b.step(upright(0, 0, 0.3f), p);
    TEST_ASSERT_TRUE(o.u_left <= p.lq_pos * Balancer::kMaxPosError + p.lq_vel * Balancer::kMaxSpeedError + 1e-3f);
  }
  for (int i = 0; i < 400; i++) o = b.step(upright(), p);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.3f, o.position);   // 動いた距離そのものは変えない
  TEST_ASSERT_TRUE(fabsf(o.u_left) <= p.lq_pos * Balancer::kMaxPosError + 1e-3f);
}

void test_mode_limits() {
  Params p = plain();
  TEST_ASSERT_TRUE(set_param(p, "mode", 1));
  TEST_ASSERT_EQUAL_FLOAT(1, p.mode);
  TEST_ASSERT_FALSE(set_param(p, "mode", 0.5f));   // 0 か 1 だけ
  TEST_ASSERT_FALSE(set_param(p, "mode", 2));
  TEST_ASSERT_EQUAL_FLOAT(1, p.mode);
  TEST_ASSERT_FALSE(set_param(p, "lq_ang", 3));
  TEST_ASSERT_TRUE(set_param(p, "lq_vel", 10));
  bool ok;
  TEST_ASSERT_EQUAL_FLOAT(10, get_param(p, "lq_vel", &ok));
  TEST_ASSERT_TRUE(ok);
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_tilt_from_accel);
  RUN_TEST(test_filter_follows_gyro_and_converges_to_accel);
  RUN_TEST(test_waits_after_boot_then_arms);
  RUN_TEST(test_falls_and_stops_motor);
  RUN_TEST(test_leaning_forward_drives_forward);
  RUN_TEST(test_moving_forward_sets_backward_target);
  RUN_TEST(test_stop_button_and_low_battery);
  RUN_TEST(test_param_limits);
  RUN_TEST(test_deadband);
  RUN_TEST(test_closed_loop_pid);
  RUN_TEST(test_closed_loop_state_feedback);
  RUN_TEST(test_state_feedback_signs);
  RUN_TEST(test_offset_rate);
  RUN_TEST(test_offset_rate_closed_loop);
  RUN_TEST(test_drive_and_turn);
  RUN_TEST(test_reset_restores_robot);
  RUN_TEST(test_defaults_recover);
  RUN_TEST(test_mode_limits);
  RUN_TEST(test_pushed_away_moves_target);
  RUN_TEST(test_kalman_converges);
  RUN_TEST(test_kalman_off_and_limits);
  RUN_TEST(test_closed_loop_kalman);
  RUN_TEST(test_disturbance_slope);
  RUN_TEST(test_disturbance_bias);
  RUN_TEST(test_disturbance_limit_and_reset);
  return UNITY_END();
}
