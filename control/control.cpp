#include "control.h"
#include "kalman_gains.h"
#include <math.h>
#include <string.h>

const Range kLimits[] = {
    {"kp", 0, 1},     {"ki", 0, 10},    {"kd", 0, 0.1f},  {"vkp", 0, 50},
    {"vki", 0, 50},   {"offset", -10, 10}, {"deadband", 0, 0.5f}, {"alpha", 0.8f, 0.999f},
    {"mode", 0, 1},   {"lq_ang", 0, 2}, {"lq_rate", 0, 0.1f}, {"lq_pos", 0, 50}, {"lq_vel", 0, 50},
    {"turn_kp", 0, 0.01f}, {"lq_int", 0, 10},   // lq_int は片輪モデルで約 15 から不安定（design/lqr_design.py --offset-rate）
    {"kf", 0, kKalmanModelCount + kDobModelCount},
};
const int kLimitCount = sizeof(kLimits) / sizeof(kLimits[0]);

static float* field(Params& p, const char* n) {
  if (!strcmp(n, "kp")) return &p.kp;
  if (!strcmp(n, "ki")) return &p.ki;
  if (!strcmp(n, "kd")) return &p.kd;
  if (!strcmp(n, "vkp")) return &p.vkp;
  if (!strcmp(n, "vki")) return &p.vki;
  if (!strcmp(n, "offset")) return &p.offset;
  if (!strcmp(n, "deadband")) return &p.deadband;
  if (!strcmp(n, "alpha")) return &p.alpha;
  if (!strcmp(n, "mode")) return &p.mode;
  if (!strcmp(n, "lq_ang")) return &p.lq_ang;
  if (!strcmp(n, "lq_rate")) return &p.lq_rate;
  if (!strcmp(n, "lq_pos")) return &p.lq_pos;
  if (!strcmp(n, "lq_vel")) return &p.lq_vel;
  if (!strcmp(n, "turn_kp")) return &p.turn_kp;
  if (!strcmp(n, "lq_int")) return &p.lq_int;
  if (!strcmp(n, "kf")) return &p.kf;
  return nullptr;
}

static bool* flag(Params& p, const char* n) {
  if (!strcmp(n, "imu_flip")) return &p.imu_flip;
  if (!strcmp(n, "motor_flip_l")) return &p.motor_flip_l;
  if (!strcmp(n, "motor_flip_r")) return &p.motor_flip_r;
  if (!strcmp(n, "enc_flip_l")) return &p.enc_flip_l;
  if (!strcmp(n, "enc_flip_r")) return &p.enc_flip_r;
  return nullptr;
}

bool set_param(Params& p, const char* name, float v) {
  if (isnan(v)) return false;
  if (bool* b = flag(p, name)) { *b = v != 0; return true; }
  for (int i = 0; i < kLimitCount; i++) {
    if (!strcmp(kLimits[i].name, name)) {
      if (v < kLimits[i].lo || v > kLimits[i].hi) return false;
      if (!strcmp(name, "mode") && v != 0 && v != 1) return false;   // 0 か 1 だけ
      if (!strcmp(name, "kf") && v != floorf(v)) return false;   // 整数だけ
      *field(p, name) = v;
      return true;
    }
  }
  return false;
}

float get_param(const Params& p, const char* name, bool* ok) {
  Params& q = const_cast<Params&>(p);
  float* f = field(q, name);
  bool* b = flag(q, name);
  if (ok) *ok = f || b;
  return f ? *f : b ? (*b ? 1.0f : 0.0f) : 0.0f;
}

void reset_params(Params& p) {
  float mode = p.mode;
  p = Params{};
  p.mode = mode;
}

float tilt_from_accel(float ay, float az) {
  // 前に倒れると重力の向きが -y 側へ回る（control.h の向きの約束）
  return -atan2f(ay, az) * 57.29578f;
}

float TiltFilter::update(float acc_angle, float rate, float dt, float alpha) {
  if (!ready) { angle = acc_angle; ready = true; return angle; }
  angle = alpha * (angle + rate * dt) + (1 - alpha) * acc_angle;
  return angle;
}

// 予測と補正の 1 周期。状態の最初の 5 つの並びは Kalman と DisturbanceObserver で同じ
template <int N, class Model>
static void kalman_update(float (&s)[N], bool& ready, const Model& m, float u, float acc, float rate, float pos) {
  if (!ready) {   // 最初は測定値から始める
    for (float& v : s) v = 0;
    s[0] = acc; s[1] = rate; s[2] = pos; s[4] = acc;
    ready = true;
    return;
  }
  float p[N];
  for (int i = 0; i < N; i++) {   // 予測 p = A·s + B·u
    p[i] = m.B[i] * u;
    for (int j = 0; j < N; j++) p[i] += m.A[i][j] * s[j];
  }
  // 測定値とのずれ（加速度の傾きは、見かけの傾きとセンサ内蔵フィルタ込みで予測した 5 番目と比べる）
  const float e[3] = {acc - p[4], rate - p[1], pos - p[2]};
  for (int i = 0; i < N; i++) s[i] = p[i] + m.L[i][0] * e[0] + m.L[i][1] * e[1] + m.L[i][2] * e[2];
}

void Kalman::step(int model, float u, float acc, float rate, float pos) {
  kalman_update(s, ready, kKalmanModels[model], u, acc, rate, pos);
}

void DisturbanceObserver::step(int model, float u, float acc, float rate, float pos) {
  kalman_update(s, ready, kDobModels[model], u, acc, rate, pos);
  s[5] = fmaxf(-kMaxDisturbance, fminf(kMaxDisturbance, s[5]));
  s[6] = fmaxf(-kMaxBias, fminf(kMaxBias, s[6]));
}

float apply_deadband(float u, float db) {
  if (u > 1) u = 1;
  if (u < -1) u = -1;
  if (fabsf(u) < 1e-4f) return 0;
  float mag = db + (1 - db) * fabsf(u);
  return u > 0 ? mag : -mag;
}

Outputs Balancer::step(const Inputs& in, const Params& p) {
  float sign = p.imu_flip ? -1.0f : 1.0f;
  float angle = filter_.update(sign * in.acc_angle, sign * in.rate, in.dt, p.alpha);
  elapsed_ += in.dt;
  float u_prev = u_prev_;
  u_prev_ = 0;   // 下で出力を決めたら入れ直す（止める・待つときは 0 のまま）
  // offset が動いたら（lq_int・手での変更）、推定した傾き（offset からの値）も同じだけずらし、出力に今と同じくすぐ効かせる
  float d_off = p.offset - kf_offset_;
  kf_offset_ = p.offset;
  static_assert(sizeof(kalman_) / sizeof(kalman_[0]) == kKalmanModelCount, "kalman_ の数を kalman_gains.h に合わせる");
  for (int k = 0; k < kKalmanModelCount; k++) {
    kalman_[k].s[0] -= d_off;
    kalman_[k].s[4] -= d_off;
    kalman_[k].step(k, u_prev, sign * in.acc_angle - p.offset, sign * in.rate, in.enc_pos);
  }
  static_assert(sizeof(dob_) / sizeof(dob_[0]) == kDobModelCount, "dob_ の数を kalman_gains.h に合わせる");
  for (int k = 0; k < kDobModelCount; k++) {
    dob_[k].s[6] -= d_off;   // 本当の釣り合い角は変わらないので、offset が動いた分はずれの側で受ける
    dob_[k].s[4] -= d_off;
    dob_[k].step(k, u_prev, sign * in.acc_angle - p.offset, sign * in.rate, in.enc_pos);
  }

  Outputs o{};
  o.angle = angle;
  o.state = State::Waiting;

  bool low_bat = in.battery_v > 0.5f && in.battery_v < kLowBattery;
  if (stopped_ || low_bat || elapsed_ < kStartDelay) {
    running_ = false;
    arm_timer_ = 0;
    reset_integrators();
    o.state = stopped_ ? State::Stopped : low_bat ? State::LowBattery : State::Waiting;
    return o;
  }
  if (fabsf(angle) > kFallDeg) {
    running_ = false;
    arm_timer_ = 0;
    reset_integrators();
    o.state = State::Fallen;
    return o;
  }
  if (!running_) {  // 起き上がらせて kArmDeg 以内に kArmTime 秒いたら始める
    arm_timer_ = fabsf(angle) < kArmDeg ? arm_timer_ + in.dt : 0;
    if (arm_timer_ < kArmTime) {
      o.state = State::Waiting;
      return o;
    }
    running_ = true;
    reset_integrators();
    pos0_ = in.enc_pos;
    for (int k = 0; k < kDobModelCount; k++) {   // 手で支えた・持ち上げた間に推定した外乱を持ち越さない
      dob_[k].ready = false;
      dob_[k].step(k, 0, sign * in.acc_angle - p.offset, sign * in.rate, in.enc_pos);
    }
  }

  position_ += in.speed * in.dt;
  o.position = position_;
  o.state = State::Running;

  int kf = (int)lroundf(p.kf);
  const DisturbanceObserver* dob = kf > kKalmanModelCount ? &dob_[kf - kKalmanModelCount - 1] : nullptr;
  const float* est = dob ? dob->s : kf > 0 ? kalman_[kf - 1].s : nullptr;
  if (p.mode == 1 && est) {   // カルマンフィルタの推定値で置き換える（位置は立ち始めからの進み）
    position_ = est[2] - pos0_;
    o.position = position_;
  }

  if (p.mode == 1) {
    // 前後の指令: 速さを少しずつ変え（kDriveAccel）、それを積分した位置を目標にする
    float drive = fmaxf(-kMaxDrive, fminf(kMaxDrive, in.drive));
    float dv = kDriveAccel * in.dt;
    v_ref_ += fmaxf(-dv, fminf(dv, drive - v_ref_));
    // 状態フィードバック: 4 つの量（目標とのずれ）にそれぞれゲインをかけて足す（ゲインは design/lqr_design.py）
    float ang = angle - p.offset, rate = sign * in.rate, speed = in.speed;
    if (est) {
      ang = est[0];
      rate = est[1];
      speed = est[3];
    }
    // 押されて目標から離れたら、目標のほうを機体へ寄せる。元の位置・速さへ無理に戻すと出力を使い切って倒れる
    v_ref_ = fmaxf(speed - kMaxSpeedError, fminf(speed + kMaxSpeedError, v_ref_));
    x_ref_ += v_ref_ * in.dt;
    x_ref_ = fmaxf(position_ - kMaxPosError, fminf(position_ + kMaxPosError, x_ref_));
    if (dob) {
      o.disturbance = dob->s[5];
      o.bias = dob->s[6];
      ang -= kLeanPerU * o.disturbance;   // 外乱を打ち消す力の反動と釣り合う傾きを目標にする
    }
    float u = p.lq_ang * ang + p.lq_rate * rate + p.lq_pos * (position_ - x_ref_) + p.lq_vel * (speed - v_ref_) + o.disturbance;
    u_prev_ = fmaxf(-1.0f, fminf(1.0f, u));
    // 曲がる: 指令の分をそのまま足し（kTurnFF）、ジャイロで測った旋回速度のずれを turn_kp で詰める
    float turn = fmaxf(-kMaxTurn, fminf(kMaxTurn, in.turn));
    float ut = kTurnFF * turn + p.turn_kp * (turn - in.yaw_rate);
    o.target = p.offset;
    // 位置のずれを積分して基準を動かす。前後の指令の間は目標の位置が動くので積分しない
    // 外乱オブザーバは基準のずれも自分で推定するので、二重に補正しない
    if (!dob && p.lq_int > 0 && in.drive == 0 && v_ref_ == 0) o.offset_rate = -p.lq_int * (position_ - x_ref_);
    o.u_left = u - ut;    // 左に曲がるときは右の車輪を速く
    o.u_right = u + ut;
    return o;
  }

  // 外側: 速度と位置のずれから目標の傾き（流れていく向きと逆に傾ける）
  float target = p.offset - (p.vkp * in.speed + p.vki * position_);
  if (target > kTargetLimit) target = kTargetLimit;
  if (target < -kTargetLimit) target = -kTargetLimit;

  // 内側: 傾きの PID（D は角速度をそのまま使い、目標の変化で跳ねないようにする）
  float err = angle - target;
  integ_ += err * in.dt;
  float imax = p.ki > 0 ? 0.5f / p.ki : 0;  // I の寄与は出力 0.5 まで
  if (integ_ > imax) integ_ = imax;
  if (integ_ < -imax) integ_ = -imax;
  float u = p.kp * err + p.ki * integ_ + p.kd * sign * in.rate;

  o.target = target;
  o.u_left = o.u_right = u;
  u_prev_ = fmaxf(-1.0f, fminf(1.0f, u));
  return o;
}
