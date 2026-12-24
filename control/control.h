// 倒立振子の制御計算（Arduino に依存しない。PC で単体テストする）
// 角度の向き: 前に倒れる向きが +。モータ出力: 前へ進む向きが +、-1..1（デューティ比）。
#pragma once
#include <stdint.h>

// ブラウザから変えられる値。範囲は kLimits（範囲外は受け付けない）
// 初期値 = 開発に使った機体が立つ値。別の機体では必ず求め直す（docs/porting.md）。reset_params() でもこの値に戻る。
// 状態フィードバック・左右の向き・offset・deadband は、平地の実機で 60 秒 × 2 回立った値
// （kMaxPosError・kMaxSpeedError を入れる前の版）。PID 制御のゲインは計算とシミュレーションだけ
// （design/pid_design.py・sim/defaults.py）で、実機では未確認。値を変えたら sim/defaults.py を通す
struct Params {
  float kp = 0.18f;     // 内側 P [出力/度]
  float ki = 0.3f;      // 内側 I [出力/(度・秒)]
  float kd = 0.005f;   // 内側 D [出力/(度/秒)]
  float vkp = 16.0f;     // 外側 P [度/(m/s)]  速度 → 目標の傾き
  float vki = 12.0f;     // 外側 I [度/m]      位置のずれ → 目標の傾き
  float offset = 5.79f;  // 傾きの基準 [度]（重心の偏りの補正。機体ごとに測る）
  float deadband = 0.06f;  // モータが回り始める出力（静止摩擦の補償）
  float alpha = 0.98f;  // 相補フィルタのジャイロの重み
  // 制御のしかた: 0 = PID 制御（上の kp〜vki）、1 = 状態フィードバック（LQR、下の lq_*）
  float mode = 1;
  // 状態フィードバックのゲイン。u = lq_ang·(傾き − 基準) + lq_rate·角速度 + lq_pos·位置 + lq_vel·速さ
  // 初期値は design/lqr_design.py で計算したもの。今の params.json より少し前の機体パラメータを使ったので、計算し直すと約 1 % 違う
  float lq_ang = 0.35797f;   // [出力/度]
  float lq_rate = 0.013238f;  // [出力/(度/秒)]
  float lq_pos = 6.3727f;    // [出力/m]
  float lq_vel = 7.8773f;    // [出力/(m/s)]
  float turn_kp = 0.0f;    // 旋回速度のずれ → 左右の出力の差 [出力/(度/秒)]（状態フィードバックのときだけ）。実機でジャイロの向きを確かめるまで 0
  bool imu_flip = false;   // IMU を前後逆に付けたとき true
  // 左右の向きは配線で決まる。違うと左右の車輪が逆に回って立てない
  bool motor_flip_l = false, motor_flip_r = true;
  bool enc_flip_l = true, enc_flip_r = false;
  // 状態フィードバックのとき、位置のずれを積分して傾きの基準 offset を動かす速さ [度/(m・秒)]。0 で動かさない。
  // 止まれるのは位置のずれが 0 のときだけなので、offset は本当の釣り合い角に寄る（design/lqr_design.py --offset-rate）。
  float lq_int = 2.0f;
  // 状態フィードバックの 4 つの量をカルマンフィルタで求め直す。0 = 切る（測定値をそのまま使う）、1 = 両輪モデル、
  // 2・3・4 = 片輪モデル（補正の強さ違い。数が大きいほど測定値を信じ、遅れが小さく安定余裕が大きい）。
  // 5・6 = 両輪モデルで補正を強くしたもの（1 は両輪の実機で 2.7 Hz の揺れが出た）。
  // 7・8 = 両輪の外乱オブザーバ（8 の方が推定が速い）。lq_int は使わない。
  // 係数は design/kalman_design.py が kalman_gains.h に書く
  float kf = 6.0f;
};

struct Range { const char* name; float lo, hi; };
// 範囲外のゲインは危険なので受け付けない（set_param が false を返す）
extern const Range kLimits[];
extern const int kLimitCount;
bool set_param(Params& p, const char* name, float value);   // 名前で1つ変える。範囲外・知らない名前は false
float get_param(const Params& p, const char* name, bool* ok = nullptr);
// 左右の向き・傾きの基準も含めて Params の初期値にする。制御のしかただけは今のまま（立っている間に変わると出力が跳ぶ）
void reset_params(Params& p);

// 相補フィルタ: ジャイロの積分と加速度から求めた角度を混ぜる
struct TiltFilter {
  float angle = 0;
  bool ready = false;
  float update(float acc_angle_deg, float rate_dps, float dt, float alpha);
};

// 状態 [傾き − offset 度, 傾きの角速度 度/秒, 位置 m, 速さ m/s, センサ内蔵フィルタを通った加速度の傾き − offset 度] を、
// 機体の運動方程式の予測と測定値の補正で求める（定常のカルマンフィルタ、係数は kalman_gains.h）
struct Kalman {
  float s[5] = {0, 0, 0, 0, 0};
  bool ready = false;
  // model: kKalmanModels の番号（kf − 1）。u は前の周期の出力（補償をかける前）、acc は加速度から求めた傾きから offset を引いたもの
  // （相補フィルタの傾きではない。車体の加速度で乗る見かけの傾きは式に入れてある）、pos はエンコーダの位置
  void step(int model, float u, float acc, float rate, float pos);
};

// 外乱オブザーバ（kf 7・8）: 上の 5 つに [外乱, 傾きの基準のずれ 度] を足して推定する。坂・一定の力に、位置がずれる前に力と傾きで応じる。
// 外乱は出力に換算した、車体を後ろへ押す力（上り坂で +）
struct DisturbanceObserver {
  static constexpr float kMaxDisturbance = 0.6f;   // 約 16 度の坂の分。残りの出力は倒れないために空けておく
  static constexpr float kMaxBias = 5.0f;          // 傾きの基準のずれの上限 [度]
  float s[7] = {0, 0, 0, 0, 0, 0, 0};
  bool ready = false;                              // false にすると、次の step で測定値から始め直す（外乱・ずれは 0）
  void step(int model, float u, float acc, float rate, float pos);   // 引数は Kalman::step と同じ
};

// 加速度 [g] から前後の傾き [度]。IMU は x = 右、y = 前、z = 上の向きで付ける前提
float tilt_from_accel(float ay, float az);

enum class State : uint8_t { Waiting = 0, Running = 1, Fallen = 2, Stopped = 3, LowBattery = 4 };

struct Inputs {
  float acc_angle;   // 加速度から求めた傾き [度]
  float rate;        // 傾きの角速度 [度/秒]
  float speed;       // 車輪の速度（左右の平均）[m/s]
  float battery_v;   // 電池電圧 [V]
  float dt;          // 前回からの時間 [秒]
  // 以下は状態フィードバックのときだけ使う（PID 制御では無視する）
  float yaw_rate = 0;  // 旋回速度（上から見て左回りが +）[度/秒]
  float drive = 0;     // 前後の速さの指令（前が +）[m/s]
  float turn = 0;      // 旋回速度の指令（左回りが +）[度/秒]
  float enc_pos = 0;   // エンコーダの位置（左右の平均、電源を入れてからの積算）[m]。カルマンフィルタだけが使う
};

struct Outputs {
  float angle, target, u_left, u_right, position;   // target は PID のときだけ（状態フィードバックでは傾きの基準）
  float disturbance, bias;   // 外乱オブザーバの推定（出力の単位・度）。kf 7・8 のときだけ、ほかは 0
  float offset_rate;   // 傾きの基準 offset を動かす速さ [度/秒]。呼ぶ側が offset に足す（状態フィードバックで lq_int > 0 のときだけ）
  State state;
};

class Balancer {
 public:
  static constexpr float kFallDeg = 45.0f;      // これ以上傾いたら止める
  static constexpr float kArmDeg = 5.0f;        // この範囲に入って kArmTime 秒たつと始める
  static constexpr float kArmTime = 0.5f;
  static constexpr float kStartDelay = 2.0f;    // 電源を入れてからこの秒数は動かさない
  static constexpr float kTargetLimit = 10.0f;  // 目標の傾きの上限 [度]
  static constexpr float kLowBattery = 3.3f;    // これを下回ったら止める [V]（0 は測っていないとみなす）
  static constexpr float kMaxDrive = 0.3f;      // 前後の速さの指令の上限 [m/s]
  static constexpr float kDriveAccel = 0.5f;    // 速さの指令を変える速さの上限 [m/s²]（急に変えると倒れる）
  // 目標の位置とのずれの上限 [m]。押されてこれより離れたら目標の位置を機体へ寄せる（遠くへ戻ろうとして倒れないため）
  static constexpr float kMaxPosError = 0.08f;
  static constexpr float kMaxSpeedError = 0.2f;   // 目標の速さとのずれの上限 [m/s]。押されて速く動いたら、目標もその速さから kDriveAccel で緩める
  static constexpr float kMaxTurn = 180.0f;     // 旋回速度の指令の上限 [度/秒]
  // 左右に出力 1 の差を付けたときの旋回速度の逆数: 車輪の速さ 1.87 m/s x 2 / 車輪の間 0.0856 m ≒ 43.7 rad/s ≒ 2500 度/秒（今の params.json の 0.0876 m なら約 2450）
  static constexpr float kTurnFF = 1.0f / 2500.0f;

  Outputs step(const Inputs& in, const Params& p);
  void stop() { stopped_ = true; }
  void start() { stopped_ = false; }

 private:
  void reset_integrators() { integ_ = 0; position_ = 0; v_ref_ = 0; x_ref_ = 0; }
  TiltFilter filter_;
  Kalman kalman_[6];       // kKalmanModels の数（kalman_gains.h）。kf を立っている間に切り替えても跳ばないよう、全部いつも回す
  DisturbanceObserver dob_[2];   // kDobModels の数。同じくいつも回す
  float u_prev_ = 0;       // 前の周期の出力（カルマンフィルタの予測に使う）
  float pos0_ = 0;         // 立ち始めたときのエンコーダの位置
  float kf_offset_ = 0;    // カルマンフィルタの傾きが基準にしている offset（offset が動いたら推定もずらす）
  float elapsed_ = 0, arm_timer_ = 0, integ_ = 0, position_ = 0;
  float v_ref_ = 0, x_ref_ = 0;   // 前後の指令を滑らかにした速さと、それを積分した目標の位置
  bool running_ = false, stopped_ = false;
};

// 出力に静止摩擦の補償を足して -1..1 に収める
float apply_deadband(float u, float deadband);

