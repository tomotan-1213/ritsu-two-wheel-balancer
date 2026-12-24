# 別の機体へ移す手順

制御計算を自分の二輪倒立振子で使うための手順です。ゲインと係数は機体ごとに違うので、**初期値のまま使わず、必ず計算し直してください。**

## 1. 機体パラメータ

`design/params.json` を自分の機体パラメータに書き換えます。

| 名前 | 中身 | 測り方の例 |
|---|---|---|
| `body_mass` | 車輪を除いた質量 [kg] | はかり |
| `body_com_height`・`body_com_y` | 車軸から見た重心の高さ・前後の位置 [m] | CAD、または釣り合う点を探す |
| `body_inertia_pitch`・`body_inertia_yaw` | 重心まわりの慣性（前後に倒れる向き・上から見て回る向き）[kg·m²] | CAD、または直方体で近似した計算 |
| `wheel_mass`・`wheel_inertia` | 車輪 **2 個分**の質量 [kg] と慣性 [kg·m²] | はかりと計算 |
| `wheel_radius`・`wheel_track` | 車輪の半径・左右の間隔 [m] | ノギス |
| `wheel_vmax` | 出力 1 での車輪の速さ [m/s] | 浮かせて回し、エンコーダで測る |
| `stall_torque_per_motor` | 出力 1 での停動トルク、1 個分 [N·m] | モータの資料 |
| `motor_friction` | 静止摩擦 [N·m] | 回り始める出力 × 停動トルク |
| `imu_pos` | 車軸から見た IMU の位置（右・前・上）[m] | ノギス |

## 2. ゲインと係数の計算

1. `python design/lqr_design.py` の出力 4 つを、`control.h` の `lq_ang`・`lq_rate`・`lq_pos`・`lq_vel` に写します。
2. 同じ 4 つを、`design/kalman_design.py` の `REAL` の `False`（両輪）の行にも写します。
3. 加速度センサのフィルタが約 4.8 Hz と違うなら、`kalman_design.py` の `ACC_LP_HZ` を変えます。
4. `python design/kalman_design.py` を実行し、制御計算をビルドし直します。
5. `python sim/make_model.py` と `python sim/defaults.py` で、倒れないことを確かめます。

カルマンフィルタの係数は 200 Hz 用です。別の周期にするなら、`lqr_design.py` の `DT` を変えて計算し直します。`make_model.py` にある胴体の箱の大きさも、床に当たらない寸法に直してください。

`control.h` には、ほかにも機体で変わる値があります。

- `kTurnFF`: 左右の出力の差と旋回速度の換算。`1 / (2 × wheel_vmax / wheel_track × 57.3)` にします（57.3 は rad から度への換算）。
- `kLowBattery`: 出力を止める電池の電圧。初期値の 3.3 V を、使う電池に合わせます。

単体テストには、開発に使った機体の値を書いた所があります。`offset` か `kf` の初期値を変えると、`test_reset_restores_robot` が失敗するので、比べる値も直してください。

## 3. 1 周期の呼び方

5 ms ごとに、次の順で呼びます。`read_*()` と `write_motor()` は機体に合わせて用意します。

```cpp
#include "control.h"
#include <math.h>

Balancer balancer;
Params params;
float speed = 0, enc_pos = 0;

void control_step() {          // 200 Hz で呼ぶ
  const float dt = 0.005f;
  Inputs in{};
  in.acc_angle = tilt_from_accel(read_acc_forward(), read_acc_up());  // [g]
  in.rate = read_gyro_pitch();                 // 前に倒れる向きが + [度/秒]
  in.yaw_rate = read_gyro_yaw();               // 上から見て左回りが + [度/秒]
  float moved = read_wheels_moved();           // 前の周期からの進み、左右の平均 [m]
  speed += 0.3f * (moved / dt - speed);        // エンコーダの粗さをならす
  enc_pos += moved;                            // こちらはならさない
  in.speed = speed;
  in.enc_pos = enc_pos;
  in.battery_v = read_battery();               // 測らないなら 0 [V]
  in.dt = dt;

  Outputs out = balancer.step(in, params);
  params.offset = fmaxf(-10, fminf(10, params.offset + out.offset_rate * dt));

  bool stop = out.u_left == 0 && out.u_right == 0;   // 止めるときは不感帯の補償を加えない
  write_motor(stop ? 0 : apply_deadband(out.u_left, params.deadband),
              stop ? 0 : apply_deadband(out.u_right, params.deadband));
}
```

`motor_flip_*` と `enc_flip_*` は値を持つだけで、制御計算の中では使いません。モータとエンコーダの向きは、`read_wheels_moved()` と `write_motor()` の中で合わせてください。

## 4. 符号の確認

モータの電源を切るか、車輪を浮かせて確かめます。1 つでも逆だと立ちません。

| すること | 正しい結果 |
|---|---|
| 機体を前に傾けて止める | `acc_angle` が + |
| 前へ倒している途中 | `rate` が + |
| 車輪を手で前へ回す | `speed` が +、`enc_pos` が増える |
| 上から見て左へ回す | `yaw_rate` が + |
| 左右のモータに + の出力 | 両輪とも前へ進む向き |

## 5. 実機での調整

1. `kf` = 6、`lq_int` = 0、`turn_kp` = 0 で始めます。
2. 手で支えて釣り合い角を探し、`offset` に入れます。
3. `deadband` を、車輪がちょうど回り始める出力に合わせます。大きすぎると細かく震えます。
4. 立ったら `lq_int` を 2 にします。`offset` がゆっくり寄っていきます。
5. 坂で使うなら、`kf` を 7 か 8 にします。向きのずれも直すなら、`yaw_rate` の向きを確かめてから `turn_kp` を 0.0005 ほどから上げます。

車輪を浮かせたまま動かすと、`lq_int` が `offset` を大きくずらします。浮かせて試した後は、`offset` を戻してください。
