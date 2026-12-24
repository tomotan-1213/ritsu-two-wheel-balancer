// ファームの制御計算（control/）を Python（sim/core.py の ctypes）から呼ぶための窓口。
// 実機でモータへ出す値と同じく、不感帯の補償をかけた出力も返す。
#include "control.h"
#include <math.h>

struct Ctrl {
  Balancer b;
  Params p;
};

extern "C" {
Ctrl* ctrl_new() { return new Ctrl(); }
void ctrl_free(Ctrl* c) { delete c; }
void ctrl_reset(Ctrl* c) { Params keep = c->p; *c = Ctrl(); c->p = keep; }
int ctrl_set(Ctrl* c, const char* name, float v) { return set_param(c->p, name, v) ? 1 : 0; }
float ctrl_get(Ctrl* c, const char* name) { return get_param(c->p, name); }
void ctrl_defaults(Ctrl* c) { reset_params(c->p); }
void ctrl_command(Ctrl* c, int cmd) {
  if (cmd == 1) c->b.start();
  if (cmd == 2) c->b.stop();
}
float ctrl_tilt(float fwd, float up) { return tilt_from_accel(fwd, up); }
int ctrl_limit_count() { return kLimitCount; }
const char* ctrl_limit(int i, float* lo, float* hi) {
  *lo = kLimits[i].lo;
  *hi = kLimits[i].hi;
  return kLimits[i].name;
}
// out: [傾き, 目標の傾き, 左の出力, 右の出力, 位置, 左の補償後, 右の補償後, 外乱, 傾きの基準のずれ]。戻り値は状態（State）
int ctrl_step(Ctrl* c, float acc_angle, float rate, float speed, float battery, float dt, float yaw_rate, float drive,
              float turn, float enc_pos, float* out) {
  Outputs o = c->b.step(Inputs{acc_angle, rate, speed, battery, dt, yaw_rate, drive, turn, enc_pos}, c->p);
  if (o.offset_rate != 0) c->p.offset = fmaxf(-10.0f, fminf(10.0f, c->p.offset + o.offset_rate * dt));   // 呼ぶ側の仕事: offset_rate を offset に足す
  out[0] = o.angle;
  out[1] = o.target;
  out[2] = o.u_left;
  out[3] = o.u_right;
  out[4] = o.position;
  out[5] = apply_deadband(o.u_left, c->p.deadband);
  out[6] = apply_deadband(o.u_right, c->p.deadband);
  if (o.u_left == 0 && o.u_right == 0) out[5] = out[6] = 0;   // 止めるときは補償を足さない
  out[7] = o.disturbance;
  out[8] = o.bias;
  return (int)o.state;
}
}
