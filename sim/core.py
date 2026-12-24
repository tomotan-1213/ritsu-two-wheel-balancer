"""物理エンジンの機体と、制御計算（libctrl.so）をつなぐ部分。slope.py・finger.py・defaults.py・plot.py が使う。

実機のファームと同じ順に、200 Hz で IMU とエンコーダを読み、制御を計算してモータへ出す。
"""
import ctypes
import math
import os

import mujoco
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "out")
CONTROL_HZ = 200                       # 実機の制御の周期
COUNTS_PER_REV = 7 * 4 * 10            # 車輪 1 回転のカウント（磁石 7 パルス × 4 逓倍 × ギア比 10）
WHEEL_DIAMETER = 0.0437                # ファームが速さの計算に使う値 [m]
BATTERY_V = 3.9
# IMU の雑音（LSM6DSV16X の資料の雑音より大きめの目安）
ACC_NOISE_G, GYRO_NOISE_DPS, GYRO_BIAS_DPS = 0.003, 0.1, 0.2
# ギアの遊び: 遊びを超えたモータ側と車輪のあいだのばね（車輪の軸で見た値）
GEAR_K = 3.0                           # [N·m/rad]。止まったときのトルクで 0.16° たわむ固さ（周期 0.1 ms で解ける上限の近く）
GEAR_ZETA = 0.5                        # 歯が当たったときの減衰の比


def load_lib(name="libctrl.so"):
    lib = ctypes.CDLL(os.path.join(OUT, name))
    P, F = ctypes.c_void_p, ctypes.c_float
    lib.ctrl_new.restype = P
    for name, args, res in [("ctrl_free", [P], None), ("ctrl_reset", [P], None), ("ctrl_defaults", [P], None),
                            ("ctrl_set", [P, ctypes.c_char_p, F], ctypes.c_int), ("ctrl_get", [P, ctypes.c_char_p], F),
                            ("ctrl_command", [P, ctypes.c_int], None), ("ctrl_tilt", [F, F], F),
                            ("ctrl_limit_count", [], ctypes.c_int),
                            ("ctrl_limit", [ctypes.c_int, ctypes.POINTER(F), ctypes.POINTER(F)], ctypes.c_char_p),
                            ("ctrl_step", [P, F, F, F, F, F, F, F, F, F, ctypes.POINTER(F)], ctypes.c_int)]:
        getattr(lib, name).argtypes = args
        getattr(lib, name).restype = res
    return lib


def tilt_quat(deg):
    """前へ deg 度傾ける回転（前 = +y へ上が倒れる = -x 軸まわり）。"""
    q = np.zeros(4)
    mujoco.mju_axisAngle2Quat(q, np.array([-1.0, 0, 0]), math.radians(deg))
    return q


class Robot:
    def __init__(self, h_scale=1.0, torque_scale=1.0, seed=0, lib=None, backlash_deg=None, acc_lp_hz=None):
        """backlash_deg: ギアの遊び（車輪の軸で見た全幅 [度]）。None で遊びなし（robot.xml）。数値なら robot_backlash.xml を使い、
        モータ側の関節と車輪を遊びを超えたときだけつなぐ。エンコーダはモータ側から読む（実機と同じ）。
        acc_lp_hz: 加速度センサ内蔵フィルタ（実機は約 4.8 Hz）を一次の遅れで入れる。None で入れない。"""
        self.acc_lp = None if acc_lp_hz is None else math.exp(-2 * math.pi * acc_lp_hz / CONTROL_HZ)
        self.acc_f = None
        self.backlash = None if backlash_deg is None else math.radians(backlash_deg) / 2
        self.m = mujoco.MjModel.from_xml_path(os.path.join(OUT, "robot.xml" if self.backlash is None else "robot_backlash.xml"))
        self.d = mujoco.MjData(self.m)
        m = self.m
        self.body = m.body("body").id
        m.body_ipos[self.body][2] *= h_scale                    # 重心の高さ（車軸から）をずらす
        m.actuator_gainprm[:, 0] *= torque_scale                 # モータの力をずらす（逆起電力の傾きも同じ割合）
        m.actuator_biasprm[:, 2] *= torque_scale
        self.lib = lib or load_lib()
        self.c = self.lib.ctrl_new()
        self.rng = np.random.default_rng(seed)
        self.bias = self.rng.normal(0, GYRO_BIAS_DPS)
        enc = "wheel" if self.backlash is None else "rotor"
        self.qr = m.joint(f"{enc}_r").qposadr[0]
        self.ql = m.joint(f"{enc}_l").qposadr[0]
        if self.backlash is not None:   # (モータ側の qpos, dof, 車輪の qpos, dof)
            self.gears = [(m.joint(f"rotor_{s}").qposadr[0], m.joint(f"rotor_{s}").dofadr[0],
                           m.joint(f"wheel_{s}").qposadr[0], m.joint(f"wheel_{s}").dofadr[0]) for s in "rl"]
            self.gear_c = 2 * GEAR_ZETA * math.sqrt(GEAR_K * m.dof_armature[self.gears[0][1]])
        self.substeps = round(1 / CONTROL_HZ / m.opt.timestep)
        self.out = (ctypes.c_float * 9)()
        self.reset()

    def reset(self, tilt_deg=0.0):
        """手で支えて置き直す（制御の待ち時間も最初から）。"""
        mujoco.mj_resetData(self.m, self.d)
        self.d.qpos[3:7] = tilt_quat(tilt_deg)
        mujoco.mj_forward(self.m, self.d)
        self.lib.ctrl_reset(self.c)
        self.hold_pose = self.d.qpos.copy()
        self.held = True
        self.prev = (0, 0)
        self.speed = 0.0
        self.yaw_sum = 0.0               # 曲がった角度の合計 [度]（ジャイロの積算）
        self.acc_f = None

        self.state = 0
        self.u = 0.0
        self.angle = self.target = 0.0
        self.acc_angle = 0.0
        self.release_x = None
        self.drive = self.turn = 0.0     # 前後・旋回の指令（状態フィードバックのとき）
        self.contact = [0, 0]            # 歯が当たっている向き（-1・0・+1）。右・左
        self.hits = 0                    # 歯が離れてから当たった回数（右）

    # ---- 値 ----
    def pitch(self):
        """本当の傾き [度]（前が +）。"""
        R = self.d.xmat[self.body].reshape(3, 3)
        up, axle = R[:, 2], R[:, 0]                          # 胴体の上・車軸（右）の向き（世界の座標）
        fwd = np.cross([0, 0, 1.0], axle)                    # 機体の今の前（向きが回っても前を指す）
        fwd /= np.linalg.norm(fwd)
        return math.degrees(math.atan2(up @ fwd, up[2]))

    def yaw(self):
        """向き [度]（上から見て左回りが +）。"""
        R = self.d.xmat[self.body].reshape(3, 3)
        return math.degrees(math.atan2(-R[0, 1], R[1, 1]))

    def x(self):
        """前への位置 [m]。"""
        return float(self.d.xpos[self.body][1])

    def set(self, name, v):
        return bool(self.lib.ctrl_set(self.c, name.encode(), float(v)))

    def get(self, name):
        return float(self.lib.ctrl_get(self.c, name.encode()))

    def limits(self):
        lo, hi = ctypes.c_float(), ctypes.c_float()
        res = {}
        for i in range(self.lib.ctrl_limit_count()):
            n = self.lib.ctrl_limit(i, ctypes.byref(lo), ctypes.byref(hi)).decode()
            res[n] = [lo.value, hi.value]
        return res

    def push(self, deg):
        """傾きを急に deg 度足す（押された代わり。単体テストのシミュレーションと同じ押し方）。車軸を中心に回す。"""
        q = np.zeros(4)
        mujoco.mju_mulQuat(q, tilt_quat(deg), self.d.qpos[3:7].copy())
        self.d.qpos[3:7] = q
        mujoco.mj_forward(self.m, self.d)

    # ---- 1 周期（5 ms） ----
    def control(self):
        d, lib = self.d, self.lib
        if self.held:   # 支えている間は姿勢を毎回置き直すので、加速度センサは落ちている途中の値になる。静止した値を渡す
            acc_true = d.site("imu").xmat.reshape(3, 3).T @ (-self.m.opt.gravity / 9.81)
            gyro_true = np.zeros(3)
        else:
            acc_true = d.sensor("acc").data / 9.81
            gyro_true = np.degrees(d.sensor("gyro").data)
        acc = acc_true + self.rng.normal(0, ACC_NOISE_G, 3)
        if self.acc_lp is not None:
            self.acc_f = acc if self.acc_f is None else self.acc_lp * self.acc_f + (1 - self.acc_lp) * acc
            acc = self.acc_f
        gyro = gyro_true + self.rng.normal(0, GYRO_NOISE_DPS, 3) + self.bias
        # 実機と同じ: IMU の x = 右、y = 上、z = 後ろ
        fwd, up, gx, gy = -acc[2], acc[1], gyro[0], gyro[1]
        self.acc_angle = lib.ctrl_tilt(fwd, up)
        rate = -gx
        dt = 1 / CONTROL_HZ
        self.yaw_sum += gy * dt
        mpc = math.pi * WHEEL_DIAMETER / COUNTS_PER_REV
        cr = math.floor(d.qpos[self.qr] / (2 * math.pi) * COUNTS_PER_REV)
        cl = math.floor(d.qpos[self.ql] / (2 * math.pi) * COUNTS_PER_REV)
        vr, vl = (cr - self.prev[0]) * mpc / dt, (cl - self.prev[1]) * mpc / dt
        self.prev = (cr, cl)
        self.speed += 0.3 * ((vl + vr) / 2 - self.speed)
        enc_pos = (cr + cl) / 2 * mpc   # 左右の平均の積算
        self.state = lib.ctrl_step(self.c, self.acc_angle, rate, self.speed, BATTERY_V, dt, gy, self.drive, self.turn,
                                   enc_pos, self.out)
        self.angle, self.target, self.u = self.out[0], self.out[1], self.out[2]
        d.ctrl[:] = [self.out[6], self.out[5]]           # 並びは motor_r, motor_l
        if self.held and self.state == 1:                 # 動き出したら手を離す
            self.held = False
            self.release_x = self.x()

    def gear_forces(self):
        """遊びを超えた分だけ、モータ側と車輪をばねと減衰でつなぐ（引っぱり合う力は出さない）。"""
        d, g = self.d, self.backlash
        for i, (qr, dr, qw, dw) in enumerate(self.gears):
            delta, rate = d.qpos[qr] - d.qpos[qw], d.qvel[dr] - d.qvel[dw]
            side = 1 if delta > g else -1 if delta < -g else 0
            tau = 0.0
            if side:
                tau = GEAR_K * (delta - side * g) + self.gear_c * rate
                if tau * side < 0:
                    tau = 0.0
            if i == 0 and side and side != self.contact[0]:
                self.hits += 1
            self.contact[i] = side
            d.qfrc_applied[dr] = -tau
            d.qfrc_applied[dw] = tau

    def step(self):
        """制御 1 回と物理 5 ms。"""
        self.control()
        for _ in range(self.substeps):
            if self.backlash is not None:
                self.gear_forces()
            mujoco.mj_step(self.m, self.d)
            if self.held:                                 # 支えている間は置いた姿勢のまま
                self.d.qpos[:] = self.hold_pose
                self.d.qvel[:] = 0
        if self.held:
            mujoco.mj_forward(self.m, self.d)
