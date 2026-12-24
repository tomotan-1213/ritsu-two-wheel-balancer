"""PID 制御の初期値（kp・ki・kd・vkp・vki）を、機体の運動方程式で選ぶ。

入力: design/params.json（design/lqr_design.py と同じ）
出力: 比較用の値・選んだ値と、条件を満たす中で余裕の大きい値の表。選んだ値は control/control.h の初期値に手で写す。
選び方:
  1. 重心の高さ ×0.7〜1.3・モータの力 ×0.5〜1.5・加速度センサのフィルタ ×0.5〜2 の 27 通りのどれでも安定。
  2. 24 Hz の揺れがジャイロ・エンコーダから出力へ伝わる大きさが、状態フィードバック（kf 0）の RATTLE_MAX 倍以下。
     両輪の実機では kf 0 で 24.5 Hz の振動が出た。片輪の実機では lq_rate か lq_vel を半分にすると止まった。
  3. 傾きの基準が 1° ずれたときの位置のずれ（= 1/vki）が 20 cm 以下（この機体で決めた合格基準）。
  4. その中で、27 通りの「余裕」（|1 + L| の最小。1 周のゲインと遅れがどこまでずれても耐えるか。0 で不安定）の
     最小が大きいものを候補にし、物理エンジンのシミュレーション（sim/defaults.py）で倒れず揺れが小さいものを CHOSEN にする。
     余裕の一番大きい kp 0.14 の辺り（0.67）と比べ、揺れの小さい kp 0.18（0.59）にした。
使い方: python design/pid_design.py
"""
import itertools
import json

import numpy as np

from kalman_design import ACC_LP_HZ, ALPHA, DEG, DT, F_RATTLE, REAL, ROOT, controller, k_rad, linearize, plant, rattle

OLD = dict(kp=0.06, ki=0.3, kd=0.0015, vkp=4, vki=2)   # 比較用（計算で選ぶ前に使っていた値）
CHOSEN = dict(kp=0.18, ki=0.3, kd=0.005, vkp=16, vki=12)  # control.h の初期値
RATTLE_MAX = 0.6
GRID = dict(kp=(0.06, 0.1, 0.14, 0.18, 0.22, 0.26, 0.3), ki=(0, 0.1, 0.3, 0.6, 1.0), kd=(0.0015, 0.003, 0.005, 0.007, 0.009),
            vkp=(4, 7, 10, 13, 16, 20), vki=(5, 8, 12, 16))
FREQ = np.logspace(np.log10(0.05), np.log10(0.49 / DT), 150)


def pid(g):
    """control.cpp の PID 制御の 1 周期。z = [傾き（相補フィルタ）, 積分, 前のエンコーダ, 速さ, 位置]。単位は rad・m。"""
    kp, ki, kd = g["kp"] * DEG, g["ki"] * DEG, g["kd"] * DEG
    vkp, vki = g["vkp"] / DEG, g["vki"] / DEG

    def step(z, y):
        acc, gyro, enc = y
        cf = ALPHA * (z[0] + gyro * DT) + (1 - ALPHA) * acc
        v = 0.7 * z[3] + 0.3 * (enc - z[2]) / DT
        pos = z[4] + v * DT
        err = cf + vkp * v + vki * pos
        integ = z[1] + err * DT
        return np.array([cf, integ, enc, v, pos]), kp * err + ki * integ + kd * gyro
    return step


def evaluate(step, nz, plants):
    """(27 通りの最悪の極, 余裕 |1 + L| の最小)。"""
    F, G, H, E = linearize(step, nz, 3)
    worst, margin = 0, np.inf
    for A, B, C, resp in plants:
        n = len(A)
        M = np.block([[A + np.outer(B, E @ C), np.outer(B, H)], [G @ C, F]])
        ev = np.abs(np.linalg.eigvals(M))
        worst = max(worst, ev[np.abs(ev - 1) > 1e-6].max())
        if worst >= 1:
            return worst, 0.0
        z = np.exp(2j * np.pi * FREQ * DT)
        inv = np.linalg.solve(z[:, None, None] * np.eye(nz) - F, np.broadcast_to(G, (len(z), nz, 3)))
        ctrl = np.einsum("j,kji->ki", H, inv) + E
        margin = min(margin, np.abs(1 - np.einsum("ki,ki->k", ctrl, resp)).min())   # u = +K·y なので 1 − K·P
    return worst, margin


def rattle_pid(P, g):
    F, G, H, E = linearize(pid(g), 5, 3)
    w = 2 * np.pi * F_RATTLE
    z = np.exp(1j * w * DT)
    T = H @ np.linalg.solve(z * np.eye(5) - F, G) + E
    h = P["imu_pos"][2]
    return np.array([abs(T[0] * (1 + h * w * w / 9.81) + T[1] * 1j * w), abs(T[2])])


def main():
    P = json.loads((ROOT / "design/params.json").read_text(encoding="utf-8"))
    plants = []
    for hs, tq, lp in itertools.product((0.7, 1, 1.3), (0.5, 1, 1.5), (0.5, 1, 2)):
        A, B, C = plant(P, False, None, hs, tq, ACC_LP_HZ * lp)
        z = np.exp(2j * np.pi * FREQ * DT)
        x = np.linalg.solve(z[:, None, None] * np.eye(len(A)) - A, np.broadcast_to(B[:, None], (len(z), len(A), 1)))[..., 0]
        plants.append((A, B, C, x @ C.T))
    K = k_rad(REAL[False])
    ref = rattle(P, K, None)
    lqr, nc = controller(K, None)
    print("状態フィードバック kf 0（比べる相手）: 最悪の極 %.4f 余裕 %.3f" % evaluate(lqr, 3 + nc, plants))

    rows = []
    for v in itertools.product(*GRID.values()):
        g = dict(zip(GRID, v))
        r = rattle_pid(P, g) / ref
        if r.max() <= RATTLE_MAX:
            rows.append((*evaluate(pid(g), 5, plants), g, r))
    show = lambda t, w, m, g, r: print(f"{t}: {g}  最悪の極 {w:.4f} 余裕 {m:.3f} 24 Hz の伝達ゲイン 胴体 ×{r[0]:.2f}・エンコーダ ×{r[1]:.2f}")
    show("比較用の値", *evaluate(pid(OLD), 5, plants), OLD, rattle_pid(P, OLD) / ref)
    show("選んだ値　", *evaluate(pid(CHOSEN), 5, plants), CHOSEN, rattle_pid(P, CHOSEN) / ref)
    ok = sorted((r for r in rows if r[0] < 1), key=lambda r: -r[1])
    print(f"伝達ゲインの条件を満たす {len(rows)} 通りのうち、27 通りすべてで安定なのは {len(ok)} 通り")
    w, m = evaluate(pid(CHOSEN), 5, plants)
    assert w < 1 and m > 0.5 and (rattle_pid(P, CHOSEN) / ref).max() <= RATTLE_MAX, "選んだ値が条件を満たさない"
    for i, r in enumerate(ok[:5]):
        show(f"{i + 1}", *r)


if __name__ == "__main__":
    main()
