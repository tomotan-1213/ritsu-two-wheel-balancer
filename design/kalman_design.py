"""状態フィードバックの 4 つの量（傾き・傾きの角速度・位置・車輪の速さ）を求め直すカルマンフィルタを設計し、
control/kalman_gains.h を書く。

入力: design/params.json（design/lqr_design.py と同じ）
出力: kalman_gains.h（両輪用と片輪用の離散時間モデルと定常のカルマンゲイン。ファームの単位）と、
      24 Hz の揺れが測定値から出力へ伝わる大きさの、カルマンフィルタなし（kf 0）との比・ずらしても安定かの表。
背景: 片側のモータだけで立たせた実機の試験（片輪）で 24 Hz の振動が出て、lq_rate か lq_vel を半分にすると止まった。
  ギアの遊びが原因と見ているが、シミュレーションでは再現できていない。どちらもほぼ生の測定値（ジャイロ・エンコーダの差）を出力にかけている。機体の運動方程式で予測して測定値で補正し、
  ゲインを下げずに細かい揺れを落とす。
式: 状態 s = [傾き − offset, 傾きの角速度, 位置, 車輪の速さ, 加速度の傾き − offset（センサ内蔵フィルタを通った値）]。
  測定値 y = [加速度の傾き − offset, ジャイロ, エンコーダの位置] = s の 5・2・3 番目。
  毎周期 予測 s = A·s + B·u（u は前の周期の出力、補償をかける前）→ 補正 s += L·(y − C·s)。
  加速度の傾きには、IMU の前後の加速度（車輪の加速度 + IMU の高さ × 傾きの角加速度）で見かけの傾きが乗る:
    加速度の傾き ≈ θ − (ẍ + h·θ̈)/g（ẍ・θ̈ は式から状態と u で書ける）。
  さらに加速度センサ内蔵フィルタ（LSM6DSV16X の LP2、一番強い設定 = 出力の速さ 480 Hz の 1/100 ≈ 4.8 Hz）を通るので、
  一次の遅れ（ACC_LP_HZ）として 5 番目の状態に入れる。
  初めは相補フィルタの傾きを使う形で設計したが、見かけの傾きが相補フィルタを通って傾きの角速度の推定に入り、
  閉ループで不安定（片輪で極 1.003〜1.011、物理エンジンのシミュレーションでゆっくり大きく揺れた）だったので、見かけの傾きを状態に含める形にした。
  雑音: 測る側は下の SIGMA_*。式の側は「出力に入る外乱」（ギアの遊び・摩擦のずれ）の大きさ σw を振って選ぶ。
確かめ: カルマンフィルタなし（kf 0。相補フィルタ・5 ms の差をならした速さ）とありの構成を、相補フィルタ・見かけの傾き・
  センサ内蔵フィルタ（帯域を 0.5〜2 倍にずらす）・傾きの基準の自動補正（lq_int 0 と 2）まで入れた閉ループで比べる
  （胴体の 24 Hz の揺れ・エンコーダの 24 Hz の揺れ → 出力、ずらしても安定か）。
外乱オブザーバ（kf 7・8、両輪だけ）:
  上の 5 つに [外乱 d, 傾きの基準のずれ b] を足した 7 つを推定する。どちらも「ほぼ一定で、ゆっくり変わる」とみなす。
  d は出力に換算した坂方向の力（後ろへ押す力が +。角度 α の上り坂なら d = 全質量·g·r·sin α / (2·停動トルク)）。
  d をかけ続けると胴体に反動が返るので、釣り合い角は LEAN·d（車輪のトルク = 胴体の重さのトルク）。
  出力 u = d − K·[傾き − LEAN·d, 傾きの角速度, 位置, 速さ]。
  b は offset と本当の釣り合い角の差。加速度の傾きだけに乗る。lq_int の代わりなので、kf 7・8 では lq_int を使わない。
使い方: python design/kalman_design.py
"""
import json
import sys
from pathlib import Path

import numpy as np
from scipy.linalg import solve_discrete_are
from scipy.signal import cont2discrete

sys.path.insert(0, str(Path(__file__).resolve().parent))
from lqr_design import DT, model, one_wheel_model  # noqa: E402

ROOT = Path(__file__).resolve().parent.parent
OUT = ROOT / "control/kalman_gains.h"
DEG = 180 / np.pi
G = 9.81
ALPHA = 0.98                         # 相補フィルタ（control.h の alpha の初期値）
ACC_LP_HZ = 480 / 100                # 加速度センサ内蔵フィルタの帯域（一次の遅れとして扱う）
LQ_INT = 2.0                         # 傾きの基準の自動補正（実機の値 [度/(m·秒)]）
# 測る側の雑音（1σ）。
# 加速度の傾き: 見かけの傾きは式に入れたので、残りはモータ・ギアの振動の分として大きめ。
# ジャイロ: ギアが当たる振動が乗る分（素子の雑音 0.1 度/秒よりずっと大きい）。
# 位置: エンコーダはギアの手前（モータの軸）にあるので、ギアの遊び（車輪で約 ±1°、半径 22 mm で約 ±0.4 mm）の中の
#   モータの動きが乗る。1 カウント 0.49 mm の量子化より大きい。実機で lq_vel を半分にしても振動が止まったのは、この経路のためと見る
SIGMA_ACC, SIGMA_RATE, SIGMA_POS = np.radians(3.0), np.radians(10.0), 0.5e-3
F_RATTLE = 24.0                      # 実機の振動の周波数 [Hz]
SIGMAS_W = (0.03, 0.1, 0.3, 1.0)     # 出力に入る外乱の大きさ（出力の単位）の候補。大きいほど測定値を信じ、遅れが小さい
# 片輪はこの 3 つをファームに入れ、立たせたまま kf 2・3・4 で切り替えて比べた。0.1 は 2.4 Hz の揺れが出た
# （安定余裕 |1+L| の最小が 0.56 と一番小さい）
ONE_WHEEL_SW = (0.1, 0.3, 1.0)
# 両輪で補正を強くしたもの（kf 5・6）。kf 1（σw 0.1）は両輪の実機でも 2.7 Hz の揺れが出て、kf 0 では消えた
TWO_WHEEL_SW = (0.3, 1.0)
# 外乱オブザーバ: 出力に入る速い外乱 σw と、d・b の変わりやすさ（1 秒あたり、[出力]・[rad]）。
# σd が大きいほど速く推定する。0.03 以上は、重心の高さ・モータの力をずらした物理エンジンのシミュレーション（sim/slope.py）で、
# kf 6 なら立つ組が倒れた
DOB_SW, DOB_SB, DOB_SD = 1.0, 0.003, (0.01, 0.02)
ENC_ATTEN_MIN = 3.0                  # エンコーダの 24 Hz の伝達ゲインを kf 0 の 1/3 以下に（胴体の方は kf 0 より増やさない）
# ずらしても安定かを確かめるゲイン。片輪は実機で使った値、両輪は control.h の初期値
REAL = {True: dict(lq_ang=0.45424, lq_rate=0.014882, lq_pos=7.89157, lq_vel=7.19188),
        False: dict(lq_ang=0.35797, lq_rate=0.013238, lq_pos=6.3727, lq_vel=7.8773)}


def plant(P, one_wheel, drag=None, hs=1.0, tq=1.0, lp_hz=ACC_LP_HZ):
    """離散時間モデルに、センサ内蔵フィルタを通った加速度の傾きを最後の状態として足したもの。
    af⁺ = β·af + (1 − β)·(Cacc·x + Dacc·u)（u はこの周期に出した値）。測定値は [af, 傾きの角速度, 位置]。"""
    A, B = one_wheel_model(P, drag, hs, tq) if one_wheel else model(P, hs, tq)
    n = len(A)
    Ad, Bd, *_ = cont2discrete((A, B, np.eye(n), np.zeros((n, 1))), DT)
    h = P["imu_pos"][2]
    Cacc = np.eye(n)[0] - (A[3] + h * A[1]) / G
    Dacc = -(B[3, 0] + h * B[1, 0]) / G
    beta = np.exp(-2 * np.pi * lp_hz * DT)
    Aa = np.zeros((n + 1, n + 1))
    Aa[:n, :n] = Ad
    Aa[n, :n] = (1 - beta) * Cacc
    Aa[n, n] = beta
    Ba = np.append(Bd.ravel(), (1 - beta) * Dacc)
    Cy = np.zeros((3, n + 1))
    Cy[0, n] = Cy[1, 1] = Cy[2, 2] = 1
    return Aa, Ba, Cy


def kalman(P, one_wheel, sw):
    """定常のカルマンゲイン（補正の形 s += L·(y − C·s)、予測のあとに補正）。状態は 5 つ。"""
    Ad, Bd, C = plant(P, one_wheel)
    Q = np.outer(Bd, Bd) * sw**2 + np.diag([1e-10, 1e-8, 1e-12, 1e-10, 1e-10])   # 外乱は出力に入る。小さな対角は数値のため
    R = np.diag([SIGMA_ACC**2, SIGMA_RATE**2, SIGMA_POS**2])
    S = solve_discrete_are(Ad.T, C.T, Q, R)        # 予測の共分散
    L = S @ C.T @ np.linalg.inv(C @ S @ C.T + R)
    assert np.all(np.abs(np.linalg.eigvals((np.eye(5) - L @ C) @ Ad)) < 1), "推定の誤差が減らない"
    return Ad, Bd, C, L


def lean_per_u(P):
    """外乱 d = 1（出力の上限と同じ力）と釣り合う胴体の傾き [rad]。"""
    return 2 * P["stall_torque_per_motor"] / (P["body_mass"] * G * P["body_com_height"])


def dob(P, sd):
    """外乱オブザーバの式と定常のゲイン。状態は 7 つ。"""
    A5, B5, C5 = plant(P, False)
    A, _ = model(P)
    M, h, r = P["body_mass"], P["body_com_height"], P["wheel_radius"]
    Mx = np.array([[P["wheel_mass"] + M + P["wheel_inertia"] / r**2, M * h],
                   [M * h, P["body_inertia_pitch"] + M * h**2]])
    xdd, thdd = np.linalg.solve(Mx, [-2 * P["stall_torque_per_motor"] / r, 0])   # d = 1 で車軸を後ろへ押す
    _, Bd, *_ = cont2discrete((A, np.array([[0], [thdd], [0], [xdd]]), np.eye(4), np.zeros((4, 1))), DT)
    lp = 1 - np.exp(-2 * np.pi * ACC_LP_HZ * DT)
    A7 = np.eye(7)
    A7[:5, :5] = A5
    A7[:4, 5] = Bd.ravel()
    A7[4, 5] = -lp * (xdd + P["imu_pos"][2] * thdd) / G
    A7[4, 6] = lp
    B7 = np.append(B5, [0, 0])
    C7 = np.hstack([C5, np.zeros((3, 2))])
    Q = np.outer(B7, B7) * DOB_SW**2 + np.diag([1e-10, 1e-8, 1e-12, 1e-10, 1e-10, sd**2 * DT, DOB_SB**2 * DT])
    R = np.diag([SIGMA_ACC**2, SIGMA_RATE**2, SIGMA_POS**2])
    S = solve_discrete_are(A7.T, C7.T, Q, R)
    L = S @ C7.T @ np.linalg.inv(C7 @ S @ C7.T + R)
    assert np.all(np.abs(np.linalg.eigvals((np.eye(7) - L @ C7) @ A7)) < 1), "推定の誤差が減らない"
    return A7, B7, C7, L


def k_rad(g):
    """ファームのゲイン（u = +g·[度, 度/秒, m, m/s]）を、u = −K·s（rad）の K に直す。"""
    return -np.array([g["lq_ang"] * DEG, g["lq_rate"] * DEG, g["lq_pos"], g["lq_vel"]])


def controller(K, kf, lq_int=0.0):
    """制御器の 1 周期（control.cpp の Balancer::step と同じ順）。
    z = [前の u, 相補フィルタの傾き, 傾きの基準のずれ o, 内部状態…]、y = [加速度の傾き, ジャイロ, エンコーダ]。
    kf = None はカルマンフィルタなし（kf 0。内部状態 [前のエンコーダ, 速さ, 位置]）、それ以外は kalman() の返り値（内部状態は推定値）。
    kf の状態が 7 つなら外乱オブザーバ（dob()。lq_int は使わない）。
    基準は o⁺ = o − lq_int·位置·DT（lq_int は 度/(m·秒) を rad に直して使う）。"""
    is_dob = kf is not None and len(kf[1]) == 7
    ki = 0.0 if is_dob else np.radians(lq_int)
    if is_dob:
        K_dob = np.concatenate([K, [0, -1 - K[0] * LEAN, 0]])   # u = d − K·[傾き − LEAN·d, …]

    def step(z, y):
        up, cf, o, cs = z[0], z[1], z[2], z[3:]
        acc, gyro, enc = y
        cf = ALPHA * (cf + gyro * DT) + (1 - ALPHA) * acc
        if kf is None:
            v = 0.7 * cs[1] + 0.3 * (enc - cs[0]) / DT
            pos = cs[2] + v * DT
            u = -K @ np.array([cf - o, gyro, pos, v])
            cs = np.array([enc, v, pos])
        else:
            Ad, Bd, C, L = kf
            p = Ad @ cs + Bd * up
            cs = p + L @ (np.array([acc - o, gyro, enc]) - C @ p)
            pos = cs[2]
            u = -(K_dob @ cs) if is_dob else -K @ cs[:4]
        o2 = o - ki * pos * DT
        if kf is not None and not is_dob:   # 基準が動いたら、推定した傾き（基準からの値）も同じだけずらす（control.cpp と同じ）
            cs = cs - (o2 - o) * np.array([1, 0, 0, 0, 1.0])
        return np.concatenate([[u, cf, o2], cs]), u
    return step, 3 if kf is None else len(kf[1])


def linearize(step, nz, ny):
    """1 周期の線形の写像 z⁺ = F z + G y、u = H z + E y を、単位ベクトルを通して取り出す。"""
    z0, y0 = np.zeros(nz), np.zeros(ny)
    F = np.column_stack([step(e, y0)[0] for e in np.eye(nz)])
    Gm = np.column_stack([step(z0, e)[0] for e in np.eye(ny)])
    H = np.array([step(e, y0)[1] for e in np.eye(nz)])
    E = np.array([step(z0, e)[1] for e in np.eye(ny)])
    return F, Gm, H, E


def rattle(P, K, kf, f=F_RATTLE):
    """周波数 f で、胴体の傾きの振動 1 rad（ジャイロに jω、加速度の傾きには接線の加速度で 1 + h·ω²/g 倍が乗る）と、
    エンコーダの位置の振動 1 m が、出力 u へ伝わる大きさ。"""
    step, nc = controller(K, kf)
    F, Gm, H, E = linearize(step, 3 + nc, 3)
    w = 2 * np.pi * f
    z = np.exp(1j * w * DT)
    T = H @ np.linalg.solve(z * np.eye(len(F)) - F, Gm) + E
    h = P["imu_pos"][2]
    return np.array([abs(T[0] * (1 + h * w * w / G) + T[1] * 1j * w), abs(T[2])])


def margin(P, K, kf, lq_int=0.0):
    """両輪の安定余裕 |1 + 一巡伝達関数| の最小（出力の所で切る。小さいほど崩れやすい）。"""
    step, nc = controller(K, kf, lq_int)
    F, Gm, H, E = linearize(step, 3 + nc, 3)
    Ad, Bd, Cy = plant(P, False)
    best = 9.0
    for w in 2 * np.pi * np.geomspace(0.05, 90, 1500):
        z = np.exp(1j * w * DT)
        c = H @ np.linalg.solve(z * np.eye(len(F)) - F, Gm) + E
        best = min(best, abs(1 - c @ Cy @ np.linalg.solve(z * np.eye(len(Ad)) - Ad, Bd)))
    return best


def worst_pole(P, K, kf, one_wheel):
    """機体（重心の高さ・モータの力・片輪の左のギアの抵抗・センサ内蔵フィルタの帯域をずらす）と制御器
    （傾きの基準の自動補正 0 と LQ_INT）をつないだ閉ループの極の大きさの最大。"""
    worst = 0
    for lq_int in (0.0, LQ_INT):
        step, nc = controller(K, kf, lq_int)
        for d in ((None, 0.0, 1e-4, 1e-3, 1e-2, 1e-1) if one_wheel else (None,)):
            for hs in (0.7, 1.0, 1.3):
                for tq in (0.5, 1.0, 1.5):
                    for lp in (0.5, 1.0, 2.0):
                        Ad, Bd, Cy = plant(P, one_wheel, d, hs, tq, ACC_LP_HZ * lp)
                        n = len(Ad)

                        def full(x):   # 状態 [機体（フィルタを通った加速度の傾き込み）, 制御器]
                            xp, zc = x[:n], x[n:]
                            zc2, u = step(zc, Cy @ xp)
                            return np.concatenate([Ad @ xp + Bd * u, zc2])
                        M = np.column_stack([full(e) for e in np.eye(n + 3 + nc)])
                        ev = np.abs(np.linalg.eigvals(M))
                        ev = ev[np.abs(ev - 1) > 1e-6]   # 位置の積分・左輪の位置の大きさ 1 の極は流れるだけ
                        worst = max(worst, ev.max())
    return worst


def design(P, one_wheel):
    K = k_rad(REAL[one_wheel])
    g_now = rattle(P, K, None)
    w_now = worst_pole(P, K, None, one_wheel)
    name = "片輪" if one_wheel else "両輪"
    print(f"\n{name}モデル。カルマンフィルタなし（kf 0）: 24 Hz の伝達ゲイン 胴体の揺れ→出力 {g_now[0]:.3g}/rad・エンコーダ→出力 {g_now[1]:.3g}/m、"
          f"ずらした中の最悪の極 {w_now:.4f}")
    print("  外乱 σw   胴体→出力  エンコーダ→出力  (kf 0 との比)   ずらした中の最悪の極（< 1 で安定）")
    best, cands = None, {}
    for sw in SIGMAS_W:
        kf = kalman(P, one_wheel, sw)
        g = rattle(P, K, kf)
        w = worst_pole(P, K, kf, one_wheel)
        ok = g_now[1] / g[1] >= ENC_ATTEN_MIN and g[0] <= g_now[0] and w < 1
        print(f"  {sw:6g}   {g[0]:8.3g}  {g[1]:12.3g}     (1/{g_now[0] / g[0]:.1f}, 1/{g_now[1] / g[1]:.1f})"
              f"         {w:.4f}{'' if w < 1 else ' 不安定'}{'  ← 候補' if ok else ''}")
        if ok and best is None:
            best = sw   # 候補のうち一番揺れを落とすもの（σw の小さい方から見る）
        if ok:
            cands[sw] = to_firmware(kf, sw)
    assert best, f"{name}: 条件を満たす σw が無い。候補か雑音を見直す"
    print(f"  選んだ σw = {best:g}")
    return best, cands


def design_dob(P):
    global LEAN
    LEAN = lean_per_u(P)
    K = k_rad(REAL[False])
    print(f"\n両輪の外乱オブザーバ。d = 1 と釣り合う傾き {LEAN * DEG:.1f} 度")
    for name, kf, q in (("kf 0", None, 0), ("kf 1", kalman(P, False, 0.1), LQ_INT), ("kf 6", kalman(P, False, 1.0), LQ_INT)):
        print(f"  比べる相手 {name}: 安定余裕 {margin(P, K, kf, q):.2f}")
    T, Ty = np.diag([DEG, DEG, 1, 1, DEG, 1, DEG]), np.diag([DEG, DEG, 1])
    res = []
    for k, sd in enumerate(DOB_SD):
        kf = dob(P, sd)
        w, g = worst_pole(P, K, kf, False), rattle(P, K, kf)
        obs = np.abs(np.linalg.eigvals((np.eye(7) - kf[3] @ kf[2]) @ kf[0])).max()
        print(f"  kf {k + 7}（σd {sd:g}）: 安定余裕 {margin(P, K, kf):.2f}、ずらした中の最悪の極 {w:.4f}、"
              f"24 Hz 胴体→出力 {g[0]:.3g}/rad・エンコーダ→出力 {g[1]:.3g}/m、最も遅い推定の時定数 {-DT / np.log(obs):.1f} 秒")
        assert w < 1, "ずらした中に不安定なものがある"
        A, B, _, L = kf
        res.append(dict(A=T @ A @ np.linalg.inv(T), B=T @ B, L=T @ L @ np.linalg.inv(Ty), sd=sd))
    return res


def to_firmware(kf, sw):
    """ファームの単位（度・度/秒・m・m/s・度）に直す。"""
    Ad, Bd, C, L = kf
    T = np.diag([DEG, DEG, 1, 1, DEG])
    Ty = np.diag([DEG, DEG, 1])
    return dict(A=T @ Ad @ np.linalg.inv(T), B=T @ Bd, L=T @ L @ np.linalg.inv(Ty), sw=sw)


def c_float(v):
    t = f"{v:.9g}"
    return t + ("f" if "." in t or "e" in t else ".0f")   # 0f は C++ の数として読めない


def c_array(name, M):
    M = np.atleast_2d(M)
    if len(M) == 1:
        return f"    {{{', '.join(c_float(v) for v in M[0])}}},  // {name}\n"
    rows = ",\n    ".join("{" + ", ".join(c_float(v) for v in r) + "}" for r in M)
    return f"    {{  // {name}\n    {rows}}},\n"


def main():
    P = json.loads((ROOT / "design/params.json").read_text(encoding="utf-8"))
    best2, cands2 = design(P, False)
    _, cands1 = design(P, True)
    assert all(sw in cands1 for sw in ONE_WHEEL_SW), "片輪の σw のどれかが条件を満たさない"
    assert all(sw in cands2 for sw in TWO_WHEEL_SW), "両輪の σw のどれかが条件を満たさない"
    models = [("両輪（kf = 1）", cands2[best2])] + [(f"片輪（kf = {k + 2}）", cands1[sw]) for k, sw in enumerate(ONE_WHEEL_SW)]
    models += [(f"両輪（kf = {k + 5}）", cands2[sw]) for k, sw in enumerate(TWO_WHEEL_SW)]
    dobs = design_dob(P)
    dob_body = ""
    for k, m in enumerate(dobs):
        dob_body += (f"  // 両輪（kf = {len(models) + 1 + k}）、外乱の変わりやすさ σd = {m['sd']:g}\n  {{\n"
                     + c_array("A", m["A"]) + c_array("B", m["B"]) + c_array("L", m["L"]) + "  },\n")
    body = ""
    for label, m in models:
        body += (f"  // {label}、出力に入る外乱 σw = {m['sw']:g}\n  {{\n"
                 + c_array("A", m["A"]) + c_array("B", m["B"]) + c_array("L", m["L"]) + "  },\n")
    OUT.write_text(
        "// design/kalman_design.py が自動生成。手で直さない（python design/kalman_design.py で作り直す）\n"
        "// 状態 [傾き − offset 度, 傾きの角速度 度/秒, 位置 m, 速さ m/s, センサ内蔵フィルタを通った加速度の傾き − offset 度]\n"
        "// 測定値 [加速度の傾き − offset 度, ジャイロ 度/秒, エンコーダの位置 m] = 状態の 5・2・3 番目\n"
        f"// 機体パラメータ: 胴体 {P['body_mass'] * 1000:.1f} g、重心の高さ {P['body_com_height'] * 1000:.1f} mm、IMU の高さ {P['imu_pos'][2] * 1000:.1f} mm"
        f"（design/params.json）、センサ内蔵フィルタ {ACC_LP_HZ:g} Hz\n"
        "#pragma once\n\nstruct KalmanModel { float A[5][5]; float B[5]; float L[5][3]; };\n\n"
        f"static constexpr int kKalmanModelCount = {len(models)};   // kf = 1〜この数\n"
        "static const KalmanModel kKalmanModels[kKalmanModelCount] = {\n" + body + "};\n\n"
        "// 外乱オブザーバ。状態は上の 5 つに [外乱（出力に換算した、後ろへ押す力）, 傾きの基準のずれ 度] を足したもの\n"
        "struct DobModel { float A[7][7]; float B[7]; float L[7][3]; };\n\n"
        f"static constexpr int kDobModelCount = {len(dobs)};   // kf = kKalmanModelCount + 1〜\n"
        f"static constexpr float kLeanPerU = {c_float(LEAN * DEG)};   // 外乱 1 と釣り合う胴体の傾き [度]\n"
        "static const DobModel kDobModels[kDobModelCount] = {\n" + dob_body + "};\n", encoding="utf-8")
    print(f"\n書いた: {OUT.relative_to(ROOT).as_posix()}")


if __name__ == "__main__":
    main()
