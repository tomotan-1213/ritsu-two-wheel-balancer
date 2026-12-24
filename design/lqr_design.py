"""状態フィードバック（LQR）のゲインを、機体パラメータから計算する。

入力: design/params.json（機体の質量・重心・慣性・モータの値）
出力: ファームの単位のゲイン 4 つ（control.h の Params の lq_ang・lq_rate・lq_pos・lq_vel に手で写す）と、
      重心の高さ・モータの力・振子の長さ・時定数をずらしても安定かの表。
モデル（2 輪を 1 つにまとめた平面の倒立振子、線形化した式）:
  (m_w + M + I_w/r²)·ẍ + M·h·θ̈ = τ/r
  M·h·ẍ + (J + M·h²)·θ̈ − M·g·h·θ = −τ
  τ = 2·τs·u − 2·(τs/ω0)·(ẋ/r − θ̇)        （モータは胴体に付いているので、車輪と胴体の回転速度の差で逆起電力が出る）
θ は前に傾く向きが +、x は前が +。状態 s = [θ, θ̇, x, ẋ]、入力 u はファームの出力（−1〜1）。
使い方: python design/lqr_design.py
       python design/lqr_design.py --one-wheel   （片輪だけで立たせるゲイン。下の one_wheel_model）
       python design/lqr_design.py --offset-rate （片輪の実機のゲインに、傾きの基準を自動で合わせる lq_int を足して安定か）

傾きの基準の自動補正（lq_int）:
  IMU の付け方や重心の片寄りで、本当の釣り合い角は測定した傾きと一定量 δ ずれる。基準 offset が δ と違うと、
  線形化した式では止まれるのが「出力 0・本当の傾き 0」の点だけなので、u = lq_ang·(θ − offset) + lq_pos·x = 0 から、
  位置が x = lq_ang·(offset − δ)/lq_pos だけずれたまま止まる（一定の外乱に対して積分の無い型 0 の系の定常偏差）。
  そこで offset を状態に加え、offset' = −lq_int·x とする（位置の積分を足した LQR、LQI と同じ形。内部モデル原理）。
  止まれるのは x = 0 のときだけになり、そのとき出力 0 なので θ = δ、u = 0 から offset = δ に寄る。
  測定した傾きには δ が乗るので傾きは積分せず、ずれの無いエンコーダの位置を積分する。

片輪（左のモータをつながず、右のモータだけで立たせる）:
  座標 q = [xR, xL, θ]（左右の車輪の接地点の進み、傾き）。胴体の重心の進み (xR + xL)/2、向きの速さ (ẋR − ẋL)/d。
  運動エネルギー ½M((ẋR+ẋL)/2 + hθ̇)² + ½Jθ̇² + ½Iz((ẋR−ẋL)/d)² + Σ½(mw/2 + Iw/(2r²))ẋ²
  トルクは右輪だけ: τ = τs·u − (τs/ω0)·(ẋR/r − θ̇)。左のモータはつないでいないので、逆起電力は無く、
  ギアの抵抗を、左輪と胴体の間の回転速度に比例するトルク −b·(ẋL/r − θ̇) で入れる（b = 0 で空回り、
  b → ∞ でギアが回らず、左輪は胴体と一緒に回る: xL = r·θ。立っている間は傾きが小さいので、左輪はほぼ動かず支点になる）。
  左のエンコーダも抜けているので、ファームの位置・速さは右輪の値の半分（xm = xR/2）。ゲインはこの値に掛ける。
"""
import json
import sys
from pathlib import Path

import numpy as np
from scipy.linalg import solve_discrete_are
from scipy.signal import cont2discrete

ROOT = Path(__file__).resolve().parent.parent
DT = 1 / 200                       # 制御の周期 [秒]
# 重み: それぞれ「同じくらい避けたいずれ」の大きさ
THETA_MAX, RATE_MAX, X_MAX, V_MAX, U_MAX = np.radians(2.0), 2.0, 0.10, 0.5, 1.0


def model(P, h_scale=1.0, torque_scale=1.0):
    M, h, J = P["body_mass"], P["body_com_height"] * h_scale, P["body_inertia_pitch"]
    mw, Iw, r, g = P["wheel_mass"], P["wheel_inertia"], P["wheel_radius"], P["g"]
    ts = P["stall_torque_per_motor"] * torque_scale
    w0 = P["wheel_vmax"] / r
    Mx = np.array([[mw + M + Iw / r**2, M * h], [M * h, J + M * h**2]])
    # 右辺 = F·[θ, θ̇, ẋ] + G·u（τ の分を x の式に 1/r、θ の式に −1 で入れる）
    kt, kb = 2 * ts, 2 * ts / w0
    rhs_tau = np.array([1 / r, -1.0])
    F = np.zeros((2, 4))
    F[1, 0] = M * g * h
    F += np.outer(rhs_tau, [0, kb, 0, -kb / r])         # τ の −kb·(ẋ/r − θ̇)
    Gu = rhs_tau * kt
    acc = np.linalg.solve(Mx, np.column_stack([F, Gu]))   # [ẍ; θ̈] = ...
    A = np.zeros((4, 4))
    B = np.zeros((4, 1))
    A[0, 1] = 1
    A[2, 3] = 1
    A[1, :] = acc[1, :4]
    A[3, :] = acc[0, :4]
    B[1, 0] = acc[1, 4]
    B[3, 0] = acc[0, 4]
    return A, B


def one_wheel_model(P, drag=None, h_scale=1.0, torque_scale=1.0):
    """片輪モデルを線形化した式。drag = None は左のギアが回らない場合（xL = r·θ、状態 [θ, θ̇, xm, ẋm]）、
    数値は左のギアの抵抗 b [N·m·s/rad]（状態 [θ, θ̇, xm, ẋm, xL, ẋL]）。xm = xR/2 はファームの位置。"""
    M, h, J, Iz = P["body_mass"], P["body_com_height"] * h_scale, P["body_inertia_pitch"], P["body_inertia_yaw"]
    mw, Iw, r, g, d = P["wheel_mass"], P["wheel_inertia"], P["wheel_radius"], P["g"], P["wheel_track"]
    ts = P["stall_torque_per_motor"] * torque_scale
    kb = ts / (P["wheel_vmax"] / r)
    mwh = mw / 2 + Iw / 2 / r**2                      # 車輪 1 個の、接地点の進みで見た質量
    # q = [xR, xL, θ]
    Mq = np.array([[M / 4 + Iz / d**2 + mwh, M / 4 - Iz / d**2, M * h / 2],
                   [M / 4 - Iz / d**2, M / 4 + Iz / d**2 + mwh, M * h / 2],
                   [M * h / 2, M * h / 2, J + M * h**2]])
    gen = np.array([1 / r, 0, -1])                    # τ がした仕事の向き（xR の式に 1/r、θ の式に −1）
    # 右辺 = K0·q + D·q̇ + Gu·u
    K0 = np.zeros((3, 3)); K0[2, 2] = M * g * h
    D = -kb * np.outer(gen, [1 / r, 0, -1])           # 逆起電力 −kb·(ẋR/r − θ̇)
    left = np.array([0, 1 / r, -1])                   # 左のギアの回転速度（左輪と胴体の差）
    if drag is not None:
        D -= drag * np.outer(left, left)
    Gu = gen * ts
    # ギアが回らないなら q = Tq·[xR, θ]（xL = r·θ）
    Tq = np.array([[1, 0], [0, r], [0, 1.0]]) if drag is None else np.eye(3)
    Mr, Kr, Dr, Gr = Tq.T @ Mq @ Tq, Tq.T @ K0 @ Tq, Tq.T @ D @ Tq, Tq.T @ Gu
    Mi = np.linalg.inv(Mr)
    Kq, Dq, Gq = Mi @ Kr, Mi @ Dr, Mi @ Gr
    n = len(Mr)
    Af = np.block([[np.zeros((n, n)), np.eye(n)], [Kq, Dq]])     # 状態 [q, q̇]
    Bf = np.concatenate([np.zeros(n), Gq])[:, None]
    # 並べ替え: [θ, θ̇, xm, ẋm, (xL, ẋL)]。xm = xR/2
    iR, iT = 0, n - 1
    rows = [iT, n + iT, iR, n + iR] + ([1, n + 1] if n == 3 else [])
    scale = np.array([1, 1, 0.5, 0.5] + ([1, 1] if n == 3 else []))
    T = np.zeros((2 * n, 2 * n))
    for k, (row, sc) in enumerate(zip(rows, scale)):
        T[k, row] = sc
    A = T @ Af @ np.linalg.inv(T)
    B = T @ Bf
    return A, B


def closed_loop_out(A, B, K):
    """ファームが測る 4 つの値（状態の最初の 4 つ）だけで u = −K y としたときの、閉ループの極の大きさの最大
    （左輪の位置は測らないので、左輪が空回りする場合は大きさ 1 の極が残る。それは向きが流れるだけで倒れない）と、
    3° 傾けて離したときの出力の最大・5 秒後の位置。"""
    Ad, Bd, *_ = cont2discrete((A, B, np.eye(len(A)), np.zeros((len(A), 1))), DT)
    C = np.eye(len(A))[:4]
    Acl = Ad - Bd @ K @ C
    s = np.zeros(len(A)); s[0] = np.radians(3)
    umax = 0
    for _ in range(int(5 / DT)):
        umax = max(umax, abs((-K @ C @ s).item()))
        s = Acl @ s
    ev = np.sort(np.abs(np.linalg.eigvals(Acl)))
    n_unit = int(np.sum(np.abs(ev - 1) < 1e-6)) if len(ev) > 4 else 0   # 左輪の位置（と、抵抗 0 なら左輪の速さ）の極
    return float(ev[-1]), float(ev[: len(ev) - n_unit].max()), umax, abs(s[2])


def one_wheel_main(P):
    A, B = one_wheel_model(P)
    K = lqr(A, B)
    gains = to_firmware(K)
    print("片輪（右のモータだけ、左のギアは回らない）で設計した、ファームの単位のゲイン（turn_kp は 0）:")
    for k, v in gains.items():
        print(f"  {k:8s} = {v:.5g}")
    print("開ループの極（左のギアが回らない）:", np.round(np.linalg.eigvals(A), 2))
    print("\n左のギアの抵抗 [N·m·s/rad]・重心の高さ・モータの力をずらしても安定か（極は大きさ 1 の極を除いた最大。< 1 で安定）:")
    print("  左輪のギアの抵抗   重心  力     極の大きさ  出力の最大  5 秒後の位置[mm]")
    worst = 0
    for drag in (None, 0.0, 1e-4, 1e-3, 1e-2, 1e-1):
        for hs in (0.7, 1.0, 1.3):
            for tq in (0.5, 1.0, 1.5):
                big, second, u, x = closed_loop_out(*one_wheel_model(P, drag, hs, tq), K)
                rho = second   # 左輪の位置の極（大きさ 1。向きが流れるだけで倒れない）は除く
                if drag is not None:
                    assert big < 1 + 1e-6, "左輪の位置の極が 1 を超える"
                worst = max(worst, rho)
                name = "回らない" if drag is None else f"{drag:g}"
                print(f"  {name:14s}   ×{hs:.1f}  ×{tq:.1f}   {rho:.4f}{'' if rho < 1 else ' 不安定'}    {u:5.2f}     {x * 1000:6.1f}")
    for k, (lo, hi) in {"lq_ang": (0, 2), "lq_rate": (0, 0.1), "lq_pos": (0, 50), "lq_vel": (0, 50)}.items():
        assert lo <= gains[k] <= hi, f"{k} = {gains[k]} がファームの範囲 {lo}〜{hi} の外（control.cpp の kLimits）"
    assert worst < 1, "ずらした中に不安定なものがある。重みを見直す"
    return gains


def simple_model(l, tau, vmax=1.87, g=9.81):
    """単体テストのシミュレーションと同じ式（test/test_control.cpp）。"""
    A = np.array([[0, 1, 0, 0], [g / l, 0, 0, 1 / (tau * l)], [0, 0, 0, 1], [0, 0, 0, -1 / tau]])
    B = np.array([[0], [-vmax / (tau * l)], [0], [vmax / tau]])
    return A, B


def discretize(A, B):
    Ad, Bd, *_ = cont2discrete((A, B, np.eye(4), np.zeros((4, 1))), DT)
    return Ad, Bd


def lqr(A, B):
    Ad, Bd = discretize(A, B)
    Q = np.diag([1 / THETA_MAX**2, 1 / RATE_MAX**2, 1 / X_MAX**2, 1 / V_MAX**2])
    R = np.array([[1 / U_MAX**2]])
    S = solve_discrete_are(Ad, Bd, Q, R)
    return np.linalg.solve(R + Bd.T @ S @ Bd, Bd.T @ S @ Ad)   # u = −K s


def closed_loop(A, B, K):
    """離散時間の閉ループの極の大きさの最大（1 未満なら安定）と、3° 傾けて離したときの出力の最大。"""
    Ad, Bd = discretize(A, B)
    Acl = Ad - Bd @ K
    s = np.array([np.radians(3), 0, 0, 0])
    umax = 0
    for _ in range(int(5 / DT)):
        u = (-K @ s).item()
        umax = max(umax, abs(u))
        s = Acl @ s
    return max(abs(np.linalg.eigvals(Acl))), umax, abs(s[2])


def to_firmware(K):
    k = -K.ravel()
    return dict(lq_ang=k[0] * np.pi / 180, lq_rate=k[1] * np.pi / 180, lq_pos=k[2], lq_vel=k[3])


def offset_rate_main(P):
    """片輪の実機のゲインに lq_int を足した閉ループの極。状態 [s, offset]。
    u = −K·C·s − lq_ang·offset、offset(k+1) = offset(k) − lq_int·DT·xm（どちらもファームの単位を rad に直す）。"""
    g = dict(lq_ang=0.45424, lq_rate=0.014882, lq_pos=7.89157, lq_vel=7.19188)
    K = -np.array([[g["lq_ang"] * 180 / np.pi, g["lq_rate"] * 180 / np.pi, g["lq_pos"], g["lq_vel"]]])

    def acl(A, B, c):
        n = len(A)
        Ad, Bd, *_ = cont2discrete((A, B, np.eye(n), np.zeros((n, 1))), DT)
        C = np.eye(n)[:4]
        M = np.zeros((n + 1, n + 1))
        M[:n, :n] = Ad - Bd @ K @ C
        M[:n, n] = (Bd * K[0, 0]).ravel()          # offset [rad] が出力を −lq_ang·offset だけ動かす
        M[n, :n] = -np.radians(c) * DT * C[2]       # lq_int は [度/(m·秒)]
        M[n, n] = 1
        return M

    print("lq_int [度/(m·秒)]  名目の最も遅い極の時定数  左のギア・重心・力をずらした中の最悪の極（< 1 で安定）")
    for c in (1, 2, 5, 10, 15, 20):
        worst, slow = 0, 0
        for drag in (None, 0.0, 1e-4, 1e-3, 1e-2, 1e-1):
            for hs in (0.7, 1.0, 1.3):
                for tq in (0.5, 1.0, 1.5):
                    ev = np.abs(np.linalg.eigvals(acl(*one_wheel_model(P, drag, hs, tq), c)))
                    if drag is not None:
                        ev = ev[np.abs(ev - 1) > 1e-6]   # 左輪の位置の極（向きが流れるだけ）は除く
                    worst = max(worst, ev.max())
                    if drag is None and hs == 1.0 and tq == 1.0:
                        slow = ev.max()
        tc = -DT / np.log(slow) if slow < 1 else float("inf")
        print(f"  {c:5g}             {tc:6.1f} 秒                 {worst:.6f}{'' if worst < 1 else ' 不安定'}")


def main():
    P = json.loads((ROOT / "design/params.json").read_text(encoding="utf-8"))
    if "--offset-rate" in sys.argv:
        offset_rate_main(P)
        return
    if "--one-wheel" in sys.argv:
        one_wheel_main(P)
        return
    A, B = model(P)
    K = lqr(A, B)
    gains = to_firmware(K)
    rho, umax, _ = closed_loop(A, B, K)
    assert rho < 1, "設計したモデルで安定にならない"
    assert gains["lq_ang"] > 0, "前に傾いたら前へ出す向きになっていない（符号の誤り）"

    print("機体パラメータ:", f"胴体 {P['body_mass'] * 1000:.1f} g、重心の高さ {P['body_com_height'] * 1000:.1f} mm、"
          f"実質の長さ {(P['body_inertia_pitch'] / P['body_mass'] / P['body_com_height'] + P['body_com_height']) * 1000:.1f} mm")
    print("開ループの極（実部が正 = 倒れる）:", np.round(np.linalg.eigvals(A), 2))
    print("\nファームの単位のゲイン（control.h の Params の初期値に写す）:")
    for k, v in gains.items():
        print(f"  {k:8s} = {v:.5g}")
    print(f"  設計したモデルで: 極の大きさの最大 {rho:.4f}、3° 傾けて離したときの出力の最大 {umax:.2f}")

    print("\nずらしても安定か（物理のモデル。極 < 1 で安定、出力は 3° 傾けて離したときの最大）:")
    print("  重心の高さ  モータの力   極の大きさ  出力の最大  5 秒後の位置[mm]")
    worst = 0
    for hs in (0.7, 1.0, 1.3):
        for ts in (0.5, 1.0, 1.5):
            r, u, x = closed_loop(*model(P, hs, ts), K)
            worst = max(worst, r)
            print(f"  ×{hs:<9.1f} ×{ts:<10.1f} {r:.4f}{'' if r < 1 else ' 不安定'}    {u:5.2f}     {x * 1000:6.1f}")
    print("\n単体テストの簡単なモデルでも安定か（振子の長さ × 時定数）:")
    for l in (0.037, 0.0418, 0.050, 0.060):
        row = []
        for tau in (0.175, 0.35, 0.525):
            r, *_ = closed_loop(*simple_model(l, tau), K)
            worst = max(worst, r)
            row.append(f"{tau:.3f} s: {r:.4f}{'' if r < 1 else ' 不安定'}")
        print(f"  {l * 1000:4.1f} mm  " + "  ".join(row))
    assert worst < 1, "ずらした中に不安定なものがある。重みを見直す"


if __name__ == "__main__":
    main()
