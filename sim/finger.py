"""指で押し続けて離したときに倒れないか。目標とのずれの上限 kMaxPosError・kMaxSpeedError を変えて比べる。
指は車軸から h の高さを水平に、決めた速さで決めた距離だけ押すばね（押す向きだけ。引かない）。押し終えたら hold 秒止めて離す。
使い方: python sim/finger.py [--kf 6] [位置の上限m,速さの上限m/s ...]   （100,100 は「上限なし」。g++ が要る）
"""
import collections
import itertools
import json
import math
import os
import re
import subprocess
import sys
from multiprocessing import Pool

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from core import HERE, OUT, Robot, load_lib  # noqa: E402

CTRL = os.path.join(HERE, "..", "control")
FINGER_K, FINGER_C = 100.0, 1.0   # 指の固さ [N/m]・減衰 [N·s/m]（目安）
FINGER_MAX = 1.5                  # 指の力の上限 [N]（機体の重さとほぼ同じ）
SECS = 8                         # 離してから見る時間


def build(lim, vlim):
    """上限だけを書き換えた制御計算を作る（control/ の中は変えない）。"""
    d = os.path.join(OUT, f"lim_{lim:g}_{vlim:g}")
    os.makedirs(d, exist_ok=True)
    for f in ("control.h", "control.cpp", "kalman_gains.h"):
        s = open(os.path.join(CTRL, f), encoding="utf-8").read()
        if f == "control.h":
            s, n = re.subn(r"kMaxPosError = [\d.]+f", f"kMaxPosError = {float(lim)}f", s)
            assert n == 1
            s, n = re.subn(r"kMaxSpeedError = [\d.]+f", f"kMaxSpeedError = {float(vlim)}f", s)
            assert n == 1
        open(os.path.join(d, f), "w", encoding="utf-8").write(s)
    subprocess.run(["g++", "-std=c++17", "-O2", "-shared", "-fPIC", "-I" + d, os.path.join(d, "control.cpp"),
                    os.path.join(HERE, "ctrl_api.cpp"), "-o", os.path.join(OUT, f"libctrl_{lim:g}_{vlim:g}.so")], check=True)


def cases(kfs):
    c = [dict(dist=s * d, v=v, h=h, hold=hold, bl=bl, kf=kf)
         for s, d, v, h, hold, bl, kf in itertools.product((1, -1), (0.05, 0.1, 0.2, 0.3), (0.1, 0.3), (0.03, 0.07), (0, 2), (None, 2.0), kfs)]
    # 押さずに、傾きの基準がずれたまま立てる（ずれの上限が小さすぎると流れる）
    c += [dict(bias=b, bl=bl, kf=kf) for b, bl, kf in itertools.product((-3, -1.5, 1.5, 3), (None, 2.0), kfs)]
    return c


def run(a):
    (lim, vlim), c = a
    r = Robot(backlash_deg=c["bl"], acc_lp_hz=4.8, lib=load_lib(f"libctrl_{lim:g}_{vlim:g}.so"))
    com = r.m.body_ipos[r.body]
    off = math.degrees(math.atan2(-com[1], com[2])) + c.get("bias", 0)
    for k, v in dict(dict(mode=1, turn_kp=0, deadband=0.06, lq_int=2, kf=c.get("kf", 6)), **c.get("set", {}), offset=round(off, 1)).items():   # 実機で使っている値
        assert r.set(k, v), k
    r.m.opt.noslip_iterations = 10
    r.reset()
    while r.held:
        r.step()
    x0, dist = r.x(), c.get("dist", 0)
    sgn = 1 if dist > 0 else -1
    push_t = abs(dist) / c["v"] if dist else 0
    end = 3 + push_t + c.get("hold", 0)
    f0, log = None, []
    for i in range(int((end + SECS) * 200)):
        t = i / 200
        up = r.d.xmat[r.body].reshape(3, 3)[:, 2]
        r.d.xfrc_applied[r.body] = 0
        if dist and 3 <= t < end:
            p = r.d.xpos[r.body] + c["h"] * up
            vel = np.cross(r.d.cvel[r.body][:3], p - r.d.subtree_com[0]) + r.d.cvel[r.body][3:]
            f0 = p[1] if f0 is None else f0
            goal = f0 + sgn * min(abs(dist), c["v"] * (t - 3))
            f = FINGER_K * (goal - p[1]) + FINGER_C * (sgn * c["v"] * (t - 3 < push_t) - vel[1])
            f = sgn * min(FINGER_MAX, max(0, sgn * f))
            r.d.xfrc_applied[r.body][:3] = [0, f, 0]
            r.d.xfrc_applied[r.body][3:] = np.cross(p - r.d.xipos[r.body], [0, f, 0])
        r.step()
        log.append((t, r.x() - x0, r.pitch(), r.u))
        if r.state != 1:
            break
    q = np.array(log)
    after = q[q[:, 0] >= end]
    d = dict(lim=[lim, vlim], **c, fell=r.state != 1, t_fell=float(q[-1, 0] - end))
    if not d["fell"]:
        d.update(end=float(q[-400:, 1].mean()), max=float(abs(q[:, 1]).max()), tilt=float(abs(after[:, 2]).max()), u=float(abs(after[:, 3]).max()))
    return d


if __name__ == "__main__":
    args, kfs = sys.argv[1:], (6,)
    if args[:1] == ["--kf"]:
        kfs, args = tuple(int(k) for k in args[1].split(",")), args[2:]
    lims = [tuple(float(v) for v in a.split(",")) for a in args] or [(100, 100), (0.08, 0.2)]
    for lim in lims:
        build(*lim)
    cs = cases(kfs)
    with Pool(max(1, os.cpu_count() - 4)) as p:
        res = p.map(run, [(lim, c) for lim in lims for c in cs], chunksize=1)
    json.dump(res, open(os.path.join(OUT, "finger.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    for lim in lims:
        a = [d for d in res if d["lim"] == list(lim)]
        push = [d for d in a if "dist" in d]
        ok = [d for d in push if not d["fell"]]
        during = sum(d["fell"] and d["t_fell"] < 0 for d in push)
        print(f"上限 {lim[0]:g} m・{lim[1]:g} m/s: 倒れた {len(push) - len(ok)}/{len(push)}（押している間 {during}・離した後 {len(push) - len(ok) - during}）、"
              f"離した後の傾き 平均 {np.mean([d['tilt'] for d in ok] or [0]):.1f}°")
        for k in ("v", "h", "kf"):
            print(f"   {k}:", {x: f"{sum(d['fell'] for d in push if d[k] == x)}/{sum(d[k] == x for d in push)}" for x in sorted({d[k] for d in push})}, end="")
        print("\n   基準ずれの移動 mm:", [(d["bias"], "倒れた" if d["fell"] else round(d["max"] * 1000)) for d in a if "bias" in d and d["bl"] is None])
