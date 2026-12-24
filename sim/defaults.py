"""control.h の初期値（Params）のままで、2 つの制御が倒れず静かに立つか。
初期値を変えたら必ず通す。offset だけはシミュレーションの機体の釣り合い角（+ ずれ）に合わせ、ほかの値は触らない。
条件（制御ごとに 60）: 傾きを急に 3°・10° 足す × 機体のずれ 5 通り × ギアの遊びの有無、傾きの基準のずれ 4 通り × 遊びの有無、指で押す 32 通り。
使い方: python sim/defaults.py ['{"mode":0,"kp":0.14}' ...]   （引数は候補。初期値との違いだけを書く）
"""
import itertools
import json
import math
import os
import sys
from multiprocessing import Pool

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import finger  # noqa: E402
from core import Robot, load_lib  # noqa: E402

LIM = (0.08, 0.2)   # control.h の kMaxPosError・kMaxSpeedError
SECS = 15           # 押してから見る時間

CASES = [dict(push=s * p, h=h, ts=t, bl=bl) for (p, s), (h, t), bl in itertools.product(
    ((3, 1), (10, 1)), ((1, 1), (.7, .5), (.7, 1.5), (1.3, .5), (1.3, 1.5)), (None, 2.0))]
CASES += [dict(bias=b, bl=bl) for b, bl in itertools.product((-3, -1.5, 1.5, 3), (None, 2.0))]
CASES += [dict(dist=s * d, v=v, h=h, hold=0, bl=bl) for s, d, v, h, bl in itertools.product(
    (1, -1), (0.1, 0.3), (0.1, 0.3), (0.03, 0.07), (None, 2.0))]


def run(a):
    change, c = a
    if "dist" in c:
        r = finger.run((LIM, dict(c, set=change)))
        return dict(kind="指で押す", fell=r["fell"], end=abs(r.get("end", 0)))
    r = Robot(h_scale=c.get("h", 1), torque_scale=c.get("ts", 1), backlash_deg=c["bl"], acc_lp_hz=4.8, lib=load_lib())
    com = r.m.body_ipos[r.body]
    for k, v in change.items():
        assert r.set(k, v), (k, v)
    assert r.set("offset", math.degrees(math.atan2(-com[1], com[2])) + c.get("bias", 0))
    r.reset()
    while r.held:
        r.step()
    x0, log = r.x(), []
    for i in range((3 + SECS) * 200):
        if i == 600 and "push" in c:
            r.push(c["push"])
        r.step()
        log.append((r.x() - x0, r.pitch(), r.u))
        if r.state != 1:
            break
    q = np.array(log)
    last = q[-1000:]
    return dict(kind="基準のずれ" if "bias" in c else "急な傾き", fell=r.state != 1, end=abs(last[:, 0].mean()),
                sway=last[:, 1].std(), swing=np.ptp(last[:, 0]), u=last[:, 2].std())


if __name__ == "__main__":
    cands = [json.loads(a) for a in sys.argv[1:]] or [dict(mode=1), dict(mode=0)]
    finger.build(*LIM)
    with Pool(max(1, os.cpu_count() - 4)) as p:
        res = p.map(run, [(c, k) for c in cands for k in CASES], chunksize=1)
    bad = 0
    for i, c in enumerate(cands):
        R = res[i * len(CASES):(i + 1) * len(CASES)]
        print(json.dumps(c))
        for kind in ("急な傾き", "基準のずれ", "指で押す"):
            g = [r for r in R if r["kind"] == kind]
            ok = [r for r in g if not r["fell"]] or [dict(end=math.nan, sway=math.nan, swing=math.nan, u=math.nan)]
            bad += sum(r["fell"] for r in g if kind != "指で押す")
            s = f"  {kind}: 倒れた {sum(r['fell'] for r in g)}/{len(g)}、終わりの位置 最大 {max(r['end'] for r in ok) * 100:.1f} cm"
            if "sway" in ok[0]:
                s += (f"、終わり 5 秒の揺れ 傾き 最大 {max(r['sway'] for r in ok):.2f}°・位置の幅 最大 {max(r['swing'] for r in ok) * 1000:.0f} mm"
                      f"・出力 最大 {max(r['u'] for r in ok):.2f}")
            print(s)
    if len(sys.argv) == 1:
        assert bad == 0, "初期値のままで倒れる条件がある"
