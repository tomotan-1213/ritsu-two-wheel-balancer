"""坂・一定の力・押しで、カルマンフィルタ（kf 6）と外乱オブザーバ（kf 7・8）を比べる。
床のじわ滑り（MuJoCo の接触の近似で、坂に置いた物が毎秒 2 mm ほどずり落ちる）は noslip の計算で抑える。
坂は床を傾ける代わりに重力の向きを回す（上り坂が +）。立って 3 秒後から 2 秒かけて坂にする。
使い方: python sim/slope.py（先に cmake でのビルドと python sim/make_model.py が要る。条件ごとに並列、結果は sim/out/slope.json）
向きは直さない設定（turn_kp 0）なので、坂では倒れなくても横を向くことがある。向きのずれが大きい条件の、最後の 3 秒の位置は坂で止まった証拠にしない。
±10 度までで倒れたら終了コード 1（15 度と、モータの力 ×0.5 は表に残すだけ）。
"""
import json
import math
import os
import sys
from multiprocessing import Pool

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from core import OUT, Robot  # noqa: E402

SECS = 14


def cases():
    c = []
    for bl in (None, 2.0):
        for s in (0, 5, -5, 10, -10, 15, -15):
            c.append(dict(slope=s, bl=bl))
        for s in (10, -10):
            c.append(dict(slope=s, bl=bl, drive=0.1))
            c.append(dict(slope=s, bl=bl, start=1))
        for p in (3, 10):
            c.append(dict(slope=0, bl=bl, push=p))
        c.append(dict(slope=0, bl=bl, force=0.1))
        c.append(dict(slope=0, bl=bl, bias=2))
    for hs in (0.7, 1.3):
        for tq in (0.5, 1.5):
            for s in (5, 10):
                c.append(dict(slope=s, bl=None, hs=hs, tq=tq))
    return c


def run(a):
    kf, c = a
    r = Robot(h_scale=c.get("hs", 1), torque_scale=c.get("tq", 1), backlash_deg=c["bl"], acc_lp_hz=4.8)
    com = r.m.body_ipos[r.body]
    off = math.degrees(math.atan2(-com[1], com[2])) + c.get("bias", 0)
    for k, v in dict(mode=1, turn_kp=0, deadband=0.06, lq_int=2, kf=kf, offset=round(off, 1)).items():   # 実機で使っている値
        assert r.set(k, v), k
    r.m.opt.noslip_iterations = 10
    def tilt_floor(al):
        r.m.opt.gravity[:] = 9.81 * np.array([0, -math.sin(al), -math.cos(al)])
    if c.get("start"):   # 最初から坂の上で、鉛直に支えて手を離す
        tilt_floor(math.radians(c["slope"]))
        r.reset(c["slope"])
    else:
        r.reset()
    t0, log = None, []
    for i in range((SECS + 5) * 200):
        r.step()
        if r.held:
            continue
        t0 = i if t0 is None else t0
        t = (i - t0) / 200
        al = math.radians(c["slope"]) * (1 if c.get("start") else min(1, max(0, (t - 3) / 2)))
        tilt_floor(al)
        r.d.xfrc_applied[r.body][1] = c.get("force", 0) if t >= 3 else 0
        r.drive = c.get("drive", 0) if 7 <= t < 10 else 0
        if c.get("push") and abs(t - 3) < 1e-9:
            r.push(c["push"])
        log.append((t, r.x() - r.release_x, r.u, r.pitch(), r.out[7], r.yaw()))
        if r.state != 1 or t >= SECS:
            break
    q = np.array(log)
    e = q[q[:, 0] > SECS - 3]
    fell = r.state != 1 or len(e) < 100
    d = dict(kf=kf, **c, fell=fell, max_mm=float(abs(q[:, 1]).max() * 1000))
    if not fell:
        d.update(end_mm=float(e[:, 1].mean() * 1000), std_mm=float(e[:, 1].std() * 1000), u=float(e[:, 2].mean()),
                 tilt_std=float(e[:, 3].std()), dist=float(e[:, 4].mean()), yaw=float(abs(q[-1, 5])))
    return d


def label(c):
    s = f"坂 {c['slope']:+d}°"
    for k, n in (("start", "坂に置く"), ("drive", "走る"), ("push", "押し°"), ("force", "一定の力N"), ("bias", "基準ずれ°"), ("hs", "重心×"), ("tq", "力×")):
        if k in c:
            s += f" {n}{c[k]}"
    return s + (" 遊び" if c["bl"] else "")


if __name__ == "__main__":
    cs, kfs = cases(), (6, 7, 8)
    with Pool(max(1, os.cpu_count() - 4)) as p:
        res = p.map(run, [(k, c) for c in cs for k in kfs], chunksize=1)
    json.dump(res, open(os.path.join(OUT, "slope.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    print("各欄: 最大の移動 / 最後の 3 秒の位置の平均±揺れ [mm] / 傾きの揺れ [度] / 終わりの向きのずれ [度]")
    bad = 0
    for i, c in enumerate(cs):
        row = []
        for d in res[i * 3:i * 3 + 3]:
            row.append("倒れた" if d["fell"] else f"{d['max_mm']:4.0f}/{d['end_mm']:4.0f}±{d['std_mm']:4.1f}/{d['tilt_std']:.2f}/{d['yaw']:3.0f}°")
            bad += d["fell"] and d["kf"] > 6 and abs(c["slope"]) <= 10 and c.get("tq", 1) >= 1
        print(f"{label(c):32s}" + "".join(f"kf{k} {x:24s}" for k, x in zip(kfs, row)))
    print("±10 度までで倒れた数（kf 7・8）:", bad)
    sys.exit(bad > 0)
