"""押し（10°）と坂（10°）の時間の変化を描く。出力: docs/figures/push.png・slope.png
使い方: python sim/plot.py（先に cmake でのビルドと python sim/make_model.py が要る）
"""
import math
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from core import HERE, Robot  # noqa: E402

FIG = os.path.join(HERE, "..", "docs", "figures")
HAVE = {f.name for f in font_manager.fontManager.ttflist}
FONTS = [f for f in ("Noto Sans CJK JP", "Noto Sans JP", "BIZ UDGothic") if f in HAVE]   # 日本語の字体。無ければ文字が四角になる
plt.rcParams.update({"font.family": FONTS + ["sans-serif"], "font.size": 12,
                     "axes.spines.top": False, "axes.spines.right": False, "axes.unicode_minus": False})


def run(secs, push=0, slope=0, **params):
    """離して 3 秒後に傾きを push 度足す、または 2 秒かけて slope 度の上り坂にする。[時刻, 傾き, 位置 mm, 向き]"""
    r = Robot(acc_lp_hz=4.8)
    com = r.m.body_ipos[r.body]
    for k, v in dict(params, offset=math.degrees(math.atan2(-com[1], com[2]))).items():
        assert r.set(k, v), k
    r.m.opt.noslip_iterations = 10
    r.reset()
    while r.held:
        r.step()
    log = []
    for i in range(int(secs * 200)):
        t = i / 200
        al = math.radians(slope) * min(1, max(0, (t - 3) / 2))   # 床の代わりに重力の向きを回す
        r.m.opt.gravity[:] = 9.81 * np.array([0, -math.sin(al), -math.cos(al)])
        if push and i == 600:
            r.push(push)
        r.step()
        log.append((t, r.pitch(), (r.x() - r.release_x) * 1000, abs(r.yaw())))
    assert r.state == 1, "倒れた"
    return np.array(log).T


def draw(name, runs, mark, rows, legend):
    fig, ax = plt.subplots(rows, 1, figsize=(8, 2.5 * rows), sharex=True, layout="constrained")
    for (label, data), color, ls in zip(runs, ("#777777", "#0b5cad"), ("--", "-")):
        for a, y in zip(ax, data[1:]):
            a.plot(data[0], y, color=color, ls=ls, label=label)
    for a, y in zip(ax, ("傾き [度]", "位置 [mm]", "向きのずれ [度]")):
        a.set_ylabel(y)
        a.axvline(3, color="#bbbbbb", lw=1)
    ax[0].set_title(mark, loc="left", fontsize=12)
    ax[0].legend(frameon=False, loc=legend)
    ax[-1].set_xlabel("手を離してからの時間 [秒]")
    fig.savefig(os.path.join(FIG, name), dpi=130)


if __name__ == "__main__":
    draw("push.png", [("PID 制御", run(12, push=10, mode=0)), ("状態フィードバック（kf 6）", run(12, push=10, mode=1, kf=6))],
         "3 秒の時点で傾きを急に 10° 足す", 2, "upper right")
    draw("slope.png", [("カルマンフィルタ（kf 6）", run(20, slope=10, mode=1, kf=6)), ("外乱オブザーバ（kf 8）", run(20, slope=10, mode=1, kf=8))],
         "3 秒から 5 秒にかけて 10° の上り坂にする", 3, "lower center")
