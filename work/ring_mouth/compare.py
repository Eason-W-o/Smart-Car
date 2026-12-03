# -*- coding: utf-8 -*-
"""Compact per-frame comparison table for labelled mouth events."""
import sys, os
sys.path.insert(0, r"D:\智能车\work\ring_mouth")
import numpy as np
from common import *

XED = [0, 47, 94, 141, 188]
YED = [0, 30, 60, 90, 120]


def grid_black(a):
    w = white(a)
    return np.array([[float((~w[YED[i]:YED[i + 1], XED[j]:XED[j + 1]]).mean())
                      for j in range(4)] for i in range(4)])


def feats(num, ms):
    """All frame features needed for the table (computed directly)."""
    imgs = dict(load_images(num))
    a = load_img(imgs[ms])
    f = frame_features(a)
    g = grid_black(a)
    return f, g


def row(num, ms, d):
    f, g = d[ms]
    return (f"{num:4d} {ms:6d} "
            f"wf={f['white_frac']:4.2f} ctr={f['ctr_black']:4.2f} fb={f['far_black']:4.2f} "
            f"mb={f['mid_black']:4.2f} "
            f"g[0]={g[0,0]:.2f},{g[0,1]:.2f},{g[0,2]:.2f},{g[0,3]:.2f} "
            f"g[1]={g[1,0]:.2f},{g[1,1]:.2f},{g[1,2]:.2f},{g[1,3]:.2f} "
            f"g[2]={g[2,0]:.2f},{g[2,1]:.2f},{g[2,2]:.2f},{g[2,3]:.2f} "
            f"nw={f['near_width']:5.1f} mw={f['mid_width']:5.1f} fw={f['far_width']:5.1f} "
            f"isl={int(f['isl_area']):5d}@({f['isl_cx']:5.1f},{f['isl_cy']:5.1f}) "
            f"slopeL={f['left_slope']:6.2f} slopeR={f['right_slope']:6.2f} "
            f"csfar={f['center_slope_far']:6.2f} "
            f"rows2={f['far_rows2']:2d}/{f['mid_rows2']:2d}/{f['near_rows2']:2d}")


EVENTS = {
    # (num, tag, t0, t1)
    "187 entry": (187, 24400, 26000),
    "187 pre(23160)": (187, 22900, 23860),
    "177 entry1": (177, 10500, 12000),
    "185 entry": (185, 4600, 5600),
    "184 entry": (184, 21600, 22200),
    "184 noentry(4.5k)": (184, 3500, 5100),
    "190 noentry(6.6k)": (190, 6000, 7100),
    "190 noentry(25k)": (190, 24400, 25600),
    "190 noentry(28k)": (190, 27800, 28600),
    "177 exit(16k)": (177, 14800, 16400),
    "185 exit(10.9k)": (185, 10300, 11200),
}

if __name__ == "__main__":
    for tag, (num, t0, t1) in EVENTS.items():
        imgs = [m for m, _ in load_images(num) if t0 <= m <= t1]
        cache = {}
        for ms in imgs:
            cache[ms] = feats(num, ms)
        print(f"===== {tag}")
        for ms in imgs:
            print(row(num, ms, cache))
