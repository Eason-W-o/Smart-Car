# -*- coding: utf-8 -*-
"""4x4 regional black-fraction grid, plus per-row white-run stats; compact print."""
import sys, os
sys.path.insert(0, r"D:\智能车\work\ring_mouth")
import numpy as np
from common import *

XED = [0, 47, 94, 141, 188]
YED = [0, 30, 60, 90, 120]


def grid(a):
    w = white(a)
    g = np.zeros((4, 4))
    for i in range(4):
        for j in range(4):
            g[i, j] = (~w[YED[i]:YED[i + 1], XED[j]:XED[j + 1]]).mean()
    return g


def show(num, mss):
    imgs = {m: p for m, p in load_images(num)}
    print(f"--- run {num}: rows=far..near, cols=left..right (black frac %%)")
    print("  ms     " + "  ".join(f"{i}{j}" for i in range(4) for j in range(4)))
    for ms in mss:
        if ms not in imgs:
            print(f"  {ms} MISSING"); continue
        g = (grid(load_img(imgs[ms])) * 100).round(0).astype(int)
        print(f"  {ms} " + " ".join(f"{v:3d}" for v in g.flatten()))


if __name__ == "__main__":
    num = int(sys.argv[1])
    mss = [int(x) for x in sys.argv[2].split(",")]
    show(num, mss)
