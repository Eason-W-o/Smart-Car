# -*- coding: utf-8 -*-
import sys, os
sys.path.insert(0, r"D:\智能车\work\ring_mouth")
import numpy as np
from common import *

num = int(sys.argv[1]) if len(sys.argv) > 1 else 187
imgs = load_images(num)
tel = load_telemetry(num)
rd = load_ring_diag(num)

# sample a few pixel stats
for ms, p in imgs[:2]:
    a = load_img(p)
    print("img", ms, a.shape, "unique", np.unique(a)[:6], "mean", a.mean())

wins = [(22600, 24400), (24400, 26600)]
for wi, (t0, t1) in enumerate(wins):
    sel = [(ms, p) for ms, p in imgs if t0 <= ms <= t1]
    frames = []
    for ms, p in sel:
        a = load_img(p)
        i = np.argmin(np.abs(tel["ms"] - ms))
        ei = int(tel["element"][i])
        frames.append((f"ms{ms} e{ei}", "", a))
    outp = os.path.join(WORK, f"sheet_{num}_win{wi}.png")
    contact_sheet(frames, outp, cols=7, scale=1.7)
    print(outp, len(frames))
