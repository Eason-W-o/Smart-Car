# -*- coding: utf-8 -*-
"""All frames in a time window, big scale."""
import sys, os
sys.path.insert(0, r"D:\智能车\work\ring_mouth")
import numpy as np
from common import *

num = int(sys.argv[1]); t0 = int(sys.argv[2]); t1 = int(sys.argv[3])
tag = sys.argv[4] if len(sys.argv) > 4 else f"{t0}_{t1}"
imgs = load_images(num)
tel = load_telemetry(num)
rd = load_ring_diag(num)
sel = [(ms, p) for ms, p in imgs if t0 <= ms <= t1]
frames = []
for ms, p in sel:
    a = load_img(p)
    i = int(np.argmin(np.abs(tel["ms"] - ms)))
    j = int(np.argmin(np.abs(rd["ms"] - ms)))
    frames.append((f"{ms}", f"e{int(tel['element'][i])} s{int(rd['stage'][j])} r{int(rd['relatched'][j])}", a))
outp = os.path.join(WORK, f"full_{num}_{tag}.png")
contact_sheet(frames, outp, cols=6, scale=1.55)
print(outp, len(frames))
