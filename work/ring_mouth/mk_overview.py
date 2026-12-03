# -*- coding: utf-8 -*-
"""Overview sheet of a whole run: every Nth frame, labelled ms/element/rd-stage."""
import sys, os
sys.path.insert(0, r"D:\智能车\work\ring_mouth")
import numpy as np
from common import *

num = int(sys.argv[1])
step = int(sys.argv[2]) if len(sys.argv) > 2 else 4
imgs = load_images(num)
tel = load_telemetry(num)
rd = load_ring_diag(num)

frames = []
for k in range(0, len(imgs), step):
    ms, p = imgs[k]
    a = load_img(p)
    i = int(np.argmin(np.abs(tel["ms"] - ms)))
    ei = int(tel["element"][i])
    j = int(np.argmin(np.abs(rd["ms"] - ms)))
    st = int(rd["stage"][j])
    frames.append((f"{ms}", f"e{ei} s{st}", a))

outp = os.path.join(WORK, f"overview_{num}.png")
contact_sheet(frames, outp, cols=17, scale=0.72)
print(outp, len(frames))
