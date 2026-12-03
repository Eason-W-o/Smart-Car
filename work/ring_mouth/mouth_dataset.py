# -*- coding: utf-8 -*-
"""Mouth-frame dataset: frames where firmware saw a single-side opening,
labelled entry (turn-in follows) vs non-entry (no ring state follows).
Then rank image features by separation."""
import sys, os, csv
sys.path.insert(0, r"D:\智能车\work\ring_mouth")
import numpy as np
from common import *

RUNS = [187, 185, 184, 177, 190]
ENTRY_LEAD_MS = 800     # entry frames = [T-800, T]
NEG_GUARD_MS = 1600     # negative if no ring state in [ms, ms+1600]
LOST_MIN = 8


def entry_times(num):
    tel = load_telemetry(num)
    rd = load_ring_diag(num)
    ts = []
    # telemetry element 2/3 onsets
    e = tel["element"]; m = tel["ms"]
    prev = None
    for i in range(len(e)):
        v = int(e[i])
        if v in (2, 3) and prev != v:
            ts.append(m[i])
        prev = v
    # ring_diag stage 1/2 onsets
    st = rd["stage"]; rms = rd["ms"]; prev = None
    for i in range(len(st)):
        v = int(st[i])
        if v in (1, 2) and prev not in (1, 2):
            ts.append(rms[i])
        prev = v
    ts.sort()
    merged = []
    for t in ts:
        if not merged or t - merged[-1] > 800:
            merged.append(t)
    return merged


def ring_state_times(num):
    rd = load_ring_diag(num)
    return rd["ms"], rd["stage"]


def build():
    rows = []
    for num in RUNS:
        ent = entry_times(num)
        rd = load_ring_diag(num)
        rms = rd["ms"]; st = rd["stage"]
        both = rd["both"]; gap = rd["gap"]
        imgs = load_images(num)
        for ms, path in imgs:
            k = int(np.argmin(np.abs(rms - ms)))
            if abs(rms[k] - ms) > 120:
                continue
            single = (both[k] >= LOST_MIN) != (gap[k] >= LOST_MIN)
            if not single:
                continue
            # near an entry?
            near_entry = any(0 <= t - ms <= ENTRY_LEAD_MS for t in ent)
            if not near_entry:
                # ensure no ring state soon after
                m = (rms >= ms) & (rms <= ms + NEG_GUARD_MS)
                if st[m].max() >= 1 if m.any() else False:
                    # ring state right after -> still a positive-ish, skip
                    continue
                label = 0
            else:
                label = 1
            a = load_img(path)
            f = frame_features(a)
            rec = {"run": num, "ms": ms, "label": label, "element": 0, "stage": int(st[k]),
                   "L_lost": int(both[k]), "R_lost": int(gap[k]),
                   "Lvis": int(rd["turn"][k]), "Rvis": int(rd["needed"][k])}
            rec.update({kk: (float(vv) if isinstance(vv, float) else vv) for kk, vv in f.items()})
            rows.append(rec)
    cols = list(rows[0].keys())
    outp = os.path.join(WORK, "mouth_frames.csv")
    with open(outp, "w", newline="", encoding="utf-8") as fh:
        w = csv.DictWriter(fh, fieldnames=cols)
        w.writeheader(); w.writerows(rows)
    print(outp, len(rows))


if __name__ == "__main__":
    build()
