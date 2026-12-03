# -*- coding: utf-8 -*-
"""Dump per-frame image features + aligned telemetry/ring_diag for a run."""
import sys, os, csv
sys.path.insert(0, r"D:\智能车\work\ring_mouth")
import numpy as np
from common import *

KEYS = None


def dump(num, outname=None):
    imgs = load_images(num)
    tel = load_telemetry(num)
    rd = load_ring_diag(num)
    rows = []
    for ms, p in imgs:
        a = load_img(p)
        f = frame_features(a)
        i = int(np.argmin(np.abs(tel["ms"] - ms)))
        j = int(np.argmin(np.abs(rd["ms"] - ms)))
        rec = {"run": num, "ms": ms,
               "element": int(tel["element"][i]),
               "error": float(tel["error"][i]),
               "servo": float(tel["servo_us"][i]),
               "spd_l": float(tel["speed_l"][i]),
               "spd_r": float(tel["speed_r"][i]),
               "dist": float(tel["distance"][i]),
               "stage": int(rd["stage"][j]),
               "votes": int(rd["votes"][j]),
               "misses": int(rd["misses"][j]),
               "rd_both": int(rd["both"][j]),
               "rd_gap": int(rd["gap"][j]),
               "rd_turn": int(rd["turn"][j]),
               "rd_needed": int(rd["needed"][j]),
               "relatched": int(rd["relatched"][j]),
               }
        rec.update({k: (round(v, 3) if isinstance(v, float) else v) for k, v in f.items()})
        rows.append(rec)
    global KEYS
    KEYS = list(rows[0].keys())
    outp = os.path.join(WORK, outname or f"feat_{num}.csv")
    with open(outp, "w", newline="", encoding="utf-8") as fh:
        w = csv.DictWriter(fh, fieldnames=KEYS)
        w.writeheader()
        w.writerows(rows)
    print(outp, len(rows))
    return rows


if __name__ == "__main__":
    nums = [int(x) for x in sys.argv[1:]] or [187, 185, 184, 177, 190]
    for n in nums:
        dump(n)
