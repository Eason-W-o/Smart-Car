# -*- coding: utf-8 -*-
"""Compute a feature battery on curated mouth windows and print compact rows."""
import sys, os
sys.path.insert(0, r"D:\智能车\work\ring_mouth")
import numpy as np, csv
from common import *

EVENTS = [
    # (run, tag, t0, t1, label)  label 1 = entry mouth (turn-in follows), 0 = pass-by mouth
    (177, "E1-entry-1.18s", 10590, 11830, 1),
    (185, "E2-entry-5.37s", 4710, 5510, 1),
    (184, "E3-entry-21.9s", 21780, 22080, 1),
    (187, "E4-entry-25.8s", 24500, 25340, 1),
    (177, "N1-exit-16.0s", 14740, 16320, 0),
    (185, "N2-exit-10.9s", 10350, 11090, 0),
    (184, "N3-mouth-4.2s", 3530, 4990, 0),
    (184, "N4-mouth-5.4s", 5150, 5830, 0),
    (190, "N5-mouth-6.6s", 6030, 6990, 0),
    (190, "N6-mouth-25.0s", 24500, 25620, 0),
    (190, "N7-mouth-28.2s", 27860, 28660, 0),
    (190, "N8-mouth-32.4s", 32040, 33000, 0),
    (187, "N9-pass-23.2s", 22900, 23880, 0),
]

COLS = ["vhole_area", "vhole_cols", "vhole_y0", "vhole_y1", "vhole_frac",
        "isl_area", "isl_cx", "isl_cy", "white_frac", "ctr_black", "front_black",
        "far_black", "mid_black", "topstrip_white", "top_sep_black",
        "near_width", "mid_width", "far_width", "far_rows2", "mid_rows2",
        "left_slope", "right_slope", "center_slope_far"]


def main():
    rows = []
    for num, tag, t0, t1, label in EVENTS:
        imgs = [(m, p) for m, p in load_images(num) if t0 <= m <= t1]
        recs = []
        for ms, p in imgs:
            f = frame_features(load_img(p))
            rec = {"run": num, "tag": tag, "label": label, "ms": ms}
            for c in COLS:
                rec[c] = f.get(c, np.nan)
            recs.append(rec)
        rows.extend(recs)
        print(f"===== {tag}  (run{num}, label={label})")
        hdr = "  ms   " + " ".join(f"{c[:7]:>7s}" for c in COLS)
        print(hdr)
        for r in recs:
            print(f" {r['ms']:6d} " + " ".join(
                (f"{r[c]:7.2f}" if isinstance(r[c], float) else f"{r[c]:7d}") for c in COLS))
    with open(os.path.join(WORK, "event_frames.csv"), "w", newline="", encoding="utf-8") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0].keys()))
        w.writeheader(); w.writerows(rows)


if __name__ == "__main__":
    main()
