# -*- coding: utf-8 -*-
"""Evaluate the proposed mouth criterion on every frame of every run."""
import sys, os
sys.path.insert(0, r"D:\智能车\work\ring_mouth")
import numpy as np, csv
from common import *

RUNS = [187, 185, 184, 177, 190]


def gate_open(near_w, mid_w, far_w, white_frac, isl_area):
    """开阔/十字闸门: 整幅白且远段也宽 -> 不是环岛口"""
    if near_w >= 185 and mid_w >= 185:
        return True
    if far_w >= 150 and mid_w >= 170 and white_frac >= 0.75 and isl_area == 0:
        return True
    return False


def crit_a(f):
    return (f["topstrip_white"] >= 0.22 and f["far_black"] <= 0.55 and
            f["ctr_black"] <= 0.15 and f["white_frac"] >= 0.60 and
            f["near_width"] >= 155 and f["vhole_cols"] >= 45)


def crit_b(f):
    return (f["front_black"] >= 0.90 and f["ctr_black"] >= 0.80 and
            f["white_frac"] <= 0.40 and f["topstrip_white"] >= 0.20)


def crit_c(f):
    if f["topstrip_white"] <= 0.12:
        return True
    if f["far_black"] >= 0.70:
        return True
    return False


def main():
    recs = []
    for num in RUNS:
        tel = load_telemetry(num)
        rd = load_ring_diag(num)
        for ms, p in load_images(num):
            f = frame_features(load_img(p))
            i = int(np.argmin(np.abs(tel["ms"] - ms)))
            j = int(np.argmin(np.abs(rd["ms"] - ms)))
            a = bool(crit_a(f)) and not gate_open(f["near_width"], f["mid_width"],
                                                  f["far_width"], f["white_frac"], f["isl_area"])
            b = bool(crit_b(f))
            c = bool(crit_c(f))
            recs.append({"run": num, "ms": ms, "elem": int(tel["element"][i]),
                         "stage": int(rd["stage"][j]), "A": int(a), "B": int(b), "C": int(c),
                         "white": f["white_frac"], "ctr": f["ctr_black"],
                         "front": f["front_black"], "far": f["far_black"],
                         "top": f["topstrip_white"], "nearw": f["near_width"],
                         "midw": f["mid_width"], "farw": f["far_width"],
                         "isl": f["isl_area"], "vh": f["vhole_cols"]})
    with open(os.path.join(WORK, "criterion_eval.csv"), "w", newline="", encoding="utf-8") as fh:
        w = csv.DictWriter(fh, fieldnames=list(recs[0].keys()))
        w.writeheader(); w.writerows(recs)

    # 2-frame confirmation runs
    for num in RUNS:
        rs = [r for r in recs if r["run"] == num]
        print(f"===== run {num} ({len(rs)} frames)")
        # contiguous runs of A (with >=2 consecutive frames)
        runs = []
        cur = []
        for r in rs:
            if r["A"]:
                cur.append(r)
            else:
                if len(cur) >= 2:
                    runs.append(cur)
                cur = []
        if len(cur) >= 2:
            runs.append(cur)
        for c in runs:
            print(f"  A×{len(c)} frames: ms {c[0]['ms']}..{c[-1]['ms']}  "
                  f"{'stage=' + str(c[0]['stage']) + ' elem=' + str(c[0]['elem'])}")
        # B runs
        cur = []
        for r in rs:
            if r["B"]:
                cur.append(r)
            else:
                if len(cur) >= 2:
                    print(f"  B×{len(cur)} frames: ms {cur[0]['ms']}..{cur[-1]['ms']}")
                cur = []
        if len(cur) >= 2:
            print(f"  B×{len(cur)} frames: ms {cur[0]['ms']}..{cur[-1]['ms']}")


if __name__ == "__main__":
    main()
