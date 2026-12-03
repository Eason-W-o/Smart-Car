# -*- coding: utf-8 -*-
"""Final criterion evaluation on the labelled event windows (2-frame confirmation, <=200ms gap)."""
import sys, os
sys.path.insert(0, r"D:\智能车\work\ring_mouth")
import numpy as np
from common import *

EVENTS = [
    # (run, tag, t0, t1, trigger_ms or None, expect 'ENTRY'/'EXIT'/'SAME')
    (187, "187 口1(先过)", 22740, 24340, None, "EXIT"),
    (187, "187 入口", 24400, 25940, 25780, "ENTRY"),
    (187, "187 环内", 25940, 29520, None, "INSIDE"),
    (185, "185 入口", 4170, 5510, 5320, "ENTRY"),
    (185, "185 出环口", 10350, 11200, None, "EXIT"),
    (184, "184 口1", 3530, 5150, None, "SAME"),
    (184, "184 入口", 21780, 22080, 21860, "ENTRY"),
    (177, "177 先过口", 9050, 10590, None, "EXIT"),
    (177, "177 入口", 10590, 11830, 11800, "ENTRY"),
    (177, "177 出环口", 14740, 16320, None, "EXIT"),
    (190, "190 口A", 6030, 6990, None, "SAME"),
    (190, "190 口B", 24500, 25620, None, "SAME"),
    (190, "190 口C", 27860, 28660, None, "SAME"),
    (190, "190 口D", 32040, 33000, None, "SAME"),
]


def gate2(f):
    return (f["far_width"] >= 150 and f["mid_width"] >= 170 and
            f["white_frac"] >= 0.75 and f["isl_area"] == 0)


def crit_a(f):
    return (f["topstrip_white"] >= 0.22 and f["far_black"] <= 0.55 and
            f["ctr_black"] <= 0.15 and f["white_frac"] >= 0.60 and
            f["near_width"] >= 155 and f["vhole_cols"] >= 45)


def crit_b(f):
    return (f["front_black"] >= 0.90 and f["ctr_black"] >= 0.80 and
            f["white_frac"] <= 0.40 and f["topstrip_white"] >= 0.20)


def crit_exit_t(f):
    return f["topstrip_white"] <= 0.12 or f["far_black"] >= 0.70


def classify(f):
    if gate2(f):
        return "GATE"
    if crit_b(f):
        return "B"
    if crit_exit_t(f):
        return "EXIT-T"
    if crit_a(f):
        return "A"
    return "-"


def main():
    for num, tag, t0, t1, trig, expect in EVENTS:
        sel = [(m, p) for m, p in load_images(num) if t0 <= m <= t1]
        seq = []
        for ms, p in sel:
            f = frame_features(load_img(p))
            seq.append((ms, classify(f), f))
        # first 2-consecutive A (or B) with <=200ms gap
        def first2(code):
            for i in range(len(seq) - 1):
                if seq[i][1] == code and seq[i + 1][1] == code and seq[i + 1][0] - seq[i][0] <= 200:
                    return seq[i][0]
            return None
        fa = first2("A"); fb = first2("B")
        codes = "".join({"A": "A", "B": "B", "EXIT-T": "x", "GATE": "g", "-": "."}[s[1]] for s in seq)
        adv = ""
        if trig and (fa or fb):
            t = min(x for x in (fa, fb) if x)
            adv = f" advance={trig - t}ms"
        print(f"{tag:16s} expect={expect:7s} A@ {fa}  B@ {fb}{adv}")
        print(f"                 seq[{seq[0][0]}..{seq[-1][0]}] = {codes}")


if __name__ == "__main__":
    main()
