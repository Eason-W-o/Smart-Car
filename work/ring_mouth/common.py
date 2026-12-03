# -*- coding: utf-8 -*-
"""Shared loader + per-frame image features for ring-mouth discrimination.

Binary image convention: 188 wide x 120 high, white(255)=track, black(0)=background/island.
Row y: 0 = far (top), 119 = near (bottom).
"""
import os, re, io, csv
import numpy as np
from PIL import Image, ImageDraw, ImageFont

ROOT = r"D:\Codex File\dialogue file\无线串口项目\跑车记录"
WORK = r"D:\智能车\work\ring_mouth"

RUNS = {
    187: "第187次_20261203_225048_已完成",
    185: "第185次_20261203_224435_已完成",
    184: "第184次_20261203_224405_不完整",
    177: "第177次_20261203_222736_已完成",
    190: "第190次_20261203_225706_已完成",
}


def run_dir(num):
    return os.path.join(ROOT, RUNS[num])


def load_telemetry(num):
    """Return dict of numpy arrays for phase=='run' rows (50 Hz)."""
    path = os.path.join(run_dir(num), "telemetry.csv")
    cols = None
    rows = []
    with io.open(path, encoding="utf-8-sig", newline="") as fh:
        rd = csv.DictReader(fh)
        cols = rd.fieldnames
        for r in rd:
            if (r.get("phase") or "").strip() != "run":
                continue
            rows.append(r)
    def col(name):
        out = []
        for r in rows:
            try:
                out.append(float(r[name]))
            except Exception:
                out.append(np.nan)
        return np.array(out)
    d = {c: col(c) for c in ["ms", "element", "valid", "error", "servo_us",
                             "speed_l", "speed_r", "distance"]}
    return d


def load_ring_diag(num):
    path = os.path.join(run_dir(num), "ring_diag.csv")
    with io.open(path, encoding="utf-8-sig", newline="") as fh:
        rd = csv.DictReader(fh)
        rows = list(rd)
    def col(name):
        out = []
        for r in rows:
            try:
                out.append(float(r[name]))
            except Exception:
                out.append(np.nan)
        return np.array(out)
    keys = ["ms", "stage", "votes", "misses", "both", "gap", "turn", "needed",
            "reason", "relatched", "p2_reason", "entry_elapsed_ms", "entry_counts"]
    return {k: col(k) for k in keys}


IMG_RE = re.compile(r"^(\d{10})_(\d{6})_binary\.png$")


def load_images(num):
    d = os.path.join(run_dir(num), "images")
    out = []
    for name in sorted(os.listdir(d)):
        m = IMG_RE.match(name)
        if not m:
            continue
        out.append((int(m.group(1)), os.path.join(d, name)))
    out.sort()
    return out


def load_img(path):
    im = Image.open(path).convert("L")
    a = np.array(im)
    return a  # uint8


def white(a):
    return a > 127


def row_runs(mask_row):
    """Return list of (start, end) inclusive white runs for a 1-D bool row."""
    out = []
    n = mask_row.shape[0]
    i = 0
    while i < n:
        if mask_row[i]:
            j = i
            while j + 1 < n and mask_row[j + 1]:
                j += 1
            out.append((i, j))
            i = j + 1
        else:
            i += 1
    return out


def label_black_components(black):
    """4-connected components of black pixels that do NOT touch the image border.
    Returns list of dicts sorted by area desc. Pure numpy BFS."""
    H, W = black.shape
    visited = np.zeros_like(black, dtype=bool)
    comps = []
    # seed: only interior black pixels; we BFS and mark reachable-from-border as background later
    # simpler: BFS from border black pixels to mark outside, then label the rest
    from collections import deque
    outside = np.zeros_like(black, dtype=bool)
    dq = deque()
    for x in range(W):
        for y in (0, H - 1):
            if black[y, x] and not outside[y, x]:
                outside[y, x] = True
                dq.append((y, x))
    for y in range(H):
        for x in (0, W - 1):
            if black[y, x] and not outside[y, x]:
                outside[y, x] = True
                dq.append((y, x))
    while dq:
        y, x = dq.popleft()
        for dy, dx in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            ny, nx = y + dy, x + dx
            if 0 <= ny < H and 0 <= nx < W and black[ny, nx] and not outside[ny, nx]:
                outside[ny, nx] = True
                dq.append((ny, nx))
    inner = black & ~outside
    # label inner components
    lab = np.zeros_like(black, dtype=np.int32)
    cur = 0
    for y in range(H):
        for x in range(W):
            if inner[y, x] and lab[y, x] == 0:
                cur += 1
                lab[y, x] = cur
                dq.append((y, x))
                pix = []
                while dq:
                    cy, cx = dq.popleft()
                    pix.append((cy, cx))
                    for dy, dx in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                        ny, nx = cy + dy, cx + dx
                        if 0 <= ny < H and 0 <= nx < W and inner[ny, nx] and lab[ny, nx] == 0:
                            lab[ny, nx] = cur
                            dq.append((ny, nx))
                ys = np.array([p[0] for p in pix]); xs = np.array([p[1] for p in pix])
                comps.append({
                    "area": len(pix),
                    "x0": int(xs.min()), "x1": int(xs.max()),
                    "y0": int(ys.min()), "y1": int(ys.max()),
                    "cx": float(xs.mean()), "cy": float(ys.mean()),
                })
    comps.sort(key=lambda c: -c["area"])
    return comps, inner, outside


def frame_features(a):
    """Core per-frame image features."""
    w = white(a)
    H, W = w.shape
    f = {}

    # --- per-row white run counts ---
    runs_per_row = [row_runs(w[y]) for y in range(H)]
    nrun = np.array([len(r) for r in runs_per_row])

    def band(y0, y1):
        sl = slice(y0, min(y1, H))
        return nrun[sl]

    for name, (y0, y1) in (("far", (20, 52)), ("mid", (52, 90)), ("near", (90, 120))):
        b = band(y0, y1)
        f[name + "_rows2"] = int((b >= 2).sum())          # rows with >=2 white segments
        f[name + "_rows3"] = int((b >= 3).sum())
        f[name + "_maxseg"] = int(b.max()) if len(b) else 0
        f[name + "_meanseg"] = float(b.mean()) if len(b) else 0.0
        f[name + "_n"] = int(len(b))

    # --- outer edges (leftmost/rightmost white) per row ---
    left = np.full(H, -1, dtype=np.int32)
    right = np.full(H, -1, dtype=np.int32)
    for y in range(H):
        rr = runs_per_row[y]
        if rr:
            left[y] = rr[0][0]
            right[y] = rr[-1][1]
    vis = left >= 0
    f["rows_track"] = int(vis.sum())

    # --- widths ---
    width = np.where(vis, right - left + 1, 0)

    def bmean(arr, y0, y1, mask=None):
        sl = slice(y0, min(y1, H))
        a2 = arr[sl]
        if mask is not None:
            a2 = a2[mask[sl]]
        if a2.size == 0:
            return float("nan")
        return float(a2.mean())

    for name, (y0, y1) in (("far", (20, 52)), ("mid", (52, 90)), ("near", (90, 120))):
        f[name + "_width"] = bmean(width, y0, y1, vis)
        f[name + "_left"] = bmean(left.astype(float), y0, y1, vis)
        f[name + "_right"] = bmean(right.astype(float), y0, y1, vis)

    # --- largest enclosed black component (island) ---
    black = ~w
    comps, inner, outside = label_black_components(black)
    f["island_n"] = len(comps)
    if comps:
        c = comps[0]
        f["isl_area"] = c["area"]
        f["isl_x0"] = c["x0"]; f["isl_x1"] = c["x1"]
        f["isl_y0"] = c["y0"]; f["isl_y1"] = c["y1"]
        f["isl_w"] = c["x1"] - c["x0"] + 1
        f["isl_h"] = c["y1"] - c["y0"] + 1
        f["isl_aspect"] = f["isl_w"] / max(1.0, f["isl_h"])
        f["isl_cx"] = c["cx"]; f["isl_cy"] = c["cy"]
        f["isl_fill"] = c["area"] / max(1.0, f["isl_w"] * f["isl_h"])
        # is island bounded left and right by white in its mid row?
        ymid = int(round(c["cy"]))
        rr = runs_per_row[min(H - 1, max(0, ymid))]
        f["isl_white_left"] = int(any(e < c["x0"] for s, e in rr))
        f["isl_white_right"] = int(any(s > c["x1"] for s, e in rr))
        f["isl_reaches_bottom"] = int(c["y1"] >= H - 3)
        f["isl_reaches_top"] = int(c["y0"] <= 2)
        if len(comps) > 1:
            f["isl2_area"] = comps[1]["area"]
            f["isl2_cx"] = comps[1]["cx"]; f["isl2_cy"] = comps[1]["cy"]
        else:
            f["isl2_area"] = 0; f["isl2_cx"] = -1; f["isl2_cy"] = -1
    else:
        for k in ("isl_area", "isl_x0", "isl_x1", "isl_y0", "isl_y1", "isl_w",
                  "isl_h", "isl_aspect", "isl_cx", "isl_cy", "isl_fill",
                  "isl_white_left", "isl_white_right", "isl_reaches_bottom",
                  "isl_reaches_top", "isl2_area", "isl2_cx", "isl2_cy"):
            f[k] = 0

    # --- black "hole" fraction per band (how much of the visible road region is black) ---
    for name, (y0, y1) in (("far", (20, 52)), ("mid", (52, 90)), ("near", (90, 120))):
        sl = slice(y0, min(y1, H))
        ww = w[sl]
        # road region per row = from first to last white
        tot = 0; blk = 0
        for yy in range(ww.shape[0]):
            r0 = left[y0 + yy]; r1 = right[y0 + yy]
            if r0 < 0:
                continue
            tot += (r1 - r0 + 1)
            blk += int((~ww[yy, r0:r1 + 1]).sum())
        f[name + "_holefrac"] = (blk / tot) if tot else float("nan")

    # --- midline (track center) per row and its trend ---
    cx = np.full(H, np.nan)
    for y in range(H):
        if vis[y]:
            cx[y] = (left[y] + right[y]) / 2.0
    # slope of center over mid band: fit line
    def slope(y0, y1):
        sl = slice(y0, y1)
        xs = cx[sl]
        m = ~np.isnan(xs)
        if m.sum() < 4:
            return float("nan")
        yy = np.arange(y0, y1)[m].astype(float)
        xx = xs[m]
        A = np.vstack([yy, np.ones_like(yy)]).T
        coef, *_ = np.linalg.lstsq(A, xx, rcond=None)
        return float(coef[0])
    f["center_slope_all"] = slope(10, 115)
    f["center_slope_far"] = slope(20, 52)
    f["center_slope_mid"] = slope(52, 90)
    f["center_slope_near"] = slope(85, 118)

    # --- widths trend: near width - far width (road widening as it approaches) ---
    f["width_far_minus_near"] = f["far_width"] - f["near_width"]

    # --- left/right edge slope (how quickly the left boundary retreats) ---
    def edge_slope(arr):
        sl = slice(15, 118)
        xs = arr[sl].astype(float)
        m = xs >= 0
        if m.sum() < 5:
            return float("nan")
        yy = np.arange(15, 118)[m].astype(float)
        xx = xs[m]
        A = np.vstack([yy, np.ones_like(yy)]).T
        coef, *_ = np.linalg.lstsq(A, xx, rcond=None)
        return float(coef[0])
    f["left_slope"] = edge_slope(left)
    f["right_slope"] = edge_slope(right)

    # --- symmetry: |left-0| vs |right-(W-1)| in near band; is a side open? ---
    f["near_left_open"] = int(np.nansum(left[90:120][vis[90:120]] > 6))
    f["near_right_open"] = int(np.nansum(right[90:120][vis[90:120]] < W - 7))

    # ---- mouth-specific features: black/white occupancy of fixed regions ----
    def frac_black(x0, x1, y0, y1):
        reg = w[y0:y1, x0:x1]
        return float((~reg).mean())

    def frac_white(x0, x1, y0, y1):
        reg = w[y0:y1, x0:x1]
        return float(reg.mean())

    # central window where the road should be if nothing blocks it
    f["ctr_black"] = frac_black(40, 148, 25, 105)      # 中央黑占比
    f["front_black"] = frac_black(70, 118, 25, 70)     # 正前方(远中)黑占比
    f["far_black"] = frac_black(20, 168, 15, 52)       # 远段整幅黑占比
    f["mid_black"] = frac_black(20, 168, 52, 90)
    f["near_black"] = frac_black(20, 168, 90, 120)
    f["topstrip_white"] = frac_white(20, 168, 0, 12)   # 顶端白带（远处路面）
    f["leftside_white"] = frac_white(0, 40, 60, 115)   # 左侧近中白占比
    f["rightside_white"] = frac_white(148, 188, 60, 115)
    # black run in rows 8..22 that separates top strip from main road
    sep = 0
    for y in range(8, 23):
        rr = row_runs(~w[y])
        sep = max(sep, max([e - s + 1 for s, e in rr], default=0))
    f["top_sep_black"] = sep
    # "island ahead": enclosed black blob in mid rows
    if comps:
        c = comps[0]
        blobs = [c2 for c2 in comps if c2["area"] >= 150]
        ahead = [c2 for c2 in blobs if c2["cy"] < 95]
        f["isl_ahead"] = int(len(ahead) > 0 and ahead[0]["area"] >= 250)
        f["isl_ahead_cx"] = ahead[0]["cx"] if ahead else -1.0
        f["isl_ahead_area"] = ahead[0]["area"] if ahead else 0
        f["isl_side"] = int(blobs[0]["cx"] >= 94) if blobs else 0  # 1=岛在右
    else:
        f["isl_ahead"] = 0; f["isl_ahead_cx"] = -1.0; f["isl_ahead_area"] = 0; f["isl_side"] = 0

    # ---- road "opening" descriptors ----
    # left-most white start and right-most white end, sampled in rows
    f["road_l_far"] = float(left[25]) if left[25] >= 0 else -1.0
    f["road_r_far"] = float(right[25]) if right[25] >= 0 else -1.0
    f["road_l_mid"] = float(left[70]) if left[70] >= 0 else -1.0
    f["road_r_mid"] = float(right[70]) if right[70] >= 0 else -1.0
    f["road_l_near"] = float(left[110]) if left[110] >= 0 else -1.0
    f["road_r_near"] = float(right[110]) if right[110] >= 0 else -1.0
    # white fraction of whole image
    f["white_frac"] = float(w.mean())

    # ---- vertical "white-black-white" (island sandwiched between two white bands) ----
    # For each column, a black run counts as a "vertical hole" if there is white
    # somewhere above it and somewhere below it -> 岛被前后两条白带夹住 = 向前分叉.
    hole_area = 0
    hole_cols = 0
    hole_y0 = 999
    hole_y1 = -1
    hole_x0 = 999
    hole_x1 = -1
    for x in range(W):
        col = w[:, x]
        ys = np.where(col)[0]
        if ys.size == 0:
            continue
        top = ys[0]
        bot = ys[-1]
        if bot - top < 6:
            continue
        have = False
        y = top + 1
        while y < bot:
            if not col[y]:
                s = y
                while y < bot and not col[y]:
                    y += 1
                e = y - 1
                if e - s + 1 >= 2:
                    hole_area += e - s + 1
                    have = True
                    hole_y0 = min(hole_y0, s)
                    hole_y1 = max(hole_y1, e)
                    hole_x0 = min(hole_x0, x)
                    hole_x1 = max(hole_x1, x)
            else:
                y += 1
        if have:
            hole_cols += 1
    f["vhole_area"] = hole_area
    f["vhole_cols"] = hole_cols
    f["vhole_y0"] = hole_y0 if hole_y1 >= 0 else -1
    f["vhole_y1"] = hole_y1
    f["vhole_x0"] = hole_x0 if hole_y1 >= 0 else -1
    f["vhole_x1"] = hole_x1
    # normalised: how much of the mid image is such a hole
    f["vhole_frac"] = hole_area / float(H * W)

    return f


def annotate(a, title, sub=None, scale=1.6):
    h, w = a.shape
    im = Image.fromarray(a).convert("RGB")
    im = im.resize((int(w * scale), int(h * scale)), Image.NEAREST)
    pad = 26 if sub else 14
    out = Image.new("RGB", (im.width, im.height + pad), (30, 30, 30))
    out.paste(im, (0, 0))
    d = ImageDraw.Draw(out)
    try:
        font = ImageFont.truetype("arial.ttf", 12)
    except Exception:
        font = ImageFont.load_default()
    d.text((2, im.height + 1), title, fill=(255, 255, 0), font=font)
    if sub:
        d.text((2, im.height + 13), sub, fill=(0, 255, 255), font=font)
    return out


def contact_sheet(frames, path, cols=8, scale=1.6):
    """frames: list of (title, sub, array)."""
    tiles = [annotate(a, t, s, scale) for t, s, a in frames]
    tw, th = tiles[0].size
    rows = (len(tiles) + cols - 1) // cols
    sheet = Image.new("RGB", (cols * tw, rows * th), (0, 0, 0))
    for i, t in enumerate(tiles):
        sheet.paste(t, ((i % cols) * tw, (i // cols) * th))
    sheet.save(path)
    return path
