# -*- coding: utf-8 -*-
"""Analyze telemetry runs 156-169 from the 智能车 project."""
import csv, json, os, sys, io
import numpy as np

ROOT = r"D:\Codex File\dialogue file\无线串口项目\跑车记录"
OUT = r"D:\智能车\work\analysis_raw.json"

COLS = ["ms","run_id","sample_seq","frame_at","distance","dropped","mode","fault",
        "element","valid","threshold","confidence","zebra","fixed_pwm","error",
        "speed_factor","speed_setting","target","target_l","target_r","speed_l",
        "speed_r","pwm_l","pwm_r","servo_us","derivative","host_time","phase"]

def f(x):
    try:
        return float(x)
    except Exception:
        return float("nan")

def find_dirs():
    dirs = {}
    for name in os.listdir(ROOT):
        p = os.path.join(ROOT, name)
        if not os.path.isdir(p):
            continue
        # 第NNN次_...
        try:
            num = int(name.split("次")[0].replace("第", ""))
        except Exception:
            continue
        if 156 <= num <= 169:
            dirs[num] = p
    return dirs

def load_summary(d):
    fn = os.path.join(d, "summary.json")
    if not os.path.exists(fn):
        return {}
    with io.open(fn, encoding="utf-8") as fh:
        return json.load(fh)

def load_run(d):
    fn = os.path.join(d, "run.json")
    if not os.path.exists(fn):
        return {}
    with io.open(fn, encoding="utf-8") as fh:
        return json.load(fh)

def load_tel(d):
    fn = os.path.join(d, "telemetry.csv")
    if not os.path.exists(fn):
        return None
    rows = []
    with io.open(fn, encoding="utf-8-sig", newline="") as fh:
        rd = csv.DictReader(fh)
        for r in rd:
            if (r.get("phase") or "").strip() != "run":
                continue
            rows.append({c: f(r.get(c, "")) for c in COLS if c not in ("host_time","phase")})
    return rows

def segments(mask):
    """Return list of (start_idx, end_idx_inclusive) for True runs."""
    out = []
    i = 0
    n = len(mask)
    while i < n:
        if mask[i]:
            j = i
            while j + 1 < n and mask[j+1]:
                j += 1
            out.append((i, j))
            i = j + 1
        else:
            i += 1
    return out

def rnd(x, n=2):
    if x is None:
        return None
    if isinstance(x, float) and (np.isnan(x) or np.isinf(x)):
        return None
    return round(float(x), n)

def analyze(num, d):
    s = load_summary(d)
    rj = load_run(d)
    rows = load_tel(d)
    res = {"num": num, "dir": os.path.basename(d),
           "summary": {
               "stop_reason": s.get("stop_reason"),
               "incomplete": s.get("incomplete"),
               "samples": s.get("samples"),
               "run_samples": s.get("run_samples"),
               "complete_images": s.get("complete_images"),
               "missing_samples": s.get("missing_samples"),
               "max_sample_gap_ms": s.get("max_sample_gap_ms"),
               "max_image_gap_ms": s.get("max_image_gap_ms"),
               "max_abs_error": s.get("max_abs_error"),
               "max_camera_age_ms": s.get("max_camera_age_ms"),
               "receiver_stats": s.get("receiver_stats"),
               "warnings": s.get("warnings"),
               "connected_mid_run": s.get("connected_mid_run"),
               "profile_id": (s.get("profile_id") or "")[:8],
               "ring": s.get("ring"),
           }}
    if not rows:
        res["error"] = "no run-phase rows"
        return res

    ms   = np.array([x["ms"] for x in rows])
    el   = np.array([x["element"] for x in rows])
    vd   = np.array([x["valid"] for x in rows])
    err  = np.array([x["error"] for x in rows])
    spd  = np.array([x["speed_l"] for x in rows])   # speed_l is the measured speed
    spd_r= np.array([x["speed_r"] for x in rows])
    spd_avg = (spd + spd_r)/2.0
    svo  = np.array([x["servo_us"] for x in rows])
    tgt  = np.array([x["target"] for x in rows])
    drp  = np.array([x["dropped"] for x in rows])
    dist = np.array([x["distance"] for x in rows])
    ss   = np.array([x["speed_setting"] for x in rows])
    pwm_l= np.array([x["pwm_l"] for x in rows])
    pwm_r= np.array([x["pwm_r"] for x in rows])

    n = len(rows)
    res["n"] = n
    res["duration_ms"] = float(ms[-1] - ms[0]) if n > 1 else 0.0
    res["ms_first"] = float(ms[0]); res["ms_last"] = float(ms[-1])

    # element distribution
    vals, cnts = np.unique(el.astype(int), return_counts=True)
    res["element_counts"] = {int(v): int(c) for v, c in zip(vals, cnts)}
    res["element_pct"] = {int(v): rnd(100.0*c/n) for v, c in zip(vals, cnts)}

    # lost line
    lost = (vd == 0)
    res["lost_frames"] = int(lost.sum())
    res["lost_rate_pct"] = rnd(100.0*lost.sum()/n)
    segs = segments(lost)
    res["lost_seg_count"] = len(segs)
    res["lost_seg_lens"] = [int(b-a+1) for a, b in segs]
    long_segs = [(a, b) for a, b in segs if (b-a+1) >= 5]
    res["long_lost_seg_count"] = len(long_segs)
    res["long_lost_seg_frames"] = int(sum(b-a+1 for a, b in long_segs))
    res["long_lost_seg_pct"] = rnd(100.0*res["long_lost_seg_frames"]/n)
    res["lost_total_ms"] = rnd(float(sum(ms[b]-ms[a] for a, b in segs)))

    long_detail = []
    for a, b in long_segs:
        pre_a = max(0, a-15); pre_b = a-1
        if pre_b >= pre_a:
            pe = err[pre_a:pre_b+1]; ps = spd_avg[pre_a:pre_b+1]
            pv = vd[pre_a:pre_b+1]; pso = svo[pre_a:pre_b+1]
        else:
            pe = ps = pv = pso = np.array([])
        seg_e = err[a:b+1]
        long_detail.append({
            "start_ms": float(ms[a]), "end_ms": float(ms[b]),
            "len": int(b-a+1), "dur_ms": rnd(float(ms[b]-ms[a])),
            "pre_n": int(len(pe)),
            "pre_valid_ratio": rnd(float((pv==1).mean()*100)) if len(pv) else None,
            "pre_err_min": rnd(pe.min()) if len(pe) else None,
            "pre_err_max": rnd(pe.max()) if len(pe) else None,
            "pre_err_mean": rnd(pe.mean()) if len(pe) else None,
            "pre_speed_med": rnd(np.median(ps)) if len(ps) else None,
            "pre_servo_min": rnd(pso.min()) if len(pso) else None,
            "pre_servo_max": rnd(pso.max()) if len(pso) else None,
            "seg_err_min": rnd(seg_e.min()) if len(seg_e) else None,
            "seg_err_max": rnd(seg_e.max()) if len(seg_e) else None,
        })
    res["long_lost_detail"] = long_detail

    # straight speed: valid==1 and |error|<8
    st = (vd == 1) & (np.abs(err) < 8)
    res["straight_frames"] = int(st.sum())
    res["straight_speed_med"] = rnd(np.median(spd_avg[st])) if st.any() else None
    res["straight_speed_mean"] = rnd(spd_avg[st].mean()) if st.any() else None
    res["straight_speed_p25"] = rnd(np.percentile(spd_avg[st], 25)) if st.any() else None
    res["straight_speed_p75"] = rnd(np.percentile(spd_avg[st], 75)) if st.any() else None
    res["straight_speed_max"] = rnd(spd_avg[st].max()) if st.any() else None
    res["straight_err_med"] = rnd(np.median(err[st])) if st.any() else None

    # overall valid speed
    v1 = (vd == 1)
    res["valid_ratio_pct"] = rnd(100.0*v1.mean())
    res["speed_med_valid"] = rnd(np.median(spd_avg[v1])) if v1.any() else None

    # target median
    res["target_med"] = rnd(np.median(tgt)) if n else None
    res["target_setting_med"] = rnd(np.median(ss)) if n else None
    res["target_setting_min"] = rnd(ss.min()); res["target_setting_max"] = rnd(ss.max())
    vals2, cnts2 = np.unique(ss, return_counts=True)
    res["speed_setting_counts"] = {str(rnd(v,1)): int(c) for v, c in zip(vals2, cnts2)}

    # full lock servo
    full = (svo >= 1701) | (svo <= 1355)
    res["full_lock_frames"] = int(full.sum())
    res["full_lock_pct"] = rnd(100.0*full.mean())
    res["servo_min"] = rnd(svo.min()); res["servo_max"] = rnd(svo.max())
    res["servo_med"] = rnd(np.median(svo))
    res["servo_hi_frames"] = int((svo >= 1701).sum())
    res["servo_lo_frames"] = int((svo <= 1355).sum())
    # full lock during valid-only
    res["full_lock_pct_valid"] = rnd(100.0*full[v1].mean()) if v1.any() else None

    # cross (element==1)
    cross = (el == 1)
    res["cross_frames"] = int(cross.sum())
    res["cross_pct"] = rnd(100.0*cross.mean())
    csegs = segments(cross)
    res["cross_seg_count"] = len(csegs)
    res["cross_seg_lens"] = [int(b-a+1) for a, b in csegs]
    if cross.any():
        ce = err[cross]
        res["cross_err_min"] = rnd(ce.min()); res["cross_err_max"] = rnd(ce.max())
        res["cross_err_mean"] = rnd(ce.mean())
        res["cross_speed_med"] = rnd(np.median(spd_avg[cross]))
        res["cross_servo_min"] = rnd(svo[cross].min()); res["cross_servo_max"] = rnd(svo[cross].max())
        res["cross_valid_ratio_pct"] = rnd(100.0*v1[cross].mean())
    # cross segment detail (per segment error range)
    cdet = []
    for a, b in csegs:
        cdet.append({"start_ms": float(ms[a]), "len": int(b-a+1),
                     "err_min": rnd(err[a:b+1].min()), "err_max": rnd(err[a:b+1].max()),
                     "speed_med": rnd(np.median(spd_avg[a:b+1])),
                     "servo_min": rnd(svo[a:b+1].min()), "servo_max": rnd(svo[a:b+1].max())})
    res["cross_seg_detail"] = cdet

    # zebra (element==6)
    zeb = (el == 6)
    zsegs = segments(zeb)
    res["zebra_frames"] = int(zeb.sum()); res["zebra_seg_count"] = len(zsegs)
    res["zebra_seg_lens"] = [int(b-a+1) for a, b in zsegs]

    # left/right ring (element 2/3)
    for code, label in ((2, "ring_left"), (3, "ring_right")):
        m = (el == code)
        res[label+"_frames"] = int(m.sum())
        res[label+"_segs"] = len(segments(m))

    # dropped column
    res["dropped_sum"] = int(np.nansum(drp))
    res["dropped_max"] = rnd(np.nanmax(drp)) if n else None
    dvals, dcnts = np.unique(drp, return_counts=True)
    res["dropped_values"] = {str(int(v)): int(c) for v, c in zip(dvals, dcnts)}

    # distance / progress
    res["distance_max"] = rnd(dist.max())
    res["distance_last"] = rnd(dist[-1])

    # fault count
    fa = np.array([x["fault"] for x in rows])
    res["fault_nonzero"] = int((fa != 0).sum())
    # mode
    md = np.array([x["mode"] for x in rows])
    mvals, mcnts = np.unique(md, return_counts=True)
    res["mode_counts"] = {str(int(v)): int(c) for v, c in zip(mvals, mcnts)}

    # longest continuous straight-best window (valid==1 and |err|<8) length
    stsegs = segments(st)
    res["straight_seg_count"] = len(stsegs)
    res["straight_longest_seg"] = int(max([b-a+1 for a, b in stsegs], default=0))

    return res

def main():
    dirs = find_dirs()
    out = {}
    for num in sorted(dirs):
        try:
            out[str(num)] = analyze(num, dirs[num])
        except Exception as e:
            out[str(num)] = {"num": num, "dir": os.path.basename(dirs[num]), "error": repr(e)}
    with io.open(OUT, "w", encoding="utf-8") as fh:
        json.dump(out, fh, ensure_ascii=False, indent=1)
    print("wrote", OUT, "runs:", sorted(out.keys(), key=int))

if __name__ == "__main__":
    main()
