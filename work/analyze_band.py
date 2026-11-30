# -*- coding: utf-8 -*-
"""Pass 3: band budget, target-vs-actual speed gap, pwm, lap pace."""
import csv, json, os, io
import numpy as np

ROOT = r"D:\Codex File\dialogue file\无线串口项目\跑车记录"
OUT  = r"D:\智能车\work\analysis_band.json"

def f(x):
    try: return float(x)
    except Exception: return float("nan")

def find_dirs():
    dirs={}
    for name in os.listdir(ROOT):
        p=os.path.join(ROOT,name)
        if not os.path.isdir(p): continue
        try: num=int(name.split("次")[0].replace("第",""))
        except Exception: continue
        if 156<=num<=169: dirs[num]=p
    return dict(sorted(dirs.items()))

def rnd(x,n=2):
    if x is None: return None
    x=float(x)
    if np.isnan(x) or np.isinf(x): return None
    return round(x,n)

def run(num,d):
    rows=[r for r in csv.DictReader(io.open(os.path.join(d,"telemetry.csv"),encoding="utf-8-sig",newline=""))
          if (r.get("phase") or "").strip()=="run"]
    if not rows: return {"num":num,"error":"empty"}
    ms=np.array([f(r["ms"]) for r in rows]); err=np.array([f(r["error"]) for r in rows])
    vd=np.array([f(r["valid"]) for r in rows]); el=np.array([f(r["element"]) for r in rows])
    sf=np.array([f(r["speed_factor"]) for r in rows]); tgt=np.array([f(r["target"]) for r in rows])
    svo=np.array([f(r["servo_us"]) for r in rows])
    sl=np.array([f(r["speed_l"]) for r in rows]); sr=np.array([f(r["speed_r"]) for r in rows])
    sa=(sl+sr)/2.0
    pl=np.array([f(r["pwm_l"]) for r in rows]); pr=np.array([f(r["pwm_r"]) for r in rows])
    pa=(pl+pr)/2.0
    stg=np.array([f(r["speed_setting"]) for r in rows])
    dist=np.array([f(r["distance"]) for r in rows])
    n=len(rows); dur=(ms[-1]-ms[0])/1000.0
    res={"num":num,"n":n,"dur_s":rnd(dur),"dist":rnd(dist.max()),"dist_per_s":rnd(dist.max()/dur,1)}
    sfmin=round(float(sf.min()),2); sfmax=round(float(sf.max()),2)
    res["sf_min"]=sfmin; res["sf_max"]=sfmax; res["setting"]=rnd(np.median(stg))
    bands={
        "curve_min(sf=%.2f)"%sfmin: sf<=sfmin+0.005,
        "mid(%.2f~0.85)"%(sfmin): (sf>sfmin+0.005)&(sf<0.85),
        "high(0.85~0.95)": (sf>=0.85)&(sf<0.95),
        "straightband(sf>=0.95)": sf>=0.95,
    }
    bres={}
    for name,m in bands.items():
        if not m.any():
            bres[name]={"frames":0}; continue
        bres[name]={
            "frames":int(m.sum()), "pct":rnd(100.0*m.sum()/n),
            "target_med":rnd(np.median(tgt[m])),
            "speed_med":rnd(np.median(sa[m])),
            "pwm_med":rnd(np.median(pa[m])),
            "err_p50":rnd(np.median(err[m])),
            "err_abs_med":rnd(np.median(np.abs(err[m]))),
            "svo_med":rnd(np.median(svo[m])),
            "sat_any_pct":rnd(100.0*((svo[m]>=1700)|(svo[m]<=1356)).mean()),
            "err_neg_pct":rnd(100.0*(err[m]<0).mean()),
        }
    res["bands"]=bres
    # target vs actual gap in min band
    cm=bands["curve_min(sf=%.2f)"%sfmin]
    if cm.any():
        res["curve_target"]=rnd(np.median(tgt[cm]))
        res["curve_actual"]=rnd(np.median(sa[cm]))
        res["curve_gap_pct"]=rnd(100.0*(np.median(sa[cm])/np.median(tgt[cm])-1.0)) if np.median(tgt[cm])>0 else None
    sm=bands["straightband(sf>=0.95)"]
    if sm.any() and np.median(tgt[sm])>0:
        res["straight_target"]=rnd(np.median(tgt[sm]))
        res["straight_actual"]=rnd(np.median(sa[sm]))
        res["straight_gap_pct"]=rnd(100.0*(np.median(sa[sm])/np.median(tgt[sm])-1.0))
    # servo saturation robust
    res["sat_hi_1700_pct"]=rnd(100.0*(svo>=1700).mean())
    res["sat_lo_1356_pct"]=rnd(100.0*(svo<=1356).mean())
    res["sat_any_pct"]=rnd(100.0*((svo>=1700)|(svo<=1356)).mean())
    # 90-1700 or <=1360 during curve band with err>=40
    m=(np.abs(err)>=40)
    res["abs_err_ge40_frames"]=int(m.sum()); res["abs_err_ge40_pct"]=rnd(100.0*m.mean())
    if m.any():
        res["aerr40_sat_pct"]=rnd(100.0*((svo[m]>=1700)|(svo[m]<=1356)).mean())
        res["aerr40_pwm_med"]=rnd(np.median(pa[m]))
    # element 6 zebra frames & stop window
    z=(el==6)
    if z.any():
        idx=np.where(z)[0]
        res["zebra_first_ms"]=rnd(ms[idx[0]]); res["zebra_span_ms"]=rnd(ms[idx[-1]]-ms[idx[0]])
        res["zebra_speed_med"]=rnd(np.median(sa[z]))
    # overall
    res["speed_med"]=rnd(np.median(sa[vd==1]))
    res["pwm_med"]=rnd(np.median(pa))
    res["target_med"]=rnd(np.median(tgt))
    return res

out={}
for num,d in find_dirs().items():
    try: out[str(num)]=run(num,d)
    except Exception as e: out[str(num)]={"num":num,"error":repr(e)}
io.open(OUT,"w",encoding="utf-8").write(json.dumps(out,ensure_ascii=False,indent=1))
print("ok")
