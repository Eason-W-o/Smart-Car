# -*- coding: utf-8 -*-
"""Pass 2: curve/saturation/error-distribution/stall detail for runs 156-169."""
import csv, json, os, io
import numpy as np

ROOT = r"D:\Codex File\dialogue file\无线串口项目\跑车记录"
OUT = r"D:\智能车\work\analysis_detail.json"

def f(x):
    try: return float(x)
    except Exception: return float("nan")

def find_dirs():
    dirs = {}
    for name in os.listdir(ROOT):
        p = os.path.join(ROOT, name)
        if not os.path.isdir(p): continue
        try: num = int(name.split("次")[0].replace("第",""))
        except Exception: continue
        if 156 <= num <= 169: dirs[num] = p
    return dict(sorted(dirs.items()))

def segs(mask):
    out=[]; i=0; n=len(mask)
    while i<n:
        if mask[i]:
            j=i
            while j+1<n and mask[j+1]: j+=1
            out.append((i,j)); i=j+1
        else: i+=1
    return out

def rnd(x,n=2):
    if x is None: return None
    try: x=float(x)
    except Exception: return None
    if np.isnan(x) or np.isinf(x): return None
    return round(x,n)

def load(d):
    rows=[]
    with io.open(os.path.join(d,"telemetry.csv"),encoding="utf-8-sig",newline="") as fh:
        for r in csv.DictReader(fh):
            if (r.get("phase") or "").strip()!="run": continue
            rows.append(r)
    return rows

def run(num,d):
    rows=load(d)
    if not rows: return {"num":num,"error":"empty"}
    ms=np.array([f(r["ms"]) for r in rows])
    err=np.array([f(r["error"]) for r in rows])
    vd=np.array([f(r["valid"]) for r in rows])
    el=np.array([f(r["element"]) for r in rows])
    sf=np.array([f(r["speed_factor"]) for r in rows])
    tgt=np.array([f(r["target"]) for r in rows])
    svo=np.array([f(r["servo_us"]) for r in rows])
    sl=np.array([f(r["speed_l"]) for r in rows]); sr=np.array([f(r["speed_r"]) for r in rows])
    sa=(sl+sr)/2.0
    dist=np.array([f(r["distance"]) for r in rows])
    setg=np.array([f(r["speed_setting"]) for r in rows])
    n=len(rows)
    res={"num":num,"n":n,"dur_s":rnd((ms[-1]-ms[0])/1000.0)}
    res["dist_max"]=rnd(dist.max())
    res["dist_per_s"]=rnd(dist.max()/((ms[-1]-ms[0])/1000.0),1)

    # speed_factor stats (curve factor)
    res["sf_min"]=rnd(sf.min(),3); res["sf_max"]=rnd(sf.max(),3)
    res["sf_med"]=rnd(np.median(sf),3)
    res["sf_p10"]=rnd(np.percentile(sf,10),3); res["sf_p25"]=rnd(np.percentile(sf,25),3)
    vals,cnts=np.unique(np.round(sf,2),return_counts=True)
    res["sf_hist"]={str(round(float(v),2)):int(c) for v,c in zip(vals,cnts) if c>20}

    # min-factor = curve frames
    sfmin=round(float(sf.min()),2)
    curve = sf <= sfmin+0.005
    res["curve_frames"]=int(curve.sum())
    res["curve_pct"]=rnd(100.0*curve.sum()/n)
    if curve.any():
        res["curve_target_med"]=rnd(np.median(tgt[curve]))
        res["curve_speed_med"]=rnd(np.median(sa[curve]))
        res["curve_err_p5"]=rnd(np.percentile(err[curve],5))
        res["curve_err_p50"]=rnd(np.percentile(err[curve],50))
        res["curve_err_p95"]=rnd(np.percentile(err[curve],95))
        res["curve_err_min"]=rnd(err[curve].min()); res["curve_err_max"]=rnd(err[curve].max())
        cfull=(svo[curve]>=1701)|(svo[curve]<=1355)
        res["curve_full_lock_pct"]=rnd(100.0*cfull.mean())
        res["curve_sat_hi_pct"]=rnd(100.0*(svo[curve]>=1701).mean())
        res["curve_sat_lo_pct"]=rnd(100.0*(svo[curve]<=1355).mean())
        res["curve_valid_pct"]=rnd(100.0*(vd[curve]==1).mean())
        # error sign bias: fraction negative (right)
        res["curve_err_neg_pct"]=rnd(100.0*(err[curve]<0).mean())
        # consecutive curve error beyond -40
        deep=(curve)&(err<=-40)
        ds=segs(deep); res["curve_deep_err40_frames"]=int(deep.sum())
        res["curve_deep_err40_segs"]=len(ds)
        res["curve_deep_err40_maxlen"]=int(max([b-a+1 for a,b in ds],default=0))
        deep2=(curve)&(np.abs(err)>=60)
        res["curve_deep_err60_frames"]=int(deep2.sum())
        # deepest segment detail
        det=[]
        for a,b in ds:
            if b-a+1>=4:
                det.append({"start_ms":rnd(ms[a]),"len":int(b-a+1),"err_min":rnd(err[a:b+1].min()),
                            "speed_med":rnd(np.median(sa[a:b+1])),"target":rnd(np.median(tgt[a:b+1])),
                            "svo_min":rnd(svo[a:b+1].min()),"svo_max":rnd(svo[a:b+1].max())})
        res["curve_deep_detail"]=det

    # overall error distribution
    for p in (1,5,50,95,99):
        res["err_p%d"%p]=rnd(np.percentile(err,p))
    res["err_min"]=rnd(err.min()); res["err_max"]=rnd(err.max())
    for th in (20,40,60,80):
        res["err_gt%d_frames"%th]=int((np.abs(err)>=th).sum())
        res["err_gt%d_pct"%th]=rnd(100.0*(np.abs(err)>=th).mean())

    # servo saturation overall
    res["sat_hi_frames"]=int((svo>=1701).sum()); res["sat_hi_pct"]=rnd(100.0*(svo>=1701).mean())
    res["sat_lo_frames"]=int((svo<=1355).sum()); res["sat_lo_pct"]=rnd(100.0*(svo<=1355).mean())
    # saturation segments >=4 frames
    for nm,mask in (("sat_hi",(svo>=1701)),("sat_lo",(svo<=1355))):
        ss=[(a,b) for a,b in segs(mask) if b-a+1>=4]
        res[nm+"_long_segs"]=len(ss)
        res[nm+"_long_maxlen"]=int(max([b-a+1 for a,b in ss],default=0))
        res[nm+"_long_frames"]=int(sum(b-a+1 for a,b in ss))

    # low-speed stalls (speed avg < 40, valid)
    low=(vd==1)&(sa<40)
    ls=[(a,b) for a,b in segs(low) if b-a+1>=5]
    res["stall_segs"]=len(ls)
    res["stall_frames"]=int(sum(b-a+1 for a,b in ls))
    res["stall_ms"]=rnd(float(sum(ms[b]-ms[a] for a,b in ls)))
    res["stall_detail"]=[{"start_ms":rnd(ms[a]),"len":int(b-a+1),"dur_ms":rnd(ms[b]-ms[a]),
                          "svo_med":rnd(np.median(svo[a:b+1])),"err_med":rnd(np.median(err[a:b+1])),
                          "el": [int(x) for x in np.unique(el[a:b+1])]} for a,b in ls]
    # steady straight speed: sf at max, valid, |err|<8, speed setting
    straight=(vd==1)&(np.abs(err)<8)&(sf>=sf.max()-0.005)
    res["straight_frames2"]=int(straight.sum())
    res["straight_speed2_med"]=rnd(np.median(sa[straight])) if straight.any() else None
    res["straight_setting"]=rnd(np.median(setg[straight])) if straight.any() else None
    res["straight_ratio"]=rnd(np.median(sa[straight])/np.median(setg[straight]),3) if straight.any() else None

    # lap estimate: full laps by distance
    # distance at 10%..90% of run, speed med
    res["speed_med_all_valid"]=rnd(np.median(sa[vd==1]))
    return res

def main():
    out={}
    for num,d in find_dirs().items():
        try: out[str(num)]=run(num,d)
        except Exception as e: out[str(num)]={"num":num,"error":repr(e)}
    io.open(OUT,"w",encoding="utf-8").write(json.dumps(out,ensure_ascii=False,indent=1))
    print("ok",OUT)

if __name__=="__main__":
    main()
