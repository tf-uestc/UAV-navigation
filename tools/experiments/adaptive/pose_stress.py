"""Post-freeze audit of fixed motions under map-relative pose perturbations."""
from collections import Counter
from functools import partial
import sys
from concurrent.futures import ProcessPoolExecutor
import math
from pathlib import Path

import cv2
import numpy as np

from analysis_utils import ROOT, by, emit, mean, read
from adapters.airsim.adaptive import commands
from benchmarks.replay.dataset import catalog
from benchmarks.replay.episode import states
from navigation_core.exploration.adaptive import SPEC
from navigation_core.exploration.scoring import check_segments
from analysis_utils import legacy_support as supported_grid

CONDITIONS=[(0.,0),(.1,0),(.25,0),(.5,0),(0.,1),(0.,3),(0.,5),(.25,3),(.5,5)]


def offsets(xy,radius,degrees):
    delta=xy-xy[0]
    for yaw in ((-degrees,degrees) if degrees else [0]):
        c,s=math.cos(math.radians(yaw)),math.sin(math.radians(yaw))
        rotated=delta@np.array([[c,s],[-s,c]])+xy[0] if yaw else xy
        for k in range(8 if radius else 1):
            a=k*math.pi/4
            shift=[radius*math.cos(a),radius*math.sin(a)]
            yield k,yaw,rotated+shift


def run(ep, anchor=False):
    cv2.setNumThreads(1)
    support=supported_grid
    if anchor:
        from navigation_core.exploration.scoring import supported_grid as support
    name="anchor" if anchor else "corner-audit"
    raw=read(ROOT/"experiments"/name/"episodes"/(ep.slug+".json"))
    items={(t["step"],t["variant"]):t for t in raw["decisions"]}
    old=[]
    out=[]
    for i,row in enumerate(states(ep)):
        pose=row["origin"]
        frame=raw["snapshots"][i]
        assert frame["step"]==row["folder"].name
        g=None
        cache={}
        for v in ("B0","B8","B9"):
            record=items[frame["step"],v]
            if not record["move_ok"] or "forward" not in record["actions"]:
                continue
            if g is None:
                g=support(row["folder"],pose,old,True)
            action=frame["plans"][v]["action"]
            acts,points=commands(pose,action)
            assert " ".join(acts)==record["actions"]
            xy=np.asarray(points)[:,:2]
            xy=xy[np.r_[True,np.any(np.diff(xy,axis=0)!=0,axis=1)]]
            outward=action["reason"]=="outward"
            for j,(rad,deg) in enumerate(CONDITIONS):
                key=(record["actions"],outward,j)
                if key not in cache:
                    result=[]
                    for k,yaw,p in offsets(xy,rad,deg):
                        ok,why,margin=check_segments(g,p.tolist(),SPEC["discrete"],departing=outward)
                        if j==0:
                            assert ok, (record["episode"],v,i,why)
                        result.append((k,yaw,"ok" if ok else why))
                    cache[key]=result
                r=cache[key]
                c=Counter(k for _,_,k in r)
                out.append(dict(variant=v,episode=ep.key,split=ep.split,step=i,source=record["reason"],
                                changed=record["changed"],forward=acts.count("forward"),radius_m=rad,
                                degrees=deg,directions=len(r),passed=c["ok"],ratio=c["ok"]/len(r),
                                survives=int(c["ok"]==len(r)),diagnoses=" ".join(k for _,_,k in r)))
        old.append(row["folder"])
    return out


def summary(records):
    for v in ("B0","B8","B9","B9-recovery"):
        for radius,yaw in CONDITIONS:
            sub=[r for r in records if r["variant"]==v[:2] and (v!="B9-recovery" or r["changed"]) and
                 r["radius_m"]==radius and r["degrees"]==yaw]
            c=Counter(k for r in sub for k in r["diagnoses"].split())
            yield dict(variant=v,radius_m=radius,degrees=yaw,states=len(sub),
                       tasks=len(by(sub,"episode")),all_pass=sum(r["survives"] for r in sub),
                       mean_ratio=mean(r["ratio"] for r in sub),directions_total=sum(c.values()),
                       **{k:c[k] for k in ("ok","unobserved","inflation","corner","obstacle","non_egress","outside")})


if __name__=="__main__":
    eps=[ep for ep in catalog(Path(".."),Path("outside/UAV-ON-data")) if ep.group=="A4"]
    anchor="--anchor" in sys.argv
    dest=ROOT/"ablations"/("anchor" if anchor else "")
    with ProcessPoolExecutor(max_workers=3) as pool:
        records=[r for part in pool.map(partial(run,anchor=anchor),eps) for r in part]
    emit(dest/"pose_detail",records)
    stats=emit(dest/"pose_stress",summary(records))
    for t in stats[-9:]:
        print(t["radius_m"],t["degrees"],t["all_pass"],t["states"],round(t["mean_ratio"],4))
