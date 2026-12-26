"""Frozen path-ranking diagnostic. Test perturbations never enter the selector."""
from pathlib import Path
import math
import time
import sys

import cv2
import numpy as np
from analysis_utils import ROOT, emit, mean, paired, read
from pose_stress import offsets
from adapters.airsim.preview import preview
from benchmarks.replay.dataset import catalog
from benchmarks.replay.episode import states
from navigation_core.exploration.adaptive import SPEC
from navigation_core.exploration.scoring import check_segments, gain
from analysis_utils import legacy_support as supported_grid

CFG=SPEC["discrete"]


def audit_points(xy,radius,deg):
    for theta in (-deg,deg):
        c,s=math.cos(math.radians(theta)),math.sin(math.radians(theta))
        pivot=xy[0]+(xy-xy[0])@np.array([[c,s],[-s,c]])
        for i in range(16):
            a=(i+.5)*math.pi/8
            yield pivot+np.array([radius*math.cos(a),radius*math.sin(a)])


def variants(plan,grid,previous):
    origin=plan["origin"]
    for c in plan["candidates"]:
        if not c["feasible"]:
            continue
        names,points=preview(origin,c["route"])
        assert names==c["actions"] and len(names)<plan["budget"]
        take=names.index("forward")+1
        for short in (False,True):
            seq,poses=names,points
            if short:
                pt=points[take][:2]
                if names.count("forward")<=1 or any(math.dist(pt,p[:2])<CFG["visit_radius"] for p in previous):
                    continue
                seq,poses=preview(origin,[pt])
                if seq!=names[:take]:
                    continue
            outward=c["reason"]=="outward"
            if not check_segments(grid,poses,CFG,departing=outward)[0]:
                if short:
                    continue
                raise AssertionError("nominal plan mismatch")
            xy=np.asarray(poses)[:,:2]
            xy=xy[np.r_[True,np.any(np.diff(xy,axis=0)!=0,axis=1)]]
            robust=sum(check_segments(grid,t.tolist(),CFG,departing=outward)[0]
                       for k,yaw,t in offsets(xy,.25,3))
            yield dict(site=c["site"],primary=int(c["site"]==plan["action"]["site"] and not short),
                       short=int(short),source=c["reason"],travel_m=seq.count("forward")*CFG["step"],
                       turns=len(seq)-seq.count("forward"),gain=gain(grid,xy[-1],CFG["gain_range"]),
                       original_score=c["score"],test16=robust,xy=xy)


def choose(candidates):
    def key(c):
        return c["test16"],c["primary"],c["original_score"],-c["short"]
    return dict(B9=next(c for c in candidates if c["primary"]),
                rerank=max((c for c in candidates if not c["short"]),key=key),
                shorter=max(candidates,key=key))


def inspect(ep,details,anchor):
    support=supported_grid
    if anchor:
        from navigation_core.exploration.scoring import supported_grid as support
    name="anchor" if anchor else "corner-audit"
    d=read(ROOT/"experiments"/name/"episodes"/(ep.slug+".json"))
    snap=d["snapshots"][-1]
    rec=next(r for r in d["decisions"] if r["step"]==snap["step"] and r["variant"]=="B9")
    if not (rec["move_ok"] and rec["changed"]):
        return
    plan=snap["plans"]["B9"]
    old=list(states(ep))
    assert old[-1]["folder"].name==snap["step"]
    grid=support(old[-1]["folder"],plan["origin"],[s["folder"] for s in old[:-1]],True)
    tic=time.perf_counter()
    candidates=list(variants(plan,grid,[s["origin"] for s in old[:-1]]))
    decisions=choose(candidates)
    elapsed=(time.perf_counter()-tic)*1e3
    for k,c in decisions.items():
        row={a:b for a,b in c.items() if a!="xy"}
        for size,dist,yaw in (("light",.2,2),("heavy",.4,4)):
            row[size]=sum(check_segments(grid,t.tolist(),CFG,departing=c["source"]=="outward")[0]
                          for t in audit_points(c["xy"],dist,yaw))
        details.append(dict(episode=ep.key,step=rec["step"],split=ep.split,choice=k,ms=elapsed,
                            n_candidates=len(candidates),**row))


def compare(detail):
    base=[x for x in detail if x["choice"]=="B9"]
    assert len(base)==len({r["episode"] for r in base})>0
    for mode in ("rerank","shorter"):
        part=[x for x in detail if x["choice"]==mode]
        assert [r["episode"] for r in part]==[r["episode"] for r in base]
        for metric,denom in (("test16",16),("light",32),("heavy",32),("turns",1),("travel_m",1),("gain",1)):
            a,b=([r[metric]/denom for r in sub] for sub in (base,part))
            yield dict(choice=mode,metric=metric,**paired(a,b),
                       ref_all_pass=a.count(1) if denom>1 else None,
                       new_all_pass=b.count(1) if denom>1 else None)


if __name__=="__main__":
    cv2.setNumThreads(1)
    details=[]
    anchor="--anchor" in sys.argv
    dest=ROOT/"ablations"/("anchor" if anchor else "")
    for ep in catalog(Path(".."),Path("outside/UAV-ON-data")):
        if ep.group=="A4":
            inspect(ep,details,anchor)
    emit(dest/"robust_detail",details)
    stats=emit(dest/"robust_summary",compare(details))
    for s in stats:
        print(s["choice"],s["metric"],*[round(s[k],4) for k in ("ref","other","boot_low","boot_high")])
    print("ms",mean(r["ms"] for r in details))
