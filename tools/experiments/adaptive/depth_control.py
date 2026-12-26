"""Diagnostic only. No alternate maps produced here are admitted to navigation."""
from pathlib import Path

import cv2
import numpy as np
from analysis_utils import ROOT, emit, read
from benchmarks.replay.dataset import catalog
from navigation_core.geometry.projection import unproject


def audit(ep):
    def clearance(walls):
        w=np.logical_or.reduce(walls).astype(np.uint8)
        d=cv2.distanceTransform(1-w,cv2.DIST_L2,5)[100,100]
        return float(d)*.5 if w.any() else None

    first=ep.observations()[0]
    v=read(first/"views.json")
    center=np.asarray(v["origin"][:3])
    frames,raw=[],[]
    count=0
    valid_hint=None
    for f in v["frames"]:
        with np.load(str(first/(f["id"]+".npz"))) as data:
            for key,out in [("depth",frames),("depth_perspective",raw)]:
                if key not in data:
                    continue
                d=data[key][::2,::2]
                y,x=np.mgrid[:256:2,:256:2]
                xyz=unproject(f,v["K"],x,y,d)
                mask=(d>.22)&np.isfinite(d)&(d<v["max_depth"])&(abs(xyz[...,2]-center[2])<1)
                xy=np.rint(100+(xyz[mask][:,:2]-center[:2])*[2,-2]).astype(int)
                keep=(xy.min(axis=1)>=0)&(xy.max(axis=1)<=200)
                wall=np.zeros((201,201),np.uint8)
                wall[xy[keep,1],xy[keep,0]]=1
                out.append(wall)
                if f["direction"]=="down" and key=="depth":
                    incoming=np.all(xy==100,axis=1)
                    count=int(incoming.sum())
                    if count and "depth_perspective" in data:
                        valid_hint=float(np.median(data["depth_perspective"][::2,::2][mask][incoming]))
    with np.load(str(first/"navigation-grid.npz")) as z:
        assert np.array_equal(np.logical_or.reduce(frames),z["wall"].astype(bool))
    return dict(episode=ep.key,source=ep.metrics.get("source"),split=ep.split,
                empty=int(not read(first/"choices.json")),n_down=count,
                center_hit=int(any(w[100,100] for w in frames)),clear_m=clearance(frames),
                horizontal_only_m=clearance(frames[:3]),raw_available=int(len(raw)==4),
                raw_median_at_down=valid_hint,raw_center_hit=int(any(w[100,100] for w in raw)) if raw else None,
                raw_clear_m=clearance(raw) if raw else None)


if __name__=="__main__":
    cv2.setNumThreads(1)
    values=emit(ROOT/"metrics/depth_control",(audit(ep) for ep in catalog(
        Path(".."),Path("outside/UAV-ON-data")) if ep.group=="A4"))
    for row in values:
        if row["empty"]:
            print(row["episode"],row["clear_m"],row["horizontal_only_m"],row["raw_median_at_down"],row["raw_clear_m"])
