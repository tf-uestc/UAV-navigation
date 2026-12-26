"""Matched *first* scans. Remove the fifth ray from the same capture for a geometry control."""
import math
import os
from pathlib import Path
import shutil
from tempfile import TemporaryDirectory

from analysis_utils import ROOT, emit, read, save
import cv2
import numpy as np
from adapters.airsim.preview import preview
from benchmarks.replay.dataset import catalog
from navigation_core.exploration.adaptive import SPEC
from navigation_core.exploration.grid import scaled_candidates, rasterize
from navigation_core.exploration.scoring import check_segments
from analysis_utils import legacy_support as supported_grid


def audit(folder,start):
    with np.load(str(folder/"navigation-grid.npz")) as g:
        measured=int(np.count_nonzero(g["seen"]))
        walls=int(np.count_nonzero(g["wall"]))
    grid=supported_grid(folder,start,[],True)
    sites=read(folder/"choices.json")
    any_move=0
    for s in sites:
        act,poses=preview(start,s["route"] or [[s["x"],s["y"]]])
        if len(act)<144 and check_segments(grid,poses,SPEC["discrete"])[0]:
            any_move+=1
    mean_path=float(np.mean([s["path_m"] for s in sites])) if sites else None
    return dict(original=measured*.25,obstacles=walls,finite=int(grid.seen.sum())*.25,mean_path=mean_path,
                known=int(grid.free.sum())*.25,clear=float(grid.clear[100,100]),
                candidates=len(sites),admitted=any_move)


def controlled(ep,pano):
    a,b=[e.folder/"step-000" for e in (ep,pano)]
    v,w=[read(p/"views.json") for p in (a,b)]
    assert len(w["frames"])==5 and len(v["frames"])==4
    assert math.dist(v["origin"][:3],w["origin"][:3])<1e-6
    assert abs(math.remainder(w["origin"][3]-v["origin"][3]-math.pi/2,2*math.pi))<1e-6
    cmd=read(pano.folder/"actions.json")
    assert [r["action"] for r in cmd[1:7]]==["rotl"]*6
    base=audit(a,v["origin"])
    full=audit(b,w["origin"])
    with TemporaryDirectory(dir=".") as tmp:
        t=Path(os.path.relpath(tmp))
        for i in range(4):
            shutil.copyfile(b/("view%d.npz"%i),t/("view%d.npz"%i))
        # Same four measurements in both arms. Rebuild first-pass candidates from scratch.
        save(t/"views.json",dict(w,origin=v["origin"],frames=w["frames"][:4]))
        choices,_=scaled_candidates(t,[],[v["origin"][:2]])
        save(t/"choices.json",choices)
        partial=audit(t,v["origin"])
        g=supported_grid(b,w["origin"],[],True)
        def check_old(o):
            return sum(check_segments(g,preview(o,s["route"] or [[s["x"],s["y"]]])[1],SPEC["discrete"])[0]
                       for s in choices)
        carried=check_old(v["origin"])
        turned=check_old(w["origin"])
    return dict(episode=ep.key,split=ep.split,reason=ep.metrics["reason"],size=ep.metrics["size"],
                base_sr=int(ep.metrics["sr"]),fixed_sr=int(pano.metrics["sr"]),
                **{f"{key}_{k}":v for key,x in [("measured4",base),("truncated",partial),("fixed",full)]
                   for k,v in x.items()},delta_m2=full["known"]-partial["known"],
                delta_obstacles=full["obstacles"]-partial["obstacles"],
                carried=carried,turned=turned,original_empty=int(not base["candidates"]),
                paired_start_clear=bool(partial["clear"]>=3.5),delta_admitted=full["admitted"]-partial["admitted"])


if __name__=="__main__":
    cv2.setNumThreads(1)
    eps={(ep.key,ep.group):ep for ep in catalog(Path(".."),Path("outside/UAV-ON-data"))}
    table=emit(ROOT/"metrics/rear_control",
               (controlled(e,eps[k,"A4-90"]) for (k,g),e in eps.items() if g=="A4"))
    for r in table:
        if r["original_empty"]:
            print(r["episode"],r["truncated_candidates"],r["fixed_candidates"],r["fixed_admitted"],
                  r["delta_m2"],r["base_sr"],r["fixed_sr"])
