"""Recheck observed space at the frozen B9 landings, and isolate the synthetic incident."""
import argparse
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import shutil
import tempfile
from unittest.mock import patch

import cv2
import numpy as np

from adapters.airsim.preview import preview
from benchmarks.replay.dataset import catalog,read,save
from navigation_core.exploration.footprint import landing_support
from navigation_core.exploration.grid import rasterize,scaled_candidates
from navigation_core.exploration.scoring import check_segments,supported_grid
from navigation_core.exploration.robust import planar
from .closed_summary import ACT,receipt,sim
from .rear import DEFAULT,inputs,require
from .summarize import OUT,METRICS,export


def original(group,key,rec,grid):
    plan = rec["decisions"]["B9"]
    cmd,p = preview(rec["origin"],plan["action"]["route"])
    require(cmd==plan["audit"]["commands"],"not the frozen route")
    missing = landing_support(grid,cmd,p)
    return dict(group=group,key=key,step=rec["step"],n=len(missing),first=missing[0],
                last=missing[-1],worst=max(missing),kept=int(not any(missing)))


def frozen(ep):
    cv2.setNumThreads(1)
    if ep.group=="A4":
        for r in read(METRICS/"terminals.json"):
            if ep.key==r["key"] and r["decisions"]["B9"]["audit"]:
                obs = ep.observations()
                grid = supported_grid(obs[-1],r["origin"],obs[:-1],True)
                return [original(ep.group,ep.key,r,grid)]
        return []
    data,history,prior = [],[],[]
    for r in read(DEFAULT/"pre"/(ep.slug+".json"))["records"]:
        source = ep.folder/r["step"]
        origin = r["origin"]
        history.append(origin[:2])
        if r["decisions"]["B9"]["audit"]:
            with tempfile.TemporaryDirectory(dir=DEFAULT/"work") as tmp:
                path = Path(tmp)
                v,_ = inputs(source,4)
                save(path/"views.json",v)
                for frame in v["frames"]:
                    name = frame["id"]+".npz"
                    shutil.copyfile(source/name,path/name)
                scaled_candidates(path,prior,history)
                grid = supported_grid(path,origin,prior,True)
                require(float(grid.free.sum())*grid.res**2==r["free_m2"],"mask mismatch")
                data.append(original(ep.group,ep.key,r,grid))
        prior.append(source)
    return data


def forensic():
    r = next(t for t in receipt(OUT/"checks/paired.json.gz")["rows"] if t["contact"] and t["arm"]=="B9")
    boxes,yaw,_ = sim.scene(r["key"],r["family"])
    require(not r["noisy"], "only the nominal incident")
    p = [0.,0.,10.,yaw]
    obj = sim.controller("B9")
    prior,visits,used = [],[],0
    with tempfile.TemporaryDirectory(dir=DEFAULT/"work") as tmp:
        for i,(_,_,_,_,code) in enumerate(r["trace"]):
            d = Path(tmp)/str(i)
            sim.sensor(boxes,p,d)
            visits.append(p[:2])
            if i == len(r["trace"])-1:
                break
            prior.append(d)
            p,n,_,_,_=sim.motion(p,[ACT[k] for k in code],None,boxes)
            used+=n
        grid_sites,_ = scaled_candidates(d,prior,visits)
        g = supported_grid(d,p,prior,True)
        obj.history = [v+[10.,0.] for v in visits[:-1]]
        log = obj.plan(p,g,grid_sites,*sim.abstention(),60-used,30-2*i)
        cmd,poses = preview(p,log["action"]["route"])
        require(cmd==[ACT[k] for k in code],"must reproduce the final recorded commands")
        ok,_,clearance = check_segments(g,poses,obj.cfg)
        require(ok,"unexpected gate")
        raw = cv2.line
        def single(image,start,end,val,thickness):
            return raw(image,start,end,val,1)
        # Diagnostic only. The stored planner and measurement code are not changed.
        with patch.object(cv2,"line",single):
            thin,_=rasterize(prior+[d],p,False,mark_origin=False)
        end = np.asarray(poses[-1][:2])
        x,y = g.cell(end)
        delta = end-np.asarray(visits)
        length = np.linalg.norm(delta,axis=1)
        residual = [float(sim.hit(boxes,v,delta[k:k+1]/length[k])[0]-length[k]) for k,v in enumerate(visits)]
        missing = landing_support(g,cmd,poses)
        actual = ((boxes[:,:2]<=end)&(boxes[:,2:]>=end)).all(axis=1)
        require(actual.any() and max(residual)<0 and g.free[y,x] and not thin[y,x] and
                missing[-1]>0, "unconfirmed incident")
        save(METRICS/"incident.json",dict(key=r["key"],decision=i+1,offset=used,origin=p,
             route=planar(poses).tolist(),end_cell=[x,y],min_margin=clearance,map_margin=float(g.clear[y,x]),
             missing=missing,blocked_distances=residual,rectangle=boxes[actual][0].tolist(),
             grid_support=bool(g.seen[y,x]),single_pixel=bool(thin[y,x]),commands=code))
        np.savez_compressed(OUT/"diagnostics/incident.npz",seen=g.seen,free=g.free,wall=g.wall,thin=thin)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workers",type=int,default=3)
    args=parser.parse_args()
    cv2.setNumThreads(1)
    forensic()
    items = [e for e in catalog(Path(".."),Path("outside/UAV-ON-data")) if e.group!="D4"]
    with ProcessPoolExecutor(args.workers) as pool:
        data = export("edge-frozen",[row for part in pool.map(frozen,items) for row in part])
    require(len(data)==298,"missing exposures")
    print(len(data),"rechecked",sum(r["kept"] for r in data),"unchanged")


if __name__=="__main__":
    main()
