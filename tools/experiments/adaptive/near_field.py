"""Trace the exact rays contributing to A4's start and final no-site inflation masks."""
from pathlib import Path

import numpy as np
from analysis_utils import ROOT, read, emit
from benchmarks.replay.dataset import catalog
from navigation_core.geometry.projection import unproject


def analyze(ep,folders):
    current=folders[-1]
    o=np.asarray(read(current/"views.json")["origin"][:3])
    with np.load(str(current/"navigation-grid.npz")) as grid:
        wall=grid["wall"].astype(bool)
        clear=float(grid["clear"][100,100])
    js=[]
    for f in folders:
        v=read(f/"views.json")
        for fr in v["frames"]:
            with np.load(str(f/(fr["id"]+".npz"))) as data:
                depth=data["depth"][::2,::2]
                vi,ui=np.mgrid[:256:2,:256:2]
                world=unproject(fr,v["K"],ui,vi,depth)
                mask=((depth>.22)&(depth<v["max_depth"])&np.isfinite(depth)&(abs(world[...,2]-o[2])<1))
                xy=np.rint(100+(world[mask][:,:2]-o[:2])*[2,-2]).astype(int)
                band=np.linalg.norm(xy-100,axis=1)<7.05
                x,y=xy[band].T
                if not len(x):
                    continue
                assert wall[y,x].all()
                near=np.linalg.norm(world[mask][band][:,:2]-o[:2],axis=1)
                k=int(near.argmin())
                d=depth[mask][band]
                js.append(dict(episode=ep.key,split=ep.split,step=current.name,clear_m=clear,from_step=f.name,
                               historical=int(f!=current),direction=fr["direction"].split(",")[0],
                               samples=len(x),distinct=len(set(zip(x,y))),central=int(np.sum((x==100)&(y==100))),
                               nearest_m=float(near[k]),u=int(ui[mask][band][k]),v=int(vi[mask][band][k]),
                               measured_ray=float(d[k]),range_median=float(np.median(d))))
    return js


if __name__=="__main__":
    result=[]
    for ep in catalog(Path(".."),Path("outside/UAV-ON-data")):
        if ep.group!="A4":
            continue
        folders=ep.observations()
        if ep.metrics["reason"]=="no_site":
            result.extend(analyze(ep,folders))
        if not read(folders[0]/"choices.json") and (len(folders)>1 or ep.metrics["reason"]!="no_site"):
            result.extend(analyze(ep,folders[:1]))
    emit(ROOT/"metrics"/"close_rays",result)
    for pair in sorted({(int(row["episode"]),row["step"]) for row in result}):
        a=[r for r in result if (int(r["episode"]),r["step"])==pair]
        print(pair,round(a[0]["clear_m"],2),[(v,sum(r["samples"] for r in a if r["direction"]==v))
                                           for v in ("front","left","right","down")],sum(r["central"] for r in a))
