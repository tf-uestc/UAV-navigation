"""Evaluation diagnostic only: compare projected measurements to independent visible surfaces."""
import argparse
from collections import Counter
from pathlib import Path
import numpy as np

from .judge import read,reference,classification
from .sensors import read_observation
from navigation_core.storage import write_json


def stats(values):
    a=np.asarray(values)
    if not len(a):
        return dict(n=0)
    return dict(n=len(a),within05=int(np.sum(abs(a)<=.5)),behind=int(np.sum(a>.5)),
                front=int(np.sum(a<-.5)),p50=float(np.median(a)),mae=float(np.mean(abs(a))),
                percentiles=np.percentile(a,[1,5,10,25,50,75,90,95,99]).round(4).tolist())


def probe(root,r):
    i=r["id"]
    gd=root/"evaluation"/i
    gt,m=reference(gd)
    cam,scans=read_observation(root/"sensor"/i)
    record=dict(id=i,object=r["object"],channel=r["channel"],category=classification(gt),
                distance=gt.get("surface_m"),condition=r["condition"],mask_n=gt["mask_repeat_pixels"])
    with np.load(gd/"plane.npz",allow_pickle=False) as f:
        plane=f["planar"]
    def measure(ss):
        if not ss:
            return dict(in_frame=0,foreground=stats([]),all=stats([]),surface=stats([]))
        pts=np.vstack([s.points_enu for s in ss])
        uv,z=cam.project(pts)
        ok=(z>0.)&np.all((uv>=-.5)&(uv<511.5),axis=1)
        u,v=np.rint(uv[ok]).astype(int).T
        dist=np.linalg.norm(pts[ok]-cam.origin,axis=1)
        inside=m[v,u]>0
        ref=plane[v,u]*np.sqrt(1.+((u-255.5)/256.)**2+((v-255.5)/256.)**2)
        useful=np.isfinite(ref)&(ref>0)&(ref<70.)
        res=dist-ref
        return dict(in_frame=len(u),foreground=stats(res[inside&useful]),all=stats(res[useful]),
                    surface=stats(dist[inside]-gt["surface_m"]) if "surface_m" in gt else stats([]))
    record.update(last=measure(scans[-1:]),window=measure(scans))
    return record


def run(root,out):
    records=[probe(root,r) for r in read(root/"plan.json")]
    write_json(out,records)
    pop=[r for r in records if r["category"]=="observable"]
    def show(label,select):
        group=[r for r in pop if select(r)]
        valid=[r["window"]["surface"] for r in group]
        print(label,len(group),sum(v["n"]>0 for v in valid),sum(v.get("within05",0)>0 for v in valid),
              sum(v.get("within05",0)>=3 for v in valid),
              sum(v.get("n",0)>0 and v.get("behind",0)>.8*v["n"] for v in valid))
    print("label N any_hit any_within05 at_least3within05 mostly_behind")
    show("all",lambda r:True)
    for k in sorted({r["object"] for r in pop}):
        show(k,lambda r:r["object"]==k)
    for k in range(4):
        show("camera"+str(k),lambda r:r["channel"]==k)
    print("in-frame fraction within .5m (view median)",
          np.median([v["last"]["all"].get("within05",0)/max(1,v["last"]["all"]["n"]) for v in pop]))


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("root",type=Path)
    p.add_argument("out",type=Path)
    run(**vars(p.parse_args()))
