"""Reproduce simulator launch Z values using only archived start-view depth and height."""
import argparse
from pathlib import Path

import numpy as np

from benchmarks.replay.dataset import catalog
from tools.experiments.ego_support.surface import HEIGHTS, RIDGE, launch
from .audit import write_csv,require,read
from .evidence import file_hash


def ridge(view,ranges,height):
    """Cross-check the selected unarmed staging point without any object labels."""
    frame=view["frames"][3]
    require(frame["direction"]=="down" and frame["depth_type"]=="range","downward range required")
    k=np.array(view["K"]).reshape(3,3)
    yy,xx=np.indices(ranges.shape)
    ray=np.stack([xx,yy,np.ones_like(xx)],-1)@np.linalg.inv(k).T
    ray/=np.linalg.norm(ray,axis=2,keepdims=True)
    offsets=(ray@np.array(frame["optical_to_world"]).T)*ranges[:,:,None]
    east,north,dz=np.moveaxis(offsets,-1,0)
    up=height+dz
    good=np.isfinite(up)&(ranges>0)&(ranges<100)
    dn,de=RIDGE["north"],RIDGE["east"]
    line=up[good&(abs(north-dn)<.08)&(abs(east-de)<.25)]
    require(len(line)>=20 and np.ptp(line)<.1 and
            1.<-RIDGE["z"]-np.median(line)<1.2,"unstable ridge")
    for n in np.linspace(0,dn,10):
        for e in (-.25,0.,.25):
            require((good&(abs(north-n)<.15)&(abs(east-e)<.15)).sum()>=10,"insufficient overhead samples")
    band=up[good&(north>-.7)&(north<dn+.85)&(abs(east)<.85)]
    clearance=float(height-np.max(band))
    require(clearance>4.,"overhead clearance unavailable")
    return dict(ridge_height_m=float(np.median(line)),ridge_range_m=float(np.ptp(line)),
                min_observed_clearance_m=clearance,ridge_samples=len(line))


def verify(root,dataset,output):
    cases=[]
    derived={}
    for item in catalog(root,dataset):
        if item.group!="A4":
            continue
        source=item.folder/"step-000"/"view3.npz"
        if not source.is_file():
            continue
        ep=int(item.key)
        height=-item.task["start_pose"]["start_position"][2]
        with np.load(source,allow_pickle=False) as arrays:
            name="depth_perspective" if "depth_perspective" in arrays else "depth"
            image=arrays[name]
        row,col=np.array(image.shape)//2
        center=image[row-4:row+4,col-4:col+4]
        delta=float(np.median(center))
        require(0<delta<100 and np.isfinite(delta),"invalid ground range")
        raised=height-delta>1.
        if raised:
            derived[ep]=round(-height+delta-1.1,1)
        config=launch(ep)
        cases.append(dict(episode=ep,original_height_m=height,sensor=name,down_m=delta,
                         estimated_surface_m=height-delta,raised=int(raised),center_z_ned=derived.get(ep,0.),
                         z_ned=config["z"] if config else 0.,
                         north_m=config["north"] if config else 0.,east_m=config["east"] if config else 0.,
                         depth_sha256=file_hash(source)))
        if ep==22:
            cases[-1].update(ridge(read(source.parent/"views.json"),image,height))
    require(derived==HEIGHTS,"inconsistent surface defaults")
    write_csv(output,sorted(cases,key=lambda x:x["episode"]))
    print(len(cases),len(derived))


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("workspace",type=Path)
    p.add_argument("dataset",type=Path)
    p.add_argument("output",type=Path)
    a=p.parse_args()
    verify(a.workspace,a.dataset,a.output)
