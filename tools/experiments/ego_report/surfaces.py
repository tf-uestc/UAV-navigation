"""Reproduce simulator launch Z values using only archived start-view depth and height."""
import argparse
from pathlib import Path

import numpy as np

from benchmarks.replay.dataset import catalog
from tools.experiments.ego_support.surface import HEIGHTS, launch
from .audit import write_csv,require
from .evidence import file_hash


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
                         estimated_surface_m=height-delta,raised=int(raised),z_ned=derived.get(ep,0.),
                         north_m=config["north"] if config else 0.,east_m=config["east"] if config else 0.,
                         depth_sha256=file_hash(source)))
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
