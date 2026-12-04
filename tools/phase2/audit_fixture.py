"""Independent evaluator only: compare Gazebo depth points with held-out object bounds."""
import argparse
import json
import math
from pathlib import Path

import numpy as np


def audit(folder):
    from xml.etree import ElementTree as ET
    world=ET.parse(str(folder/"fixture.world")).getroot().find("world")
    bounds={}
    for name in ("carton_shelf","carton_table"):
        model=world.find(f"model[@name='{name}']")
        if model is not None:
            xy=[float(v) for v in model.findtext("pose").split()[:2]]
            bounds[name]=xy
    evidence={}
    for probe in ("start","north","south"):
        views=json.loads((folder/probe/"views.json").read_text())
        frames=[]
        for frame in views["frames"]:
            d=np.load(str(folder/probe/(frame["id"]+".npz")))["depth"]
            rows,cols=np.where(np.isfinite(d))
            rays=d[rows,cols].astype(float)
            x,y,z,yaw=frame["pose"]
            k=views["K"]
            lateral=(k[2]-cols)*rays/k[0]
            X=x+rays*math.cos(yaw)-lateral*math.sin(yaw)
            Y=y+rays*math.sin(yaw)+lateral*math.cos(yaw)
            Z=z+(k[5]-rows)*rays/k[4]
            counts={}
            for name,(tx,ty) in bounds.items():
                inside=(np.abs(X-tx)<=.41)&(np.abs(Y-ty)<=.38)&(Z>.03)&(Z<.99)
                counts[name]=int(inside.sum())
            frames.append(counts)
        evidence[probe]=frames
    report=dict(object_centers=bounds,frames=evidence)
    (folder/"visibility-audit.json").write_text(json.dumps(report,indent=2))
    return {probe:{name:max(f[name] for f in frames) for name in bounds}
            for probe,frames in evidence.items()}


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("folders",nargs="+",type=Path)
    for folder in parser.parse_args().folders:
        print(folder.name,audit(folder))
