"""Audit a rejected simulated observation backoff using its saved camera survey."""
import argparse
import json
import math
from pathlib import Path
import cv2
import numpy as np


def alternatives(folder,position,point):
    v=json.loads((folder/"views.json").read_text())["frames"][0]["pose"]
    canvas=cv2.resize(cv2.imread(str(folder/"map.png")),(201,201),interpolation=cv2.INTER_NEAREST)
    walls=(np.max(canvas,axis=2)<20).astype(np.uint8)
    observed=np.all(canvas>=170,axis=2)
    clear=cv2.distanceTransform(1-walls,cv2.DIST_L2,5)*.1
    xy=np.array(position[:2])
    target=np.array(point[:2])
    radial=math.atan2(xy[1]-target[1],xy[0]-target[0])
    out=[]
    for delta in range(-75,76,5):
        theta=radial+math.radians(delta)
        for radius in (2.55,2.7,2.85):
            wp=target+radius*np.array([math.cos(theta),math.sin(theta)])
            if not (-5.8<wp[0]<5.8 and -3.8<wp[1]<3.8):
                continue
            length=float(np.linalg.norm(wp-xy))
            if not .28<=length<=1.65:
                continue
            path=np.linspace(xy,wp,max(4,round(length/.07)))
            u=np.rint(100+(path[:,0]-v[0])*10).astype(int)
            z=np.rint(100-(path[:,1]-v[1])*10).astype(int)
            if min(u)<0 or max(u)>200 or min(z)<0 or max(z)>200:
                continue
            clearance=float(min(clear[z,u]))
            if not np.all(observed[z[1:],u[1:]]) or clearance<.67:
                continue
            out.append(dict(x=float(wp[0]),y=float(wp[1]),delta=delta,length=round(length,3),
                            clearance=round(clearance,3),range=radius))
    return sorted(out,key=lambda c:(c["length"]-.4*min(1.2,c["clearance"]),abs(c["delta"])))


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("flight",type=Path)
    args=p.parse_args()
    summary=json.loads((args.flight/"run/flight.json").read_text())
    trace=[json.loads(line) for line in (args.flight/"run/trace.jsonl").read_text().splitlines()]
    for step in summary["steps"]:
        if "backoff" not in step:
            continue
        mid=step["confirmations"][0][0]
        t,_,obs=next(row for row in reversed(trace) if row[1]=="detect_result" and row[2].get("mission_id")==mid
                     and row[2].get("status")=="SUCCEEDED")
        pos=next(d["position"] for stamp,kind,d in reversed(trace) if stamp<=t and kind=="odom")
        options=alternatives(args.flight/"run"/("step-%02d"%step["index"]),pos,obs["point"])
        print(json.dumps(dict(attempt=args.flight.name,executed=step["backoff"],known_space_alternatives=options[:5])))
