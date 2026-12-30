"""Evaluation fixtures only. Never import from estimation or flight code."""
import argparse
from hashlib import sha256
import json
import math
from pathlib import Path
import random

import numpy as np

from benchmarks.uav_on.dataset import check_file

GROUPS = {"D": (2,4,6,8,9,13,15,16,23,28,39,41),
          "H": (0,1,26,27,29,30,31,37,38,42,44,45,46,50),
          "J": (3,5,7,10,12,17,18,21,22,24,32,34,36,40,48,49)}
assert sum(map(len,GROUPS.values())) == len(set(sum(GROUPS.values(),())))
# Lens-to-anchor nominal slant distance (m), downward elevation, channel.
# One rear-facing orientation per instance is a pre-planned negative control.
VIEWS = ((2.2,18,0),(2.9,31,1),(3.2,22,2),(4.6,35,0),
         (6.,21,1),(7.8,12,2),(9.,32,0),(10.,18,1),(11.5,23,2),
         (13.,12,0),(15.,28,1),(16.5,15,2),(18.,9,0),(19.,20,1),
         (25.,19,2),(35.,14,0),(7.,56,3),(12.,73,3),(8.,19,0))


def plan(row, i, cond, group):
    dist, elev, ch = VIEWS[cond]
    rng = random.Random(774929 + 100*i + cond)
    # Randomize off-centre directions and azimuth reproducibly, without looking at images.
    heading = math.radians((137.50776*cond + 23.185*i + rng.uniform(-8,8)) % 360)
    dec = math.radians(elev)
    jitter = math.radians(rng.uniform(-21,21))
    axis = heading+jitter+(math.pi if cond==18 else 0.)
    yaw = math.remainder(axis - (0,-math.pi/2, math.pi/2, 0)[ch],2*math.pi)
    anchor = np.asarray(row["pose"][0],float)
    eye = anchor - dist*np.array([math.cos(dec)*math.cos(heading),
                                  math.cos(dec)*math.sin(heading), math.sin(dec)])
    start = eye - (np.array([math.cos(axis),math.sin(axis),0.]) if ch!=3 else 0.)
    opaque = sha256(("cl-v1/%s/%d/%d"%(group,i,cond)).encode()).hexdigest()[:16]
    return dict(id=opaque, group=group, object=i, condition=cond, intended_range=dist,
                planned_negative=cond==18, channel=ch, ned=start.round(9).tolist(), yaw=round(yaw,10),
                actor=row["object_name"], anchor=anchor.tolist(), query=row["true_name"]+". "+row["description"])


def plans(group, path=Path("outside/UAV-ON-data/valset/CabinLake.json")):
    data = path.read_bytes()
    check_file("CabinLake","valset",data)
    rows=json.loads(data)
    items=[]
    for i in GROUPS[group]:
        assert int(rows[i]["episode_id"])==i
        for k in range(len(VIEWS)):
            items.append(plan(rows[i],i,k,group))
    return items


def canonical(items):
    return json.dumps(items,sort_keys=True,separators=(",",":"),ensure_ascii=True,allow_nan=False).encode()


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("--data",type=Path,default=Path("outside/UAV-ON-data/valset/CabinLake.json"))
    args=p.parse_args()
    for g in GROUPS:
        q=plans(g,args.data)
        print(g,len(q),sha256(canonical(q)).hexdigest())
