"""Locate the first differing decision in the paired pilot, without replaying later frames."""
import argparse
from contextlib import nullcontext
import gzip
import json
import hashlib
from pathlib import Path
import tempfile
from unittest.mock import patch

import cv2
import numpy as np

from . import synthetic as sim
from tools.experiments.adaptive.reference_grid import row_distance

LABEL = {"L":"rotl","R":"rotr","F":"forward"}


def extract(batch):
    with gzip.open(batch,"rt") as f:
        info = json.load(f)
    if not info["provenance"]["smoke"]:
        raise ValueError("use pilot only")
    return info["rows"]


def replay(row,i,work,reference):
    boxes,yaw,noise=sim.scene(row["key"],row["family"])
    agent = sim.controller(row["arm"])
    p = [0.,0.,10.,yaw]
    used=0
    prior=[]
    visits=[]
    for j,(_,_,_,_,code) in enumerate(row["trace"][:i+1]):
        d=work/str(j)
        sim.sensor(boxes,p,d)
        visits.append(p[:2])
        with patch.object(cv2,"distanceTransform",row_distance) if reference else nullcontext():
            sites,_=sim.scaled_candidates(d,prior,visits)
        g=sim.supported_grid(d,p,prior,True)
        log=agent.plan(p,g,sites,*sim.abstention(),60-used,30-2*j)
        action=log["action"]
        if action["kind"]=="visit":
            cmd,_=sim.preview(p,action["route"])
        elif action["kind"]=="look":
            cmd=["rotl"]*action["count"]
        else:
            cmd=[]
        if j==i or cmd != [LABEL[c] for c in code]:
            return dict(step=j,commands="".join(c[-1].upper() if c!="forward" else "F" for c in cmd),
                        sites=sim.sha(sites), mask=sim.sha([g.wall.tolist(),g.seen.tolist(),g.free.tolist()]),
                        clear=hashlib.sha256(g.clear.tobytes()).hexdigest(),chosen=action.get("site"))
        prior.append(d)
        p,cost,_,_,_=sim.motion(p,cmd,noise[j] if row["noisy"] else None,boxes)
        used+=cost


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("arm",type=Path)
    parser.add_argument("out",type=Path)
    parser.add_argument("--pc",type=Path)
    parser.add_argument("--cases",type=Path)
    a=parser.parse_args()
    cv2.setNumThreads(1)
    arm=extract(a.arm)
    if a.pc:
        cases=[]
        for k,(x,y) in enumerate(zip(arm,extract(a.pc))):
            if x==y:
                continue
            if (x["scene"],x["arm"],x["noisy"]) != (y["scene"],y["arm"],y["noisy"]):
                raise ValueError("different paired inputs")
            i=next(i for i,(p,q) in enumerate(zip(x["trace"],y["trace"])) if p!=q)
            cases.append(dict(k=k,i=i,arm=x["trace"][i][-1],pc=y["trace"][i][-1]))
        a.cases.write_text(json.dumps(cases))
    else:
        cases=json.loads(a.cases.read_bytes())
    out=[]
    for c in cases:
        row=arm[c["k"]]
        result=dict(c)
        for ref,name in [(False,"native"),(True,"reference")]:
            with tempfile.TemporaryDirectory(dir=".") as tmp:
                result[name]=replay(row,c["i"],Path(tmp),ref)
        out.append(result)
    a.out.write_text(json.dumps(out,sort_keys=True))
    print(len(out),hashlib.sha256(a.out.read_bytes()).hexdigest())


if __name__=="__main__":
    main()
