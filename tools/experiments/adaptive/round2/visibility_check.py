"""Recount geometric coverage independently using segment crossings of rectangle edges."""
import argparse
import math

import numpy as np

from .closed_summary import ACT, receipt
from .rear import require
from .summarize import METRICS, OUT, save
from . import synthetic as sim


def lattice(boxes):
    # Explicit filtering is independent of the simulator's array broadcast.
    p = np.array([(i,j) for i in range(-50,51,2) for j in range(-50,51,2)],float)
    for a,b,c,d in boxes:
        p = p[(p[:,0]<a-.5)|(p[:,0]>c+.5)|(p[:,1]<b-.5)|(p[:,1]>d+.5)]
    return p


def ray_mask(pos, points, boxes):
    x,y,_,heading = pos
    dx,dy = points[:,0]-x,points[:,1]-y
    offset = (np.arctan2(dy,dx)-heading+math.pi)%(2*math.pi)-math.pi
    distance = np.hypot(dx,dy)
    mask = ((np.abs(offset)<=.75*math.pi+1e-10) | (distance==0)) & (distance<=35.)
    # Neither endpoint is inside a wall. A blocked segment must cross a boundary edge.
    indices = np.flatnonzero(mask)
    ix = dx[indices,None]
    iy = dy[indices,None]
    with np.errstate(divide="ignore", invalid="ignore"):
        for front,other,pos0,pos1,axis in ((ix,iy,x,y,0),(iy,ix,y,x,1)):
            for k in (axis,axis+2):
                t = (boxes[None,:,k]-pos0)/front
                val = pos1+other*t
                crosses = ((t>0)&(t<1)&(val>=boxes[None,:,1-axis])&(val<=boxes[None,:,3-axis]))
                mask[indices[crosses.any(axis=1)]] = False
    return mask


def examine(rows):
    for i in range(0,len(rows),8):
        batch = rows[i:i+8]
        key = batch[0]["key"]
        boxes,yaw,noise = sim.scene(key,batch[0]["family"])
        points = lattice(boxes)
        cache = {}
        for r in batch:
            seen = np.zeros(len(points),bool)
            pose = [0.,0.,10.,yaw]
            for j,(_,_,_,new,commands) in enumerate(r["trace"]):
                loc = tuple(pose)
                if loc not in cache:
                    cache[loc] = ray_mask(pose,points,boxes)
                visible = cache[loc]
                if j == 0:
                    require(visible.sum()==r["initial"] and (~visible).sum()==r["hidden"],"first view")
                else:
                    require((visible & ~seen).sum()==new,"visibility increment")
                seen |= visible
                pose = sim.motion(pose,[ACT[c] for c in commands],noise[j] if r["noisy"] else None,boxes)[0]
            require(seen.sum()==r["new"]+r["initial"],"union count")
        yield dict(key=key,views=sum(r["scans"] for r in batch),locations=len(cache),points=len(points))


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--pilot",action="store_true")
    a = p.parse_args()
    src = OUT/"pilot/paired.json.gz" if a.pilot else OUT/"checks/paired.json.gz"
    verified = list(examine(receipt(src)["rows"]))
    if not a.pilot:
        save(METRICS/"coverage-check.json",verified)
    print(len(verified),"layouts,",sum(r["views"] for r in verified),"views independently counted")


if __name__=="__main__":
    main()
