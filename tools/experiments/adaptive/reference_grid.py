"""Isolated CPU-compatible distance oracle for reproducing float32 OpenCV 5x5 maps.

Only for replay of recordings with float32 chamfer semantics. The sensor data, baseline,
eligibility thresholds and request hashes are unchanged. This entry point neither reads
saved distance arrays nor patches the live simulator or the machine's OpenCV package.
"""
from functools import lru_cache
from pathlib import Path
import sys
from unittest.mock import patch

import cv2
import numpy as np


@lru_cache(maxsize=1)
def stencil(n):
    m=np.zeros((n,n),np.float32)
    costs=[(1,0,1.),(0,1,1.),(1,1,1.4),(1,2,2.1969),(2,1,2.1969)]
    steps=[(dy,dx,np.float32(c)) for dy,dx,c in costs]
    for i in range(n):
        for j in range(n):
            if i+j:
                m[i,j]=min(m[i-y,j-x]+c for y,x,c in steps if y<=i and x<=j)
    idx=np.abs(np.arange(1-n,n))
    return m[idx[:,None],idx]


def float_distance(src, distance, mask):
    if distance!=cv2.DIST_L2 or mask!=5 or src.shape!=(201,201):
        raise ValueError("only supports original 201-cell L2 chamfer-5 maps")
    n=len(src)
    m=stencil(n)
    out=np.full_like(src,np.finfo(np.float32).max,dtype=np.float32)
    for y,x in zip(*np.where(src==0)):
        np.minimum(out,m[n-1-y:2*n-1-y,n-1-x:2*n-1-x],out=out)
    return out


def row_distance(src, distance, mask):
    if distance!=cv2.DIST_L2 or mask!=5 or src.shape!=(201,201):
        raise ValueError("requires original 201-cell L2 chamfer-5 maps")
    m=np.full((205,205),np.finfo(np.float32).max,np.float32)
    m[2:-2,2:-2][src==0]=0.
    one=np.float32(1.)
    for a in (m,m[::-1,::-1]):
        for i in range(2,203):
            z=a[i,2:-2]
            prev=a[i-1]
            up=a[i-2]
            np.minimum(z,prev[2:-2]+one,out=z)
            np.minimum(z,np.minimum(prev[1:-3],prev[3:-1])+np.float32(1.4),out=z)
            pairs=np.minimum(np.minimum(prev[:-4],prev[4:]),np.minimum(up[1:-3],up[3:-1]))
            np.minimum(z,pairs+np.float32(2.1969),out=z)
            for j in range(1,201):
                if z[j]>z[j-1]+one:
                    z[j]=z[j-1]+one
    return m[2:-2,2:-2].copy()


def main():
    sys.path.insert(0,str(Path.cwd()))
    import argparse
    from benchmarks.replay import replay as rp
    # Local process only. Do not pass the patch through a spawn-based multiprocessing pool.
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--raster",action="store_true",help="two-pass float32 raster-order update")
    rp.arguments(parser)
    args=parser.parse_args()
    if args.workers!=1:
        parser.error("reference implementation is single worker")
    revision=rp.subprocess.check_output(["git","rev-parse","HEAD"],text=True).strip()
    suffix="+float-raster" if args.raster else "+float-stencil"
    with patch.object(cv2,"distanceTransform",row_distance if args.raster else float_distance):
        results=[rp.run(ep,args.out,args.resume,revision+suffix) for ep in rp.selected(args)]
    rp.table(args.out/"summary.csv",[{k:v for k,v in r.items() if k!="frames"} for r in results])
    rp.table(args.out/"observations.csv",[dict(group=r["group"],episode=r["episode"],**v)
                                          for r in results for v in r.get("frames",[])])
    return int(any(r["status"]!="strict" for r in results))


if __name__=="__main__":
    raise SystemExit(main())
