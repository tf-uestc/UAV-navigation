"""Summary estimates use independent task IDs or paired conditions as the sampling units."""
import json
from collections import defaultdict
from math import comb, sqrt
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[3]))
from benchmarks.replay.dataset import read, rows, save, table

SEED=20261226
N_BOOT=10000
ROOT=Path("../adaptive-navigation-results")


def legacy_support(folder, origin, history, discrete):
    """Reproduce the frozen 8cd4da4 mask in historical plots only."""
    from navigation_core.exploration.grid import rasterize
    from navigation_core.exploration.routes import KnownRoutes
    assert discrete
    grid=KnownRoutes(folder,origin,expand=False)
    finite,_=rasterize([*history,folder],origin,allow_saturated=False)
    grid.seen &= finite.astype(bool)
    grid.free &= grid.seen
    return grid


def emit(path, items):
    items=list(items)
    save(path.with_suffix(".json"),items)
    table(path.with_suffix(".csv"),items)
    return items


def by(rows,key):
    d=defaultdict(list)
    for r in rows:
        d[r[key]].append(r)
    return d


def mean(vals):
    vals=[v for v in vals if v is not None]
    return float(np.mean(vals)) if vals else None


def q(vals,p=.5):
    vals=[v for v in vals if v is not None]
    return float(np.quantile(vals,p)) if vals else None


def wilson(x,n):
    if n==0:
        return dict(rate=None,low=None,high=None)
    z=1.95996398454
    h=z*sqrt(x*(n-x)/n+z*z/4)
    m=x+z*z/2
    return dict(rate=x/n,low=max(0.,(m-h)/(n+z*z)),high=min(1.,(m+h)/(n+z*z)))


def exact(a,b):
    """Exact two-sided binomial test on the discordant pairs."""
    n=a+b
    return min(1.,2*sum(comb(n,i) for i in range(min(a,b)+1))/2**n)


def paired(a,b,binary=False):
    if len(a)!=len(b) or not a:
        raise ValueError("require complete aligned pairs")
    delta=np.asarray(b,dtype=float)-np.asarray(a,dtype=float)
    if not np.isfinite(delta).all():
        raise ValueError("non-finite observations")
    sample=np.random.RandomState(SEED).choice(delta,size=(N_BOOT,len(delta)),replace=True).mean(axis=1)
    better,worse=int((delta>0).sum()),int((delta<0).sum())
    low,high=map(float,np.percentile(sample,[2.5,97.5]))
    return dict(n=len(a),ref=mean(a),other=mean(b),diff=mean(delta),boot_low=low,boot_high=high,
                positive=better,negative=worse,tied=len(a)-better-worse,
                p_exact=exact(better,worse) if binary else None)


def group_split(values):
    return [("all",values)]+list(by(values,"split").items())


def load_sets(root):
    records=[read(p) for p in sorted((root/"diagnostics/records").glob("*.json"))]
    hist=[r for rec in records for r in rec["episodes"]]
    assert len(hist)==204 and len({(r["group"],r["episode"]) for r in hist})==204
    data=[]
    for name,expected in (("development",33),("validation",18)):
        files=sorted((root/"experiments"/name/"episodes").glob("*.json"))
        assert len(files)==expected
        for f in files:
            data.extend(read(f)["decisions"])
    assert len({(r["episode"],r["step"],r["variant"]) for r in data})==len(data)
    return hist,records,data
