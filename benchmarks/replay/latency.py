"""Time the same already-validated input snapshots. No online calls or score labels."""
import argparse
from copy import deepcopy
import platform
import subprocess
import time

import cv2
import numpy as np

from adapters.airsim.adaptive import can_approach
from adapters.airsim.preview import preview
from benchmarks.provenance import code_hash
from navigation_core.exploration.adaptive import Adaptive, VARIANTS
from navigation_core.exploration.scoring import supported_grid
from navigation_core.memory.target_belief import point
from .dataset import arguments, digest, read, save, selected, table
from .episode import states
from .evaluator import _historical


def timing(ep,repeats):
    if ep.group!="A4":
        raise ValueError("requires a frozen A4 snapshot")
    history,memory=[],[]
    state=Adaptive("B0","discrete",preview)
    for row in states(ep):
        dec,t=_historical(row)
        if dec is None:
            continue
        folder,origin=row["folder"],row["origin"]
        if row["decision"]:
            memory=read(folder/"memory.json")
        before=time.perf_counter()
        g=supported_grid(folder,origin,history,True)
        build=(time.perf_counter()-before)*1000
        remaining=150-row["offset"]
        check=can_approach(folder,origin,state.cfg,remaining)
        for i in range(repeats+1):
            variants=VARIANTS[i%len(VARIANTS):]+VARIANTS[:i%len(VARIANTS)]
            for key in variants:
                a=Adaptive(key,"discrete",preview)
                a.history=list(state.history)
                a.prior=state.prior
                a.belief=deepcopy(state.belief)
                result=a.plan(origin,g,row["choices"],dec,t,memory,remaining,32-row["used"],motion_check=check)
                if i:
                    yield dict(episode=ep.key,step=folder.name,variant=key,repeat=i,build_ms=build,
                               plan_ms=result["ms"],action=digest(result["action"]),kind=result["action"]["kind"])
        state.belief.update(t,origin,len(history))
        state.history.append(origin)
        state.prior=(point(t),origin[:3]) if t else None
        history.append(folder)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    arguments(p)
    p.set_defaults(groups=["A4"])
    p.add_argument("--repeats",type=int,default=5)
    a=p.parse_args()
    a.out.mkdir(exist_ok=False,parents=True)
    cv2.setNumThreads(1)
    eps=selected(a)
    save(a.out/"manifest.json",dict(code=code_hash(),git=subprocess.check_output(
        ["git","rev-parse","HEAD"],text=True).strip(),platform=platform.platform(),python=platform.python_version(),
        opencv=cv2.__version__,numpy=np.__version__,seed=20261226,warmup=1,repeats=a.repeats,
        tasks=[e.slug for e in eps]))
    table(a.out/"timing.csv",(r for ep in eps for r in timing(ep,a.repeats)))


if __name__=="__main__":
    main()
