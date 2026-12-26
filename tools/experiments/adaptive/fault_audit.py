"""Geometry sanity checks and development-only fault injection with no model requests."""
from concurrent.futures import ProcessPoolExecutor
from copy import copy, deepcopy
from pathlib import Path

import cv2
import numpy as np

from analysis_utils import ROOT, by, emit, read
from adapters.airsim.adaptive import commands
from adapters.airsim.preview import preview
from benchmarks.replay.dataset import catalog
from benchmarks.replay.episode import states
from navigation_core.exploration.adaptive import Adaptive, SPEC, abstention
from navigation_core.exploration.grid import rasterize
from navigation_core.exploration.routes import KnownRoutes
from navigation_core.exploration.scoring import check_segments


def sensor_mask(folders,origin):
    measured,_=rasterize(folders,origin,allow_saturated=False,mark_origin=False)
    finite=measured.copy()
    cv2.circle(finite,(100,100),3,1,-1)
    return measured.astype(bool),finite.astype(bool)


def restricted(grid,mask):
    result=copy(grid)
    result.free=grid.free & mask
    result.seen=grid.seen & mask
    return result


def trial(ep):
    cv2.setNumThreads(1)
    record=read(ROOT/"experiments/corner-audit/episodes"/(ep.slug+".json"))
    ref={(r["step"],r["variant"]):r for r in record["decisions"]}
    real=Adaptive("B0","discrete",preview)
    a,b=[],[]
    folders,memory=[],[]
    for i,r in enumerate(states(ep)):
        p=r["folder"]
        origin=r["origin"]
        raw=KnownRoutes(p,origin,expand=False)
        sensor,prior=sensor_mask(folders+[p],origin)
        new=restricted(raw,sensor)
        base=restricted(raw,prior)
        anchor=sensor.copy()
        x,y=raw.cell(origin)
        anchor[y,x]=True
        supported=restricted(raw,anchor)
        info=record["snapshots"][i]
        assert info["step"]==p.name
        labels=dict(episode=ep.key,step=i,split=ep.split)
        sol=ref[(p.name,"B0")]
        for v in ("B0","B7","B8","B9"):
            m=ref[(p.name,v)]
            if not m["move_ok"] or "forward" not in m["actions"]:
                continue
            act=info["plans"][v]["action"]
            names,poses=commands(origin,act)
            outward=act["reason"]=="outward"
            assert " ".join(names)==m["actions"]
            assert check_segments(base,poses,SPEC["discrete"],departing=outward)[0]
            ok,why,_=check_segments(new,poses,SPEC["discrete"],departing=outward)
            a.append(dict(**labels,variant=v,changed=m["changed"],admitted=int(ok),reason=why,
                          added=int((base.seen & ~new.seen).sum()),actual=int(new.seen.sum())))
        # A forced, synthetic, two-attempt rejection. No current site, verified target or labels.
        # Simulate only historical A4 search visits with at least two available proposal slots.
        before=r["used"]-len(r["proposals"])-len(r["checks"])
        if ep.split=="development" and sol["kind"]=="visit" and before<=30:
            for v in ("B0","B1","B9"):
                for loss in (0,1,2,3) if v=="B9" else (0,2,3) if v=="B1" else (0,):
                    agent=Adaptive(v,"discrete",preview)
                    agent.history=list(real.history)
                    agent.belief=deepcopy(real.belief)
                    grid={0:base,1:restricted(base,np.zeros_like(base.seen)),2:new,3:supported}[loss]
                    dec,_,_=abstention()
                    plan=agent.plan(origin,grid,r["choices"],dec,None,memory,150-r["offset"],30-before)
                    act=plan["action"]
                    assert not plan["belief"] and act["kind"] in ("halt","visit","look")
                    if act["kind"]=="visit":
                        assert loss!=1
                        names,poses=commands(origin,act)
                        assert len(names)<150-r["offset"]
                        assert check_segments(grid,poses,SPEC["discrete"],departing=act["reason"]=="outward")[0]
                    b.append(dict(**labels,variant=v,missing=int(loss==1),direct=int(loss==2),anchor=int(loss==3),kind=act["kind"],reason=act["reason"],
                                  original=sol["move_ok"],candidates=len(r["choices"]),calls_before=before))
        folders.append(p)
        real.history.append(origin)
        real.belief.update(r["decision"].get("target"),origin,i)
        if r["decision"]:
            memory=read(p/"memory.json")
    return a,b


if __name__=="__main__":
    eps=[ep for ep in catalog(Path(".."),Path("outside/UAV-ON-data")) if ep.group=="A4"]
    with ProcessPoolExecutor(max_workers=3) as pool:
        results=list(pool.map(trial,eps))
    samples=emit(ROOT/"ablations/sensor_check",[t for a,b in results for t in a])
    failures=emit(ROOT/"ablations/injected_anchor",[t for a,b in results for t in b])
    for v,group in by(samples,"variant").items():
        print(v,len(group),sum(t["admitted"] for t in group),
              [(t["episode"],t["step"]) for t in group if not t["admitted"]][:15])
    for v,group in by(failures,"variant").items():
        for bad,part in by(group,"missing").items():
            for direct,items in by(part,"direct").items():
                for anchor,part2 in by(items,"anchor").items():
                    print(v,bad,direct,anchor,len(part2),len(by(part2,"episode")),{k:len(rows) for k,rows in by(part2,"kind").items()})
