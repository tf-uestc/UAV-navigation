"""Count perturbation work and compare selection parity, separately from sensing."""
import argparse
from concurrent.futures import ProcessPoolExecutor
import hashlib
from pathlib import Path
import platform
import shutil
import statistics
import tempfile
import time
from unittest.mock import patch

import cv2

from adapters.airsim.preview import preview
from benchmarks.replay.dataset import catalog, read, save
from navigation_core.exploration.adaptive import Adaptive, abstention
from navigation_core.exploration.bounded import BoundedRecovery
from navigation_core.exploration.grid import scaled_candidates
from navigation_core.exploration.robust import RobustRecovery
from navigation_core.exploration.scoring import supported_grid

FULL = RobustRecovery.choose
FAST = BoundedRecovery.choose
BASE = Path("../adaptive-navigation-results")
OUT = BASE/"round2"


def once(method, obj, valid, grid, origin, budget):
    log = dict(events=[],budget=budget)
    start = time.perf_counter_ns()
    row = method(obj,valid,grid,origin,log)
    ms = (time.perf_counter_ns()-start)/1e6
    info = log["robust"]
    data = info["candidates"]
    winner = data[info["selected"]]
    selection = dict(index=info["selected"],site=row["site"],route=row["route"],actions=row["actions"],
                     reason=row["reason"],events=log["events"],passing=winner["passing"])
    if winner["passing"] is None or (method is FAST and winner["checked"] != 16):
        raise ValueError("partial score used")
    for r in data:
        if method is FAST and r.get("eligible",True) and r["upper"] > winner["passing"]:
            raise ValueError("uncertified pruning")
    checks = sum(r.get("checked",16) for r in data)
    return selection, len(data), checks, ms


def bench(key, step, group, history, valid, grid, origin, budget):
    for constrained in (False,True):
        objects = [cls(preview,guarded=constrained) for cls in (RobustRecovery,BoundedRecovery)]
        for obj in objects:
            obj.history = list(history)
        samples = [[],[]]
        reference = [None,None]
        for trial in range(4):
            offset = (int(key)+trial+int(constrained))%2
            for mode in [offset,1-offset]:
                *info, elapsed = once([FULL,FAST][mode],objects[mode],valid,grid,origin,budget)
                if not trial:
                    reference[mode] = info
                elif reference[mode] != info:
                    raise ValueError("nondeterministic")
                else:
                    samples[mode].append(elapsed)
        (full,n,all_checks),(fast,m,checks) = reference
        if full != fast or n != m or checks > all_checks:
            raise ValueError("changed decision")
        yield dict(key=key,step=step,group=group,arm=objects[0].name,selected=full,options=n,
                   full=all_checks,checked=checks,full_ms=statistics.median(samples[0]),
                   bounded_ms=statistics.median(samples[1]))


def pc(ep):
    from .rear import inputs, require
    cv2.setNumThreads(1)
    if ep.group == "A4":
        for rec in read(OUT/"metrics/terminals.json"):
            if rec["key"] != ep.key or not rec["decisions"]["B9"]["audit"]:
                continue
            states = read(BASE/"experiments/anchor/episodes"/(ep.slug+".json"))["snapshots"]
            plan = states[-1]["plans"]["B9"]
            valid = [c for c in plan["candidates"] if c["feasible"]]
            grid = supported_grid(ep.folder/rec["step"],rec["origin"],
                                  [ep.folder/s["step"] for s in states[:-1]],True)
            return list(bench(ep.key,rec["step"],ep.group,[s["origin"] for s in states],
                              valid,grid,rec["origin"],rec["budget"]))
        return []
    out = []
    history, earlier = [],[]
    for rec in read(OUT/"rear/pre"/(ep.slug+".json"))["records"]:
        folder = ep.folder/rec["step"]
        origin = rec["origin"]
        if rec["decisions"]["B9"]["audit"]:
            with tempfile.TemporaryDirectory(dir=OUT/"rear/work") as tmp:
                work = Path(tmp)
                v, offset = inputs(folder,4)
                save(work/"views.json",v)
                for frame in v["frames"]:
                    name = frame["id"]+".npz"
                    shutil.copyfile(folder/name,work/name)
                sites,_ = scaled_candidates(work,earlier,[p[:2] for p in history+[origin]])
                grid = supported_grid(work,origin,earlier,True)
                obj = Adaptive("B9","discrete",preview)
                obj.history = list(history)
                log = obj.plan(origin,grid,sites,*abstention(),150-offset,30)
                require(log["action"] == rec["decisions"]["B9"]["action"],"inconsistent B9")
                valid = [c for c in log["candidates"] if c["feasible"]]
                out.extend(bench(ep.key,rec["step"],ep.group,obj.history,valid,grid,origin,150-offset))
        history.append(origin)
        earlier.append(folder)
    return out


def device(ep):
    from benchmarks.replay.prefix import probe
    from tools.experiments.adaptive.reference_grid import row_distance
    data = []
    step = ep.observations()[-1].name
    def capture(self,rows,grid,origin,log):
        data.extend(bench(ep.key,step,ep.group,self.history,rows,grid,origin,log["budget"]))
        return FULL(self,rows,grid,origin,log)
    with tempfile.TemporaryDirectory(dir=".") as tmp, patch.object(cv2,"distanceTransform",row_distance), \
            patch.object(RobustRecovery,"choose",capture):
        result = probe(ep,Path(tmp),"B10")
    if (len(data)!=2 or result["last_step"] != step or
            result["issue"]!="new action beyond end of recording" or result["proposed"]!="visit"):
        raise ValueError("unexpected decision")
    return data


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("out",type=Path)
    p.add_argument("--index",type=Path)
    p.add_argument("--tasks",nargs="+")
    p.add_argument("--workers",type=int,default=2)
    args = p.parse_args()
    cv2.setNumThreads(1)
    if args.out.exists():
        raise ValueError("choose fresh output")
    episodes = list(catalog(Path(".."),Path("outside/UAV-ON-data"),index=args.index))
    if args.index:
        data = [r for e in episodes if e.group=="A4" and e.key in args.tasks for r in device(e)]
        if len(data)!=20:
            raise ValueError("incomplete A4")
    else:
        with ProcessPoolExecutor(args.workers) as pool:
            results = pool.map(pc, [e for e in episodes if e.group!="D4"])
            data = [r for batch in results for r in batch]
        if len(data)!=596:
            raise ValueError("incomplete pairing")
    save(args.out,dict(machine=platform.machine(),rows=data))
    print(len(data),hashlib.sha256(args.out.read_bytes()).hexdigest())


if __name__ == "__main__":
    main()
