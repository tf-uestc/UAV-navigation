"""Fixed-support negative controls. Labels never enter the planner. No requests or simulator."""
from concurrent.futures import ProcessPoolExecutor
from copy import deepcopy
from pathlib import Path

import cv2
import numpy as np

from analysis_utils import ROOT, by, emit, paired, read
from fault_audit import restricted
from adapters.airsim.preview import preview
from benchmarks.replay.dataset import catalog
from benchmarks.replay.episode import states
from benchmarks.replay.evaluator import _historical
from navigation_core.exploration.adaptive import Adaptive, abstention
from navigation_core.exploration.grid import rasterize
from navigation_core.exploration.routes import KnownRoutes
from navigation_core.exploration.scoring import supported_grid


def compare(ep):
    cv2.setNumThreads(1)
    result = []
    past, memory = [], []
    observed = Adaptive("B0","discrete",preview)
    for i,row in enumerate(states(ep)):
        decision, target = _historical(row)
        folder, origin = row["folder"], row["origin"]
        current = read(folder/"memory.json") if row["decision"] else memory
        before = row["used"] - len(row["proposals"]) - len(row["checks"])
        scenarios = []
        if decision and not target and (decision.get("rejected") or not row["choices"]):
            scenarios.append(("natural", decision, current, row["used"]))
        if (ep.split == "development" and decision and decision.get("site") and not target
                and not decision.get("rejected") and before <= 30):
            scenarios.append(("injected", abstention()[0], memory, before+2))
        if scenarios:
            base = KnownRoutes(folder,origin,expand=False)
            x,y = base.cell(origin)
            assert base.inside((x,y))
            only = np.zeros_like(base.seen, dtype=bool)
            only[y,x] = True
            finite,_ = rasterize([folder],origin,allow_saturated=False,mark_origin=False)
            one = restricted(base, only | finite.astype(bool))
            masks = {"anchor_only": restricted(base, only), "current": one,
                     "history": supported_grid(folder,origin,past,True)}
            for name,dec,marks,used in scenarios:
                inputs = dict(episode=ep.key,step=folder.name,split=ep.split,condition=name)
                for key,grid in masks.items():
                    agent = Adaptive("B9","discrete",preview)
                    agent.history = list(observed.history)
                    agent.belief = deepcopy(observed.belief)
                    action = agent.plan(origin,grid,row["choices"],dec,None,marks,150-row["offset"],32-used)["action"]
                    assert action["kind"] in ("look","visit","halt")
                    assert key != "anchor_only" or action["kind"] != "visit"
                    result.append(dict(**inputs,mask=key,kind=action["kind"],site=action.get("site"),
                                       support_cells=int(grid.free.sum())))
        memory = current
        past.append(folder)
        observed.history.append(origin)
        observed.belief.update(target,origin,i)
    return result


def aggregate(detail):
    for condition, group in by(detail,"condition").items():
        for split, part in by(group,"split").items():
            for mask, subset in by(part,"mask").items():
                yield dict(condition=condition,split=split,mask=mask,tasks=len(by(subset,"episode")),
                           states=len(subset),**{k:sum(r["kind"]==k for r in subset) for k in ("visit","look","halt")})


def check(detail):
    # Audit inclusion and unchanged reference actions after all policy calls.
    orig = {(r["episode"],r["step"]): r["kind"] for r in read(ROOT/"metrics/anchor/final_recovery.json")
            if r["variant"]=="B9"}
    fake = {(r["episode"],"step-%03d"%r["step"]): r["kind"] for r in read(ROOT/"ablations/injected_anchor.json")
            if r["variant"]=="B9" and r["anchor"]}
    for key, reference in (("natural",orig),("injected",fake)):
        measured = {(r["episode"],r["step"]): r["kind"] for r in detail
                    if r["mask"]=="history" and r["condition"]==key}
        if measured != reference:
            raise ValueError((key,len(measured),len(reference),list(measured.keys()^reference.keys())[:4]))


def cluster():
    conditions = by(read(ROOT/"jetson/summary/graded.json"),"seed")
    assert len(conditions)==8
    x,y = [],[]
    for seed,g in sorted(conditions.items()):
        assert len(g)==4 and len({(t["layout"],t["variant"]) for t in g})==4
        assert len({(t["scene"],t["condition"]) for t in g})==1
        for key, v in zip(("B0","B8"),(x,y)):
            v.append(sum(r["success"] for r in g if r["variant"]==key)/2)
    return paired(x,y)


if __name__=="__main__":
    episodes = [e for e in catalog(Path(".."),Path("outside/UAV-ON-data")) if e.group=="A4"]
    with ProcessPoolExecutor(max_workers=2) as pool:
        details = [r for part in pool.map(compare,episodes) for r in part]
    check(details)
    emit(ROOT/"ablations/anchor/support_detail",details)
    summary = emit(ROOT/"ablations/anchor/support_check",aggregate(details))
    result = cluster()
    prior, = [r for r in read(ROOT/"jetson/summary/deltas.json") if r["group"]=="mirrors_clustered"]
    for key in ("n","diff","boot_low","boot_high"):
        assert prior[key] == result[key]
    emit(ROOT/"jetson/summary/condition_delta",[result])
    print("visits",[(r["mask"],r["visit"]) for r in summary])
    print("cluster",result["diff"],result["boot_low"],result["boot_high"])
