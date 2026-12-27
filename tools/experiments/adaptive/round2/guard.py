"""B11 constrained reranking, with frozen B9/B10 input and command checks."""
import argparse
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import shutil
import tempfile

import cv2

from adapters.airsim.preview import preview
from benchmarks.replay.dataset import catalog, read, save
from navigation_core.exploration.adaptive import abstention
from navigation_core.exploration.grid import scaled_candidates
from navigation_core.exploration.robust import RobustRecovery
from navigation_core.exploration.scoring import supported_grid
from .rear import ROOT, DEFAULT, inputs, measure, require
from .summarize import cluster, export, strata

OUT = ROOT/"round2"


def rank(valid, grid, origin, history, budget, variant):
    obj = RobustRecovery(preview, guarded=variant=="B11")
    obj.history = list(history)+[origin]
    log = dict(budget=budget,events=[])
    selected = obj.choose(valid,grid,origin,log)
    action = {k:selected[k] for k in ("reason","site","route")}
    return dict(action,kind="visit"), log["robust"]


def constrained(record, action, statistics, grid, post):
    cfg = RobustRecovery(preview).cfg
    origin = record["origin"]
    base = record["decisions"]["B9"]["audit"]
    audit = measure(grid, origin, action, cfg)
    original = next(r for r in statistics["candidates"] if r["original"])
    best = statistics["candidates"][statistics["selected"]]
    require(original["commands"] == base["commands"] and original["gain"] == base["gain"], "base changed")
    require(best["gain"] == audit["gain"] and best["cost"] == audit["cost"], "incorrect surrogate")
    require(audit["valid"] and audit["cost"] <= base["cost"] and audit["gain"] >= base["gain"],
            "guard violation")
    require(best["original"] or best["passing"] > original["passing"], "tie violation")
    after = measure(post, origin, action, cfg) if post is not None else None
    return dict(options=len(statistics["candidates"]), eligible=sum(c["eligible"] for c in statistics["candidates"]),
                changed=int(not best["original"]), short=int(best["shortened"]), commands=audit["commands"],
                retained=int(after["valid"]) if after else None, choice=action,
                **{k:audit[k] for k in ("gain","heavy","light","cost","distance","margin")})


def terminal(ep, record):
    snapshots = read(ROOT/"experiments/anchor/episodes"/(ep.slug+".json"))["snapshots"]
    original = snapshots[-1]["plans"]["B9"]
    origin, budget = record["origin"], record["budget"]
    prior = [ep.folder/r["step"] for r in snapshots[:-1]]
    history = [r["origin"] for r in snapshots[:-1]]
    grid = supported_grid(ep.folder/record["step"],origin,prior,True)
    valid = [c for c in original["candidates"] if c["feasible"]]
    require(original["action"] == record["decisions"]["B9"]["action"],"baseline changed")
    if original["action"]["kind"] != "visit":
        return dict(kind=original["action"]["kind"])
    ref = max(valid,key=lambda r:r["score"])
    require(preview(origin,ref["route"])[0] == record["decisions"]["B9"]["audit"]["commands"],"B9")
    action, _ = rank(valid,grid,origin,history,budget,"B10")
    require(action == record["decisions"]["B10"]["action"], "B10")
    action, info = rank(valid,grid,origin,history,budget,"B11")
    return dict(kind="visit", **constrained(record,action,info,grid,None))


def scan(record, folder, earlier, history, work):
    v, offset = inputs(folder,4)
    require(offset == record["offset"] and v["origin"] == record["origin"],"pre pose")
    save(work/"views.json",v)
    for f in v["frames"]:
        name = f["id"]+".npz"
        shutil.copyfile(folder/name,work/name)
    origin = v["origin"]
    sites, _ = scaled_candidates(work,earlier,[p[:2] for p in history+[origin]])
    grid = supported_grid(work,origin,earlier,True)
    obj = RobustRecovery(preview,guarded=True)
    obj.history = list(history)
    plan = obj.plan(origin, grid, sites, *abstention(), 150-offset, 30)
    action = plan["action"]
    require(action["kind"] == record["decisions"]["B9"]["action"]["kind"], "trigger changed")
    row = dict(kind=action["kind"], ms=plan["ms"])
    if action["kind"] != "visit":
        require(action == record["decisions"]["B9"]["action"] == record["decisions"]["B10"]["action"],"non-move")
        return row
    valid = [c for c in plan["candidates"] if c["feasible"]]
    prior = max(valid,key=lambda c:c["score"])
    old = record["decisions"]["B9"]
    require(dict(kind="visit", **{k:prior[k] for k in ("reason","site","route")}) == old["action"],"B9")
    other, _ = rank(valid,grid,origin,history,150-offset,"B10")
    require(other == record["decisions"]["B10"]["action"],"B10")
    post = supported_grid(folder,origin,earlier,True)
    row.update(constrained(record,action,plan["robust"],grid,post))
    return row


def compute(ep):
    cv2.setNumThreads(1)
    data = []
    if ep.group == "A4":
        for rec in read(OUT/"metrics/terminals.json"):
            if rec["key"] == ep.key:
                data.append((rec,terminal(ep,rec)))
    else:
        records = read(DEFAULT/"pre"/(ep.slug+".json"))["records"]
        history, earlier = [], []
        for rec in records:
            folder = ep.folder/rec["step"]
            with tempfile.TemporaryDirectory(dir=DEFAULT/"work") as tmp:
                item = scan(rec,folder,earlier,history,Path(tmp))
            data.append((rec,item))
            earlier.append(folder)
            history.append(rec["origin"])
    rows = []
    for rec,item in data:
        row = dict(key=ep.key,group=ep.group,step=rec["step"],split=ep.split,first=rec["step"]=="step-000",**item)
        if item["kind"]=="visit":
            for k in ("gain","heavy","light","cost","distance","margin"):
                row["base_"+k] = rec["decisions"]["B9"]["audit"][k]
        rows.append(row)
    save(OUT/"guard"/(ep.slug+".json"), rows)
    return rows


def clean(rows):
    # 150 m exceeds the diagonal of the 201-cell map. Keep raw diagnostics separate.
    for r in rows:
        if r.get("base_margin",0) > 150 or r.get("margin",0) > 150:
            r = dict(r, margin=None, base_margin=None)
        yield r


def stats(rows):
    valid = [r for r in rows if r["kind"]=="visit"]
    overall = [r for r in valid if r["group"]!="A4"]
    for stage, subset in list(strata(overall,("A4-90","D4-90"),True))+[("terminal",[r for r in valid if r["group"]=="A4"])]:
        for k in ("heavy","light","cost","distance","gain","margin"):
            paired = [r for r in subset if r[k] is not None and r["base_"+k] is not None]
            d = cluster(paired,lambda r:r[k]-r["base_"+k])
            yield dict(stratum=stage,metric=k,mean=cluster(paired,lambda r:r[k])["estimate"],**d)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--workers",type=int,default=2)
    a = p.parse_args()
    episodes = [e for e in catalog(Path(".."),Path("outside/UAV-ON-data")) if e.group != "D4"]
    with ProcessPoolExecutor(a.workers) as pool:
        rows = export("guard", clean(r for batch in pool.map(compute, episodes) for r in batch))
    require(len(rows)==491, "all states")
    export("guard-stats",stats(rows))
    print(len(rows), "rechecked, changed", sum(r.get("changed",0) for r in rows))


if __name__ == "__main__":
    main()
