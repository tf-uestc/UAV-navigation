"""Read other factual viewpoints only after all choices are finalized."""
import argparse
from collections import defaultdict
from concurrent.futures import ProcessPoolExecutor
import math
from pathlib import Path

import cv2
import numpy as np

from adapters.airsim.preview import preview
from benchmarks.replay.dataset import catalog, read
from navigation_core.exploration.robust import planar
from .rear import ARMS, ROOT, require
from .summarize import cluster, export

OUT = ROOT/"round2"


def path_points(path):
    delta = np.diff(path, axis=0)
    require(np.allclose(np.linalg.norm(delta, axis=1), 5, atol=1e-5, rtol=0), "stride")
    return (np.array(path[:-1])[:,None,:]+delta[:,None,:]*np.arange(1,11)[None,:,None]/10).reshape(-1,3)


def residuals(points, frame, intrinsic, limit, folder):
    """Only selected pixels are consumed from a view. Missing or occluded space stays unknown."""
    delta = points-np.asarray(frame["pose"][:3])
    ray = delta@np.asarray(frame["optical_to_world"])
    dist = np.linalg.norm(ray, axis=1)
    candidates = np.flatnonzero((ray[:,2] > .001) & (dist <= 40))
    if not len(candidates):
        return None
    k = intrinsic
    x = np.rint(ray[candidates,0]*k[0]/ray[candidates,2]+k[2]).astype(int)
    y = np.rint(ray[candidates,1]*k[4]/ray[candidates,2]+k[5]).astype(int)
    if not ((x>=1) & (y>=1)).any():
        return None
    with np.load(folder/(frame["id"]+".npz")) as d:
        depth = d["depth"]
    h,w = depth.shape
    mask = (x>=1) & (x<w-1) & (y>=1) & (y<h-1)
    ids, x, y = candidates[mask], x[mask], y[mask]
    if not len(ids):
        return None
    v,u = np.mgrid[-1:2,-1:2]
    pix = depth[y[:,None]+v.ravel(),x[:,None]+u.ravel()].astype(float)
    pix[~np.isfinite(pix) | (pix <= 0) | (pix >= limit)] = np.nan
    good = np.isfinite(pix).sum(1) >= 5
    ids = ids[good]
    require(frame["depth_type"] in ("range","planar"), "depth convention")
    expected = dist[ids] if frame["depth_type"] == "range" else ray[ids,2]
    return ids, np.nanmedian(pix[good], axis=1)-expected


def samples(episode, part, history):
    for arm in ARMS:
        rec = part["decisions"][arm]
        if rec["action"]["kind"] != "visit":
            continue
        origin = part["origin"]
        cmd, poses = preview(origin, rec["action"]["route"])
        require(cmd == rec["audit"]["commands"], "reproduction")
        path = np.column_stack([planar(poses), np.full(cmd.count("forward")+1, origin[2])])
        yield dict(group=episode.group, step=part["step"], arm=arm, history=history,
                   points=path_points(path), study="terminal" if episode.group == "A4" else "four")


def ned(row):
    y,x,z = row["ned"]
    return [x,y,-z]


def control(e):
    trace = read(e.folder/"actions.json")
    for i in range(1,len(trace)):
        if trace[i]["action"] != "forward" or trace[i]["collision"]:
            continue
        a, b = ned(trace[i-1]), ned(trace[i])
        if abs(a[2]-b[2]) > .001 or abs(math.dist(a,b)-5) > 1e-5:
            continue
        # The first forward action has no earlier horizontal motion. Include every earlier altitude.
        prior = [ned(row) for row in trace[:i]]
        return dict(group=e.group, step=str(i), arm="factual", history=prior,
                    points=path_points([a,b]), study="control")
    return None


def selected(e, observations):
    actual = control(e)
    if actual is not None:
        yield actual
    if e.group == "A4":
        for r in read(OUT/"metrics/terminals.json"):
            if r["key"] == e.key:
                yield from samples(e, r, [v["origin"][:3] for _,v in observations])
    elif e.group.endswith("-90"):
        records = read(OUT/"rear/pre"/(e.slug+".json"))["records"]
        for i, r in enumerate(records):
            require(observations[i][0].name == r["step"],"mismatched source")
            yield from samples(e, r, [v["origin"][:3] for _,v in observations[:i+1]])


def permitted(group, origin, plans):
    return np.array([p["group"] != group and all(math.dist(origin[:3], pose) >= 1.5
                     for pose in p["history"]) for p in plans])


def evaluate(episodes):
    cv2.setNumThreads(1)
    db = {e.group:[(f,read(f/"views.json")) for f in e.observations()] for e in episodes}
    plans = [r for e in episodes for r in selected(e, db[e.group])]
    if not plans:
        return []
    points = np.concatenate([r["points"] for r in plans])
    idx = np.repeat(np.arange(len(plans)),[len(r["points"]) for r in plans])
    support, proximity = [np.zeros(len(points),int) for _ in range(2)]
    for group, entries in db.items():
        for folder,v in entries:
            use = np.flatnonzero(permitted(group,v["origin"],plans)[idx])
            if not len(use):
                continue
            for f in v["frames"]:
                hit = residuals(points[use], f, v["K"], v["max_depth"], folder)
                if hit is not None:
                    ids, diff = hit
                    support[use[ids]] += diff >= .75
                    proximity[use[ids]] += np.abs(diff) <= .5
    rows = []
    for i, r in enumerate(plans):
        free, near = support[idx==i] > 0, proximity[idx==i] > 0
        rows.append(dict(key=episodes[0].key, split=episodes[0].split,
                         **{k:r[k] for k in ("study","group","step","arm")},
                         n=len(free), free=int(free.sum()), near=int(near.sum()),
                         mixed=int((free & near).sum()), fraction=float(free.mean()),
                         first=float(free[:10].mean()), first_near=int(near[:10].any()),
                         all_near=int(near.any()), missing=int(not free.any() and not near.any())))
    return rows


def summarize(rows):
    for study in ("control","terminal","four"):
        part = [r for r in rows if r["study"] == study]
        base = {(r["group"],r["key"],r["step"]):r for r in part if r["arm"] in ("B9","factual")}
        for arm in (("factual",) if study=="control" else ARMS):
            sub = [r for r in part if r["arm"] == arm]
            require(len(sub) == len(base), "unpaired")
            for metric in ("fraction","first","first_near","all_near","missing"):
                value = cluster(sub, lambda r:r[metric])["estimate"]
                delta = cluster(sub, lambda r:r[metric]-base[r["group"],r["key"],r["step"]][metric])
                yield dict(study=study, arm=arm, metric=metric, mean=value, **delta)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--workers",type=int,default=2)
    a = p.parse_args()
    groups = defaultdict(list)
    for e in catalog(Path(".."), Path("outside/UAV-ON-data")):
        groups[e.key].append(e)
    require(len(groups)==51 and all(len(g)==4 for g in groups.values()), "tasks")
    with ProcessPoolExecutor(a.workers) as pool:
        rows = export("witness", [r for batch in pool.map(evaluate,groups.values()) for r in batch])
    export("witness-summary", summarize(rows))
    print("projections complete",len(rows))


if __name__ == "__main__":
    main()
