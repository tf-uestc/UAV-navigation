"""H6 and H7a. Single-state diagnostics. Labels are joined only after feature export."""
import math
from pathlib import Path

import numpy as np

from benchmarks.replay.dataset import catalog, read, save, table
from navigation_core.geometry.projection import project

OUT = Path("../adaptive-navigation-results/round2")
RULES = ("repeat", "baseline", "angle", "veto", "veto_angle", "surface", "surface_angle",
         "mentions", "same_view", "overlap", "near")
TOLERANCE = 1.625


def point(obj):
    return np.array([obj[k] for k in "xyz"], dtype=float)


def bearing_change(target, a, b):
    u, v = np.asarray(a[:3])-target, np.asarray(b[:3])-target
    size = np.linalg.norm(u)*np.linalg.norm(v)
    return math.degrees(math.acos(float(np.clip(u@v/size, -1., 1.)))) if size else 0.


def intersect(a, b):
    x, y, w, h = a
    i, j, k, l = b
    area = max(0, min(w, k)-max(x, i))*max(0, min(h, l)-max(y, j))
    total = (w-x)*(h-y)+(k-i)*(l-j)-area
    return area/total if total > 0 else 0.


def optical(target, frame, k):
    d = (target-np.array(frame["pose"][:3]))@np.array(frame["optical_to_world"])
    if not np.isfinite(d).all() or d[2] <= 0:
        return None
    u, v = d[:2]/d[2]
    if frame["depth_type"] not in ("range", "planar"):
        raise ValueError("depth convention")
    length = np.linalg.norm(d) if frame["depth_type"] == "range" else d[2]
    return (round(float(u*k[0]+k[2])), round(float(v*k[4]+k[5])),
            float(length), math.hypot(u, v))


def measure(depth, x, y, expected, limit):
    h, w = depth.shape
    if not (1 <= x < w-1 and 1 <= y < h-1 and 0 < expected < limit):
        return None
    m = depth[y-1:y+2, x-1:x+2]
    use = m[np.isfinite(m) & (m > 0) & (m < limit)]
    if len(use) < 5:
        return None
    delta = float(np.median(use))-expected
    code = "conflict" if delta > TOLERANCE else "occluded" if delta < -TOLERANCE else "support"
    return dict(code=code, residual=delta, valid=len(use))


def visible(folder, views, target, observer):
    hits = []
    for frame in views["frames"]:
        projected = optical(target, frame, views["K"])
        if projected is None:
            continue
        x, y, length, off_axis = projected
        with np.load(folder/(frame["id"]+".npz")) as data:
            result = measure(data["depth"], x, y, length, views["max_depth"])
        if result:
            hits.append(dict(result, frame=frame["id"], x=x, y=y, expected=length,
                             offset=off_axis, angle=bearing_change(target, observer, frame["pose"])))
    return min(hits, key=lambda r: r["offset"]) if hits else None


def historical(folders, current, origin):
    p = point(current)
    for folder in folders[-4:]:
        old = read(folder/"views.json")
        t = read(folder/"decision.json").get("target")
        gap = math.dist(old["origin"][:3], origin[:3])
        sep = math.dist(point(t), p) if t else None
        angle = bearing_change(p, current["observer"], t["observer"]) if t else None
        yield dict(step=folder.name, gap=gap, independent=gap >= 1.5, sep=sep, angle=angle,
                   matched=bool(t and sep <= 3.25), depth=visible(folder, old, p, current["observer"]))


def semantic(folder, views, raw, current):
    box = raw.get("target")
    same = bool(box and box.get("view") == current["view"])
    iou = intersect(box["box"], current["box"]) if same else None
    other = project(folder, views, box)
    delta = math.dist(point(other), point(current)) if other else None
    return dict(mentions=bool(box), same_view=same, overlap=bool(same and iou >= .25),
                near=delta is not None and delta <= 3.25, iou=iou, delta=delta)


def evidence(folders):
    folder = folders[-1]
    views, dec = read(folder/"views.json"), read(folder/"decision.json")
    t = dec.get("target")
    if not t:
        return dict(missing=True), []
    frame = views["frames"][t["view"]]
    box = read(folder/"recognition.json")["response"]["target"]
    if (t["stamp"] != frame["stamp"] or frame["pose"] != t["observer"]
            or any(t[k] != box[k] for k in ("box", "view"))):
        raise ValueError("incorrect association")
    prior = list(historical(folders[:-1], t, views["origin"]))
    independent = [r for r in prior if r["independent"]]
    matched = [r for r in independent if r["matched"]]
    seen = [r["depth"] for r in independent if r["depth"]]
    conflicts = [r for r in seen if r["code"] == "conflict"]
    surfaces = [r for r in seen if r["code"] == "support"]
    return dict(missing=False, repeat=any(r["matched"] for r in prior), baseline=bool(matched),
                angle=any(r["angle"] >= 15 for r in matched), available=len(seen),
                occluded=sum(r["code"] == "occluded" for r in seen), independent=len(independent),
                veto=not conflicts, veto_angle=not any(r["angle"] >= 15 for r in conflicts),
                surface=bool(surfaces), surface_angle=any(r["angle"] >= 15 for r in surfaces),
                repeated_pose=any(r["matched"] and not r["independent"] for r in prior),
                **semantic(folder, views, dec["decision"], t)), prior


def main():
    episodes = [e for e in catalog(Path(".."), Path("outside/UAV-ON-data")) if e.metrics["reason"] == "stop"]
    records = {}
    for e in episodes:
        row, prior = evidence(e.observations())
        records[e.slug] = dict(row=row, prior=prior)
    save(OUT/"diagnostics/stops-blind.json", records)
    frozen = read(OUT/"diagnostics/stops-blind.json")
    rows = [dict(key=e.key, group=e.group, split=e.split, correct=int(e.metrics["sr"]), **frozen[e.slug]["row"])
            for e in episodes]
    save(OUT/"metrics/stops.json", rows)
    table(OUT/"metrics/stops.csv", rows)
    print("evaluated", len(rows), "missing", sum(r["missing"] for r in rows))


if __name__ == "__main__":
    main()
