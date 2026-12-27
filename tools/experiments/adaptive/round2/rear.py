"""Counterfactual single decisions at archived scan poses. No chained simulations.

Run as a module from the worktree. The first four images supply the sealed decision.
Past observations always stay factual. No old language outputs are consumed.
"""
import argparse
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from functools import partial
from hashlib import sha256
import math
from pathlib import Path
import shutil
import subprocess
import tempfile
from time import perf_counter

import cv2
import numpy as np

from adapters.airsim.preview import preview
from benchmarks.replay.dataset import catalog, digest, read, save
from navigation_core.exploration.adaptive import Adaptive, abstention
from navigation_core.exploration.grid import scaled_candidates
from navigation_core.exploration.robust import RobustRecovery, planar, support_count
from navigation_core.exploration.scoring import check_segments, gain, supported_grid


ROOT = Path("../adaptive-navigation-results")
DEFAULT = ROOT/"round2"/"rear"
ARMS = ("B9", "rank", "B10")


def require(ok, msg):
    if not ok:
        raise ValueError(msg)


def inputs(folder, n):
    """Exclude task metadata and all unrequested image paths before any inference."""
    v = read(folder/"views.json")
    cap = read(folder/"scan.json")["captures"][:n]
    images = v["frames"][:n]
    require(n in (4, 5) and len(cap) == len(images) == n, "incomplete")
    for i, (c, frame) in enumerate(zip(cap, images)):
        require(c["view"] == frame["id"] == "view%d" % i and c["stamp"] == frame["stamp"], "stamp")
        if i < 4:
            require(c["body"] == cap[0]["body"] and c["action_index"] == cap[0]["action_index"], "body")
    return dict(origin=cap[-1]["body"], frames=images, K=v["K"], max_depth=v["max_depth"]), cap[-1]["action_index"]


def controls(folder, pre, post, index, end):
    a = read(folder.parent/"actions.json")[index+1:end+1]
    require(end-index == 6 and [x["action"] for x in a] == ["rotl"]*6, "turn commands")
    require(math.dist(pre[:3], post[:3]) < 1e-6 and
            abs(math.remainder(post[3]-pre[3]-math.pi/2, 2*math.pi)) < 1e-6, "turn pose")
    require(post == read(folder/"views.json")["origin"], "scan end")


def measure(grid, origin, action, cfg):
    if action["kind"] != "visit":
        return None
    cmd, poses = preview(origin, action["route"])
    path = planar(poses)
    out = action["reason"] == "outward"
    ok, why, margin = check_segments(grid, path, cfg, departing=out)
    row = dict(commands=cmd, cost=len(cmd), forward=cmd.count("forward"),
               distance=math.dist(path[-1], path[0]), gain=gain(grid, path[-1], 17.5),
               valid=bool(ok), reason=why, margin=margin)
    for name, d, yaw in (("light", .20, 2), ("heavy", .40, 4)):
        row[name] = support_count(grid, path, cfg, out, radius=d, yaw_deg=yaw, directions=16, phase=.5)/32
    return row


def diagnostics(grid, origin, history, budget, cfg):
    """All 24 distinct quantized one-stride actions, not only generated sites."""
    counts = Counter()
    heads = set()
    for turn in range(-11, 13):
        angle = origin[3]+math.radians(turn*15)
        pt = [origin[0]+5*math.cos(angle), origin[1]+5*math.sin(angle)]
        cmd, poses = preview(origin, [pt])
        require(cmd.count("forward") == 1 and abs(turn)+1 == len(cmd), "non-quantized")
        heads.add(tuple(cmd))
        ok, why, _ = check_segments(grid, poses, cfg, departing=True)
        if ok and len(cmd) >= budget:
            why = "budget"
        elif ok and any(math.dist(poses[-1][:2], p[:2]) < cfg["visit_radius"] for p in history):
            why = "visited"
        elif ok:
            why = "admitted"
        counts[why] += 1
    require(len(heads) == 24, "headings")
    return dict(counts)


def intervention(grid, sites, origin, history, offset, arms=ARMS, stress=True):
    results = {}
    for arm in arms:
        agent = (Adaptive("B9", "discrete", preview) if arm == "B9"
                 else RobustRecovery(preview, allow_short=(arm == "B10")))
        agent.history = list(history)
        log = agent.plan(origin, grid, sites, *abstention(), 150-offset, 30)
        action = log["action"]
        result = dict(action=action, ms=log["ms"], events=log["events"])
        if stress:
            result["audit"] = measure(grid, origin, action, agent.cfg)
            audit = result["audit"]
            require(not audit or (audit["valid"] and audit["cost"] < 150-offset), "admission")
        if arm == "B9":
            result["blocks"] = dict(Counter(c["reason"] for c in log["candidates"]))
            result["feasible"] = sum(c["feasible"] for c in log["candidates"])
            result["loop"] = log["loop"]
        if "robust" in log:
            rr = log["robust"]
            result["selected"] = rr["candidates"][rr["selected"]]
            result["options"] = len(rr["candidates"])
        results[arm] = result
    require(len({r["action"]["kind"] for r in results.values()}) == 1, "trigger drift")
    return results


def compare_grids(reference, actual):
    differences = {}
    with np.load(reference) as a, np.load(actual) as b:
        require(set(a.files) == set(b.files), "missing arrays")
        for name in a.files:
            require(a[name].shape == b[name].shape, "shape")
            if not np.array_equal(a[name], b[name]):
                differences[name] = int(np.sum(a[name] != b[name]))
    return differences


def step(folder, prior, history, work, before=None):
    start = perf_counter()
    v, index = inputs(folder, 4 if before is None else 5)
    origin = v["origin"]
    if before is not None:
        require(before["step"] == folder.name, "wrong pair")
        controls(folder, before["origin"], origin, before["offset"], index)
    save(work/"views.json", v)
    for image in v["frames"]:
        name = image["id"]+".npz"
        shutil.copyfile(folder/name, work/name)
    sites, _ = scaled_candidates(work, prior, [p[:2] for p in history+[origin]])
    grid = supported_grid(work, origin, prior, True)
    x, y = grid.cell(origin)
    cfg = RobustRecovery(preview).cfg
    row = dict(origin=origin, step=folder.name, offset=index, depth_frames=len(v["frames"]),
               metadata=digest(v), build_ms=(perf_counter()-start)*1000,
               free_m2=float(grid.free.sum())*grid.res**2, seen_m2=float(grid.seen.sum())*grid.res**2,
               wall_m2=float(grid.wall.sum())*grid.res**2, clearance=float(grid.clear[y, x]),
               start_free=bool(grid.free[y, x]), sites=len(sites))
    row["decisions"] = intervention(grid, sites, origin, history, index)
    row["directions"] = diagnostics(grid, origin, history, 150-index, cfg)
    if before is not None:
        old, budget = before["origin"], before["offset"]
        row["recheck"] = {arm: measure(grid, old, rec["action"], cfg)
                          for arm, rec in before["decisions"].items()}
        row["sensor_only"] = intervention(grid, sites, old, history, budget, ("B9",), False)["B9"]
        row["paid"] = intervention(grid, sites, old, history, index, ("B9",), False)["B9"]
        row["grid_diff"] = compare_grids(folder/"navigation-grid.npz", work/"navigation-grid.npz")
    return row


def job(item, out, phase, version):
    cv2.setNumThreads(1)
    name, folders = item
    source = sha256(Path(__file__).read_bytes()).hexdigest()
    output = out/phase/(name+".json")
    pre = None
    if phase == "post":
        raw = read(out/"pre"/(name+".json"))
        require(raw["source"] == source and raw["version"] == version, "unsealed pre")
        pre = raw["records"]
    tag = dict(source=source, version=version, phase=phase, name=name, parent=digest(pre))
    if output.exists():
        prior = read(output)
        require(all(prior[k] == v for k, v in tag.items()) and
                len(prior["records"]) == len(folders), "stale output")
        return len(folders)
    records, history = [], []
    for i, folder in enumerate(folders):
        with tempfile.TemporaryDirectory(dir=out/"work") as tmp:
            row = step(folder, folders[:i], history, Path(tmp), None if pre is None else pre[i])
        records.append(row)
        # The pre-rotation position is identical to the historical scan endpoint.
        history.append(row["origin"])
    save(output, dict(tag, records=records))
    print(phase, name, len(records), flush=True)
    return len(folders)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workers", type=int, default=3)
    parser.add_argument("--out", type=Path, default=DEFAULT)
    parser.add_argument("--phase", choices=("pre", "post", "both"), default="both")
    args = parser.parse_args()
    version = subprocess.check_output(["git", "rev-parse", "HEAD"], text=True).strip()
    (args.out/"work").mkdir(exist_ok=True, parents=True)
    jobs = [(e.slug, e.observations()) for e in catalog(Path(".."), Path("outside/UAV-ON-data"))
            if e.group in ("A4-90", "D4-90")]
    require(len(jobs) == 102, "incomplete batch")
    for phase in (["pre","post"] if args.phase == "both" else [args.phase]):
        if phase == "post":
            require(all((args.out/"pre"/(n+".json")).exists() for n, _ in jobs), "complete pre first")
        fn = partial(job, phase=phase, out=args.out, version=version)
        with ProcessPoolExecutor(max_workers=args.workers) as pool:
            require(sum(pool.map(fn, jobs)) == 469, "unexpected scan count")


if __name__ == "__main__":
    main()
