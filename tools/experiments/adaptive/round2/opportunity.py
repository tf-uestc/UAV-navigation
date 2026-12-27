"""A necessary geometric condition, never a motion authorisation."""
import argparse
from concurrent.futures import ProcessPoolExecutor
import math
from pathlib import Path
import shutil
import tempfile

import cv2
import numpy as np

from adapters.airsim.preview import preview
from benchmarks.replay.dataset import catalog, read, save, table
from navigation_core.exploration.grid import rasterize, SCALE
from navigation_core.exploration.routes import KnownRoutes
from navigation_core.exploration.robust import RobustRecovery
from .rear import ROOT, DEFAULT, require, inputs

OUT = ROOT/"round2"


def conditions(grid, origin, budget):
    cfg = RobustRecovery(preview).cfg
    offset = np.asarray(grid.origin)
    cx, cy = grid.cell(origin)
    start = float(grid.clear[cy, cx])
    endpoints, possible, paid = 0, 0, 0
    for turn in range(-11, 13):
        angle = origin[3]+math.radians(15*turn)
        goal = [origin[0]+5*math.cos(angle), origin[1]+5*math.sin(angle)]
        actions, poses = preview(origin, [goal])
        require(actions.count("forward") == 1, "length")
        end = poses[-1][:2]
        x, y = grid.cell(end)
        if not grid.inside((x,y)) or grid.clear[y,x] < cfg["margin"]:
            continue
        endpoints += 1
        count = 4*max(abs(cx-x), abs(cy-y))+5
        ab = grid.mid+(np.array([origin[:2], end])-offset)*[1/grid.res,-1/grid.res]
        i, j = np.linspace(ab[0], ab[1], count).round().astype(int).T
        if start >= cfg["min_departure"] and grid.clear[j,i].min() >= cfg["min_departure"]:
            possible += 1
            paid += int(len(actions) < budget)
    why = ("origin" if start < cfg["min_departure"] else "endpoints" if endpoints == 0
           else "segment" if not possible else "open")
    return dict(clear=start, endpoints=endpoints, possible=possible, affordable=paid, reason=why)


def before_grid(folder, earlier, work):
    v, index = inputs(folder, 4)
    save(work/"views.json", v)
    for f in v["frames"]:
        name = f["id"]+".npz"
        shutil.copyfile(folder/name, work/name)
    origin = v["origin"]
    _, wall = rasterize([*earlier, work], origin)
    clear = cv2.distanceTransform(1-wall, cv2.DIST_L2, 5)*.10*SCALE
    grid = KnownRoutes.__new__(KnownRoutes)
    grid.origin = np.array(origin[:2])/SCALE*SCALE
    grid.res, grid.mid = .5, 100
    grid.free = np.zeros_like(wall)
    grid.wall, grid.clear = wall, clear
    return origin, index, grid


def opportunity(item):
    cv2.setNumThreads(1)
    name, folders = item
    path = OUT/"opportunity"/(name+".json")
    if path.exists():
        raise ValueError("use a clean output folder")
    rows = []
    for i, folder in enumerate(folders):
        with tempfile.TemporaryDirectory(dir=DEFAULT/"work") as tmp:
            origin, index, grid = before_grid(folder, folders[:i], Path(tmp))
            pre = conditions(grid, origin, 150-index)
        post = KnownRoutes(folder, origin, expand=False)
        require(not np.any(grid.wall > post.wall), "lost wall")
        require(not np.any(post.clear > grid.clear+1e-5), "clearance increased")
        end = read(folder/"views.json")["origin"]
        later = conditions(post, end, 144-index)
        rows.append(dict(step=folder.name, offset=index, pre=pre, later=later,
                         extra_walls=int(np.sum(post.wall)-np.sum(grid.wall))))
    save(path, rows)
    return len(rows)


def terminal():
    states = {d["key"]: d for d in read(OUT/"metrics/terminals.json")}
    ret = []
    for e in catalog(Path(".."), Path("outside/UAV-ON-data")):
        if e.group == "A4" and e.key in states:
            row = states[e.key]
            grid = KnownRoutes(e.folder/row["step"], row["origin"], expand=False)
            status = conditions(grid, row["origin"], row["budget"])
            action = row["decisions"]["B9"]["action"]["kind"]
            require(status["possible"] or action != "visit", "contradiction")
            ret.append(dict(key=e.key, split=e.split, mode=action, **status))
    save(OUT/"metrics/terminal-opportunity.json", ret)
    table(OUT/"metrics/terminal-opportunity.csv", ret)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--workers", type=int, default=2)
    a = p.parse_args()
    terminal()
    jobs = [(e.slug, e.observations()) for e in catalog(Path(".."), Path("outside/UAV-ON-data"))
            if e.group.endswith("-90")]
    with ProcessPoolExecutor(a.workers) as pool:
        print("tested", sum(pool.map(opportunity, jobs)))


if __name__ == "__main__":
    main()
