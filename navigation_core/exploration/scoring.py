"""Sensor geometry and bounded soft scores shared by discrete and continuous adapters."""
import functools
import math

import numpy as np

from navigation_core.exploration.grid import rasterize
from navigation_core.exploration.routes import KnownRoutes


def supported_grid(folder, origin, history, discrete):
    grid = KnownRoutes(folder, origin, expand=False)
    if discrete:
        # Rebuild only the movement mask. Never change sites, prompts or images exposed to perception.
        finite, _ = rasterize([*history, folder], origin, allow_saturated=False, mark_origin=False)
        # The vehicle already occupies exactly its own pose. The three offset
        # camera centres are 1 m away. Do not fill the gap, or clear any wall,
        # margin, adjacent cell or previously unobserved area around the pose.
        x, y = grid.cell(origin)
        if grid.inside((x,y)):
            finite[y,x] = 1
        grid.seen &= finite.astype(bool)
        grid.free &= grid.seen
    return grid


@functools.lru_cache(maxsize=8)
def fan(radius):
    angles = np.arange(48) * math.pi / 24
    r = np.arange(1, radius + 1)
    return (np.rint(np.cos(angles[:, None]) * r).astype(int),
            np.rint(-np.sin(angles[:, None]) * r).astype(int))


def gain(grid, endpoint, horizon):
    """Fraction of sensor rays beyond the direct visibility boundary. Never grants passage."""
    x, y = grid.cell(endpoint)
    dx, dy = fan(max(1, round(horizon / grid.res)))
    u, v = x + dx, y + dy
    h, w = grid.free.shape
    inside = (u >= 0) & (v >= 0) & (u < w) & (v < h)
    a, b = np.clip(u, 0, w - 1), np.clip(v, 0, h - 1)
    visible = ~np.maximum.accumulate(grid.wall[b, a] | ~inside, axis=1)
    return float((visible & ~grid.seen[b, a]).mean())


def check_segments(grid, points, cfg, departing=False):
    """Densely resample each *executed* segment, including endpoints, without clipping outliers."""
    if len(points) < 2:
        return False, "no_translation", 0.
    if not all(math.isfinite(v) for p in points for v in p[:2]):
        return False, "outside", 0.
    cells = [grid.cell(p) for p in points]
    if not all(grid.inside(c) for c in cells):
        return False, "outside", 0.
    sampled = []
    for i, ((x, y), (u, v)) in enumerate(zip(cells, cells[1:])):
        if (x, y) == (u, v):
            continue
        n = 4*max(abs(x-u), abs(y-v)) + 1
        if cfg["look_steps"]:
            # Keep fractional endpoints. At a cell corner, conservatively
            # require both neighboring cells as well as the centerline.
            ab = grid.mid + (np.asarray([p[:2] for p in points[i:i+2]])-grid.origin)*[1/grid.res,-1/grid.res]
            line = np.linspace(ab[0], ab[1], n+4).round().astype(int)
            diagonal = np.nonzero(np.all(np.diff(line,axis=0)!=0,axis=1))[0]
            for a,b in ((diagonal, diagonal+1),(diagonal+1, diagonal)):
                col, row = line[a,0],line[b,1]
                if (not np.all(grid.seen[row,col]) or np.any(grid.wall[row,col])
                        or not np.all(np.isfinite(grid.clear[row,col]))):
                    return False, "corner", 0.
                if not np.all(grid.free[row,col]):
                    # Only leave the inflation band if the vehicle is actually in it.
                    # A one-step local route starting in known free space cannot cut the band.
                    sx, sy = cells[0]
                    if (not departing or grid.free[sy,sx] or
                            np.any(grid.clear[row,col] < max(grid.clear[sy,sx], cfg["min_departure"]))):
                        return False, "inflation", 0.
            sampled.append(line)
        else:
            sampled.append(np.linspace((x, y), (u, v), n).round().astype(int))
    if not sampled:
        return False, "no_translation", 0.
    x, y = np.vstack(sampled).T
    clear = grid.clear[y, x]
    margin = float(clear.min())
    if not math.isfinite(margin) or np.any(grid.wall[y, x]):
        return False, "obstacle", 0.
    if not np.all(grid.seen[y, x]):
        return False, "unobserved", margin
    if np.all(grid.free[y, x]):
        return True, "known", margin
    # A single, strictly outward move in the measured band. Never leave a wall cell or enter
    # a clearance shadow on the way in. Require nominal clearance again at the endpoint.
    if (not departing or clear[0] >= cfg["margin"] or margin < cfg["min_departure"]
            or not grid.free[y[-1], x[-1]] or clear[-1] < cfg["margin"]):
        return False, "inflation", margin
    first = int(np.argmax(clear >= cfg["margin"]))
    if (np.any(np.diff(clear[:first+1]) < -1e-5) or not np.all(grid.free[y[first:], x[first:]])
            or first == 0):
        return False, "non_egress", margin
    return True, "outward", margin


def components(grid, end, origin, cfg, choice, actions, points, margin, history, memory,
               preference, belief, index, remaining):
    travel = sum(math.dist(a[:2], b[:2]) for a, b in zip(points, points[1:]))
    nturn = sum(x in ("rotl", "rotr") for x in actions)
    if cfg["look_steps"]:
        effort = len(actions)
        turn = nturn / (cfg["heading_count"]/2)
    else:
        effort = travel/cfg["step"]
        target = math.atan2(end[1]-origin[1], end[0]-origin[0])
        turn = abs(math.remainder(target-origin[3], 2*math.pi))/math.pi
    visit = sum(math.exp(-math.dist(end, xy[:2])/cfg["visit_radius"]) for xy in history)
    sem = float(choice["id"] == preference)
    # Give explicit task-linked landmarks positive weight. Other objects cannot
    # be assumed to predict this goal. Repeatedly seen objects signal low novelty.
    guided, familiar = 0., 0.
    for item in memory[-64:]:
        hits = item["observations"]
        near = math.exp(-math.dist(end, [item["x"],item["y"]])/(2*cfg["step"]))
        if any(o.get("guides_search") for o in hits):
            guided = max(guided, near)
        elif len(hits)>1:
            familiar = max(familiar, near)
    support = belief.support(end,index,2*cfg["step"]) if belief else 0.
    return dict(gain=gain(grid, end, cfg["gain_range"]), semantic=sem,
                memory=max(guided, support)-.35*familiar,
                cost=min(1., effort/max(1., min(cfg["cost_scale"], remaining))),
                turn=min(1., turn), revisit=min(1., visit),
                risk=max(0., 1.-margin/(cfg["margin"]*2)))


def utility(parts, weights):
    return round(sum(v * weights[k] * (1 if k in ("gain","semantic","memory") else -1)
                     for k, v in parts.items()), 8)
