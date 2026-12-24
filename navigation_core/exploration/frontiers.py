"""Depth-only frontier baseline for fixed-height simulated warehouse trials."""

import argparse
import heapq
import json
import math
from pathlib import Path

import cv2
import numpy as np


def candidates(folder, history=(), visited=(), fence=None, excluded=()):
    survey = json.loads((folder / "views.json").read_text())
    fx, cx = survey["K"][0], survey["K"][2]
    x0, y0, _, _ = survey["frames"][0]["pose"]
    resolution = 0.10
    mid = 100

    def pixel(x, y):
        return (round(mid + (x - x0) / resolution), round(mid - (y - y0) / resolution))

    free = np.zeros((201, 201), np.uint8)
    wall = np.zeros_like(free)
    inputs = []
    for prior in (*history, folder):
        captured = json.loads((prior / "views.json").read_text())
        inputs.extend((prior, f) for f in captured["frames"])
    for source, frame in inputs:
        x, y, z, yaw = frame["pose"]
        dep = np.load(str(source / (frame["id"] + ".npz")))["depth"]
        for col in range(0, dep.shape[1], 2):
            sample = dep[dep.shape[0] // 2 - 12 : dep.shape[0] // 2 + 13, col]
            valid = sample[np.isfinite(sample) & (sample > 0.2)]
            if len(valid) < 5:
                continue
            d = float(np.min(valid))
            left = -(col - cx) * d / fx
            end = pixel(
                x + d * math.cos(yaw) - left * math.sin(yaw), y + d * math.sin(yaw) + left * math.cos(yaw)
            )
            cv2.line(free, pixel(x, y), end, 1, 1)
            if d < 12:
                cv2.circle(wall, end, 1, 1, -1)
        rows, cols = np.mgrid[0 : dep.shape[0] : 5, 0 : dep.shape[1] : 5]
        ds = dep[rows, cols]
        ds = np.nan_to_num(ds, nan=0.0, posinf=0.0, neginf=0.0)
        good = (ds > 0.2) & (ds < 12)
        rows, cols, ds = rows[good], cols[good], ds[good]
        heights = z + (survey["K"][5] - rows) * ds / survey["K"][4]
        good = (heights > 0.25) & (heights < z + 0.35)
        ds, cols = ds[good], cols[good]
        left = (cx - cols) * ds / fx
        xs = np.rint(mid + (x - x0 + ds * math.cos(yaw) - left * math.sin(yaw)) / resolution).astype(int)
        ys = np.rint(mid - (y - y0 + ds * math.sin(yaw) + left * math.cos(yaw)) / resolution).astype(int)
        valid = (xs >= 0) & (xs < 201) & (ys >= 0) & (ys < 201)
        wall[ys[valid], xs[valid]] = 1
    return select_sites(folder, x0, y0, free, wall, visited, fence, excluded)


def select_sites(folder, x0, y0, free, wall, visited, fence, excluded):
    """Shared phase-2 site ranking. Inputs use the original 0.1-unit, 201-cell grid."""
    mid = 100
    resolution = 0.10

    def pixel(x, y):
        return (round(mid + (x - x0) / resolution), round(mid - (y - y0) / resolution))

    seen = cv2.morphologyEx(free, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
    clear = cv2.distanceTransform((1 - wall).astype(np.uint8), cv2.DIST_L2, 5)
    known = ((seen > 0) & (clear >= (7 if fence else 4))).astype(np.uint8)
    if fence:
        row, column = np.indices(known.shape)
        wx = x0 + (column - mid) * resolution
        wy = y0 + (mid - row) * resolution
        allowed = (
            (wx >= fence["x_min"] + 0.18)
            & (wx <= fence["x_max"] - 0.18)
            & (wy >= fence["y_min"] + 0.18)
            & (wy <= fence["y_max"] - 0.18)
        )
        known[~allowed] = 0
        np.savez_compressed(
            str(folder / "navigation-grid.npz"),
            origin=[x0, y0],
            known=known,
            clear=clear * resolution,
            seen=seen,
            wall=wall,
            resolution=resolution,
        )
    frontier = (known & cv2.dilate(1 - seen, np.ones((3, 3), np.uint8))).astype(np.uint8)
    # Reachability and path cost on observed flight-height cells.
    start = (mid, mid)
    costs = {start: 0.0}
    lengths = {start: 0.0}
    parents = {}
    queue = [(0.0, start)]
    while queue:
        cost, (u, v) = heapq.heappop(queue)
        if cost > costs[u, v]:
            continue
        for du, dv in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            a, b = u + du, v + dv
            if not (0 < a < 200 and 0 < b < 200 and known[b, a]):
                continue
            travel = lengths[u, v] + resolution
            c = (
                cost + resolution * (1 + 0.3 / max(0.15, clear[b, a] * resolution - 0.45))
                if fence
                else travel
            )
            if c < costs.get((a, b), float("inf")):
                parents[a, b] = (u, v)
                lengths[a, b] = travel
                costs[a, b] = c
                heapq.heappush(queue, (c, (a, b)))
    # Score potential views by the rays that reach unseen space without
    # crossing an observed obstacle. Evaluate all reachable directions first.
    directions = np.arange(72) * 2 * math.pi / 72
    ranges = np.arange(1, 36)
    du = np.rint(np.cos(directions)[:, None] * ranges).astype(int)
    dv = np.rint(-np.sin(directions)[:, None] * ranges).astype(int)
    groups = []
    coverage = []
    unavailable = (*visited, *excluded)
    for (u, v), cost in lengths.items():
        if (
            u % 3
            or v % 3
            or not (0.9 <= cost <= (14.5 if fence else 4.2))
            or clear[v, u] < (8 if fence else 5)
        ):
            continue
        xy = (x0 + (u - mid) * resolution, y0 + (mid - v) * resolution)
        if any(math.dist(xy, p[:2]) < 0.95 for p in unavailable):
            continue
        a, b = u + du, v + dv
        inside = (a >= 0) & (a < 201) & (b >= 0) & (b < 201)
        if not inside.all():
            if not fence:
                continue
            a = np.clip(a, 0, 200)
            b = np.clip(b, 0, 200)
        blocked = np.maximum.accumulate(wall[b, a] > 0, axis=1)
        unknown = (seen[b, a] == 0) & ~blocked
        if fence:
            unknown &= allowed[b, a] & inside
        scores = unknown.sum(axis=1)
        # An 85-degree camera sees approximately 17 angular rays.
        sectors = sum(np.roll(scores, k) for k in range(-8, 9))
        best = int(np.argmax(sectors))
        gain = int(sectors[best])
        bearing = math.degrees(math.atan2(mid - v, u - mid))
        view = dict(
            x=round(xy[0], 3),
            y=round(xy[1], 3),
            bearing=round(bearing, 1),
            yaw=round(float(directions[best]), 4),
            path_m=round(cost, 2),
            gain=gain,
            cell=[u, v],
        )
        if gain >= 45:
            groups.append(view)
        elif fence and visited:
            coverage.append(view)
    if not groups and coverage:
        # Cache visibility for surface cells shared by multiple candidate views.
        surveyed = {}
        for view in coverage:
            u, v = view["cell"]
            a, b = u + du, v + dv
            inside = (a >= 0) & (a < 201) & (b >= 0) & (b < 201)
            a, b = np.clip(a, 0, 200), np.clip(b, 0, 200)
            hits = (wall[b, a] > 0) & inside & allowed[b, a]
            index = np.argmax(hits, axis=1)
            hit_rays = np.nonzero(hits.any(axis=1))[0]
            novel = 0
            for i in hit_rays:
                surface = (a[i, index[i]], b[i, index[i]])
                if surface not in surveyed:
                    ex, ey = surface
                    surveyed[surface] = False
                    for prior in visited:
                        pu, pv = pixel(*prior[:2])
                        span = max(abs(ex - pu), abs(ey - pv), 1)
                        xx = np.linspace(pu, ex, span + 1).round().astype(int)[:-2]
                        yy = np.linspace(pv, ey, span + 1).round().astype(int)[:-2]
                        if np.all((xx >= 0) & (xx < 201) & (yy >= 0) & (yy < 201)) and not np.any(
                            wall[yy, xx]
                        ):
                            surveyed[surface] = True
                            break
                novel += int(not surveyed[surface])
            if novel >= 3:
                view["gain"] = novel
                view["gain_kind"] = "new_surface_rays"
                groups.append(view)

    def viewpoint_score(g):
        score = g["gain"] / (0.75 + g["path_m"])
        if fence:
            u, v = g["cell"]
            # An arrival can shift by several grid cells. Prefer viewpoints
            # with room for a fresh panorama and subsequent maneuvering.
            margin = max(0.0, clear[v, u] * resolution - 0.7)
            score *= min(1.0, max(0.08, margin / 0.55))
        return score

    groups.sort(key=viewpoint_score, reverse=True)
    selected = []
    for g in groups:
        if all(abs((g["bearing"] - h["bearing"] + 180) % 360 - 180) > 50 for h in selected):
            selected.append(g)
        if len(selected) == 4:
            break
    canvas = np.full((201, 201, 3), 80, np.uint8)
    canvas[seen > 0] = 220
    canvas[wall > 0] = 0
    canvas[frontier > 0] = (10, 170, 230)
    canvas = cv2.resize(canvas, None, fx=4, fy=4, interpolation=cv2.INTER_NEAREST)
    cv2.circle(canvas, (4 * mid, 4 * mid), 6, (255, 100, 20), -1)
    for i, g in enumerate(selected):
        g["id"] = chr(65 + i)
        if fence:
            cursor = tuple(g["cell"])
            path = [cursor]
            while cursor != start:
                cursor = parents[cursor]
                path.append(cursor)
            path.reverse()
            anchor = 0
            waypoints = []
            while anchor < len(path) - 1:
                end = anchor + 1
                for idx in range(anchor + 2, len(path)):
                    a0, b0 = path[anchor]
                    a1, b1 = path[idx]
                    length = max(abs(a1 - a0), abs(b1 - b0))
                    aa = np.rint(np.linspace(a0, a1, length + 1)).astype(int)
                    bb = np.rint(np.linspace(b0, b1, length + 1)).astype(int)
                    if not np.all(known[bb, aa]) or length > 30:
                        break
                    end = idx
                u, v = path[end]
                waypoints.append(
                    [round(x0 + (u - mid) * resolution, 3), round(y0 + (mid - v) * resolution, 3)]
                )
                anchor = end
            g["route"] = waypoints
        pos = tuple(4 * v for v in g.pop("cell"))
        cv2.circle(canvas, pos, 5, (0, 0, 220), -1)
        cv2.putText(canvas, g["id"], pos, cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 180), 2)
    return selected, canvas


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("folder", type=Path)
    folder = parser.parse_args().folder
    selected, canvas = candidates(folder)
    (folder / "choices.json").write_text(json.dumps(selected, indent=2))
    cv2.imwrite(str(folder / "map.png"), canvas)
    print(json.dumps(selected))
