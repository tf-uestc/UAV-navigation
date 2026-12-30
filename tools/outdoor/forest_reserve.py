"""Read-only forest resurvey forecast for the registered six primary static areas.

The only outputs are aggregate statistics and survey rectangles. Proxies, short
chords and camera counts must never become gate witnesses or flight inputs.
"""
import argparse
from itertools import combinations
import json
import math
from pathlib import Path

import cv2
import numpy as np

from tools.outdoor import corridors as c, terrain


COARSE = .5
DEVELOPMENT = ("route-D", "route-D2", "faulttimeout01", "no-video-D")
VIDEO_AREA = [146., -169., 187., -130.]
HS9 = [62., -258., 104., -220.]
RESERVES = ([182., -26., 222., 14.], [-61., -91., -37., -63.])
BEARINGS = np.arange(360)*math.pi/180
AXES = np.c_[np.cos(BEARINGS), np.sin(BEARINGS)]
LEFT = np.c_[-AXES[:, 1], AXES[:, 0]]


def inside(points, bounds, pad=0.):
    return ((points >= np.array(bounds[:2])-pad) & (points < np.array(bounds[2:])+pad)).all(axis=1)


def overlaps_any(points, rectangles, pad=0.):
    return np.logical_or.reduce([inside(points, b, pad) for b in rectangles])


def ground_models(atlas):
    """Two levels of support for a possible launch, both subject to fine plane_fit."""
    z, low = atlas["surface_z"], atlas["lower_z"]
    label_ok = ~np.isin(atlas["classes"], (3, 4, c.TREE, c.WATER))
    clear = label_ok & (z >= -2.) & (z <= .4) & (low >= -2.) & (z-low <= .4)
    underneath = label_ok & (low >= -1.8) & (low <= .2)
    laser = (abs(atlas["laser_low_z"]-low) < .22).astype(np.uint8)
    enough = cv2.boxFilter(laser, cv2.CV_32S, (5, 5), normalize=False,
                           borderType=cv2.BORDER_CONSTANT) >= 5

    def core(mask):
        return cv2.erode(mask.astype(np.uint8), np.ones((3, 3), np.uint8)) > 0

    return core(clear), core(underneath) & enough


def proxies(atlas, spread):
    """Same-cell laser height extent under a porous, raised canopy."""
    z, low = atlas["surface_z"], atlas["lower_z"]
    top, bottom = atlas["laser_top_z"], atlas["laser_low_z"]
    other = np.isin(atlas["classes"], (3, 4))
    mask = ((top-bottom > spread) & (z-low > 4.) & ~other & (low >= -1.85) & (low < .5))
    _, _, stats, centers = cv2.connectedComponentsWithStats(mask.astype(np.uint8))
    points = []
    for stat, point in zip(stats[1:], centers[1:]):
        x, y = np.floor(point+.5).astype(int)
        if max(stat[2:4]) > 4 or min(x, y, z.shape[1]-x-1, z.shape[0]-y-1) < 4:
            continue
        around = np.s_[y-4:y+5, x-4:x+5]
        core = np.s_[y-2:y+3, x-2:x+3]
        # Large flat roofs, cliffs and dense solid walls also have tall returns.
        if (np.nanpercentile(z[around], 75) >= 6. and
                np.mean(z[around]-low[around] > 4.) >= .8 and np.mean(other[around]) < .05 and
                np.mean(top[core] > 4.) <= .32 and np.mean(low[around] < .3) >= .75):
            points.append(atlas["origin_xy"] + (point+.5)*COARSE)
    return np.array(points, float).reshape(-1, 2)


def calibration(points, observed, primary):
    local = points[overlaps_any(points, primary)]
    distances = np.linalg.norm(local[:, None]-observed, axis=2)
    closest = distances.min(axis=0, initial=np.inf)
    return dict(observed=len(observed), predicted=len(local),
                predicted_near_observed=int((distances.min(axis=1, initial=np.inf) < .8).sum()),
                observed_near_predicted=int((closest < .8).sum()),
                median_nearest_m=round(float(np.median(closest)), 3) if len(local) and len(observed) else None)


def pair_sets(points, surveyed):
    """Try disjoint pairs at all integer bearings. At least one stem is new."""
    distance = np.linalg.norm(points[:, None]-points, axis=2)
    edges = np.argwhere(np.triu((distance >= 1.8) & (distance <= math.sqrt(53.)), 1))
    known = overlaps_any(points, surveyed)
    for first, second in combinations(edges, 2):
        ids = [*first, *second]
        if len(set(ids)) != 4 or known[ids].all():
            continue
        vertices = points[ids]
        if math.dist(vertices[:2].mean(axis=0), vertices[2:].mean(axis=0)) >= 18.:
            continue
        f, y = AXES @ vertices.T, LEFT @ vertices.T
        width = abs(y[:, ::2]-y[:, 1::2])
        ok = ((width >= 1.8) & (width <= 7.) & (abs(f[:, ::2]-f[:, 1::2]) <= 2.)).all(axis=1)
        ok &= (f.max(axis=1)-f.min(axis=1) < 16.)
        a, b = np.maximum(y[:, ::2], y[:, 1::2]), np.minimum(y[:, ::2], y[:, 1::2])
        lo = np.maximum(a-4., b+.8).max(axis=1)
        hi = np.minimum(a-.8, b+4.).min(axis=1)
        if (ok & (hi > lo)).any():
            yield tuple(sorted(ids)), vertices, f, y, lo, hi, np.flatnonzero(ok & (hi > lo))


def possible_chords(starts, f, y, lo, hi, bearing):
    """A minimum-length chord through actual projected segment intersections."""
    axis, normal = AXES[bearing], LEFT[bearing]
    s, t = (starts*axis).sum(axis=1), (starts*normal).sum(axis=1)
    keep = (s > f.max()+1.-18.) & (s < f.min()-1.) & (t > lo) & (t < hi)
    if not keep.any():
        return None
    a = f[0]+(f[1]-f[0])*(t[keep]-y[0])/(y[1]-y[0])
    b = f[2]+(f[3]-f[2])*(t[keep]-y[2])/(y[3]-y[2])
    spaced = abs(a-b) >= 2.5
    if not spaced.any():
        return None
    length = np.maximum(7., np.floor(f.max()-s[keep][spaced])+2.)
    rays = starts[keep][spaced, None, :] + np.linspace(0., 1., 73)[None, :, None]*length[:, None, None]*axis
    return rays, np.minimum(t[keep][spaced]-lo, hi-t[keep][spaced])


def cells(points, origin):
    return np.floor((points-origin)/COARSE).astype(int)


def separation(atlas, routes, reserved=()):
    """Conservative raster screen including rounding of both 0.25 m polylines."""
    free = np.ones(atlas["surface_z"].shape, bool)
    y, x = np.indices(free.shape)
    for bounds in reserved:
        p = atlas["origin_xy"] + (np.c_[x.ravel(), y.ravel()]+.5)*COARSE
        free[inside(p, bounds).reshape(free.shape)] = False
    for route in routes:
        x, y = cells(c.footprints(route), atlas["origin_xy"]).T
        use = (x >= 0) & (x < free.shape[1]) & (y >= 0) & (y < free.shape[0])
        free[y[use], x[use]] = False
    # clearance subtracts the first cell half-diagonal. Also subtract the
    # second half-diagonal and one half-step from each of the two polylines.
    return c.clearance(free, COARSE) - (math.sqrt(.5)*COARSE + .25)


def obstruction_distance(atlas, altitude):
    z, low = atlas["surface_z"], atlas["lower_z"]
    top, bottom = atlas["laser_top_z"], atlas["laser_low_z"]
    hard = ((np.isin(atlas["classes"], (3, 4)) & (z >= altitude-.6)) | (low >= altitude-.6) |
            ((top-bottom > 1.8) & (top > altitude-.6) & (bottom < altitude+.6)) |
            (abs(z-altitude) <= .6) | ~np.isfinite(z))
    return cv2.distanceTransform((~hard).astype(np.uint8), cv2.DIST_L2, cv2.DIST_MASK_PRECISE)*COARSE


def screen(atlas, points, surveyed, dev, hold, altitude):
    """Keep one representative per set for survey sizing. Never output its coordinates."""
    direct, under = ground_models(atlas)
    distance = obstruction_distance(atlas, altitude)
    origin = atlas["origin_xy"]
    launch = (direct | under) & (distance >= 1.5) & (dev >= 8.25) & (hold >= 2.)
    starts = origin + (np.argwhere(launch)[:, ::-1]+.5)*COARSE
    best = {}
    for ids, vertices, f, y, lo, hi, bearings in pair_sets(points, surveyed):
        local = starts[np.linalg.norm(starts-vertices.mean(axis=0), axis=1) < 18.]
        for i in bearings:
            result = possible_chords(local, f[i], y[i], lo[i], hi[i], i)
            if result is None:
                continue
            rays, offset = result
            xy = cells(rays, origin)
            valid = ((xy >= 0) & (xy < distance.shape[::-1])).all(axis=(1, 2))
            if not valid.any():
                continue
            x, ycell = np.moveaxis(xy[valid], -1, 0)
            min_d = dev[ycell, x].min(axis=1)
            min_h = hold[ycell, x].min(axis=1)
            obstacle = distance[ycell, x].min(axis=1)
            mask = (min_d >= 8.25) & (min_h >= 2.) & (obstacle >= 1.)
            if not mask.any():
                continue
            score = obstacle + .25*offset[valid] + .25*direct[ycell[:, 0], x[:, 0]]
            k = int(np.argmax(np.where(mask, score, -np.inf)))
            if ids not in best or score[k] > best[ids][0]:
                best[ids] = (score[k], rays[valid][k, [0, -1]], float(min_d[k]), float(min_h[k]))
    return best


def capacity(keys):
    """Maximum of non-reused coarse centroids, not an eligible route count."""
    if not keys:
        return 0
    return 1 + max(capacity([other for other in keys[i+1:] if set(key).isdisjoint(other)])
                   for i, key in enumerate(keys))


def summarize(bounds, points, candidates, stations):
    groups = [k for k, row in candidates.items() if inside(np.vstack((points[list(k)], row[1])), bounds, -2.).all()]
    if not groups:
        return dict(groups=0, disjoint=0)
    centers = points[np.unique(groups)]
    station_xy = np.array([s["enu"][:2] for s in stations])
    ranges = np.linalg.norm(centers[:, None]-station_xy, axis=-1)
    return dict(groups=len(groups), disjoint=capacity(groups), min_stations_within_7m=int((ranges < 7.).sum(axis=1).min()),
                min_d_m=round(min(candidates[k][2] for k in groups), 2),
                min_h_m=round(min(candidates[k][3] for k in groups), 2))


def study(root):
    atlas = c.atlas(root/"terrain02")
    ext = json.loads((root/"H-ext8.json").read_bytes())
    paths = [root/name/"manifest.json" for name in DEVELOPMENT]
    old, limits = c.prior_areas(paths)
    if (float(atlas["resolution"]) != COARSE or ext["seed"] != c.SEED or ext["split"] != "H" or
            ext["schema"] != "cabinlake-routes-v1" or ext["requested_per_kind"] != 4 or
            ext["mount_z"] != .39 or ext["horizon"] != 2. or ext["selected"] != 21 or
            any(s.get("forest_only") is not True for s in ext["sources"][6:]) or
            len({s["patch"] for s in ext["sources"]}) != 8 or
            ext["exclusions"] != [terrain.digest(path) for path in paths] or ext["prior_bounds"] != limits or
            len(ext["sources"]) != 8 or ext["missing"] != {"forest": 3}):
        raise ValueError("expected the static eight-area deficit record and original development exclusions")
    primary = [c.Patch.read(root/"H-terrain"/("hs"+str(i)), ext["mount_z"]) for i in range(1, 7)]
    rows, stats = c.design(primary, "H", 4, set(c.KINDS), c.SEED, old)
    if (stats["sources"] != ext["sources"][:6] or stats["missing"] != {"forest": 4} or
            any(p.proof["stations"] != p.proof["planned"] for p in primary)):
        raise ValueError("primary static patches changed")
    surveyed = [src["bounds"] for src in ext["sources"]] + [HS9]
    excluded = limits + [VIDEO_AREA]
    for box in (*surveyed, *RESERVES):
        if any(max(box[0]-b[2], b[0]-box[2], box[1]-b[3], b[1]-box[3]) < 2. for b in excluded):
            raise ValueError("static area overlaps development")
    observed = np.vstack([patch.xy for patch in primary])
    dev = separation(atlas, old)
    # Protect all of hs6, not just the single previously selected forest chord.
    hold = separation(atlas, rows, [surveyed[5]])
    stations = [c.stations(box, 3.2, 4., atlas, True) for box in RESERVES]
    result = dict(static_only=True, qualified_routes=0, existing_primary=len(rows),
                  coarse_sha=terrain.digest(root/"terrain02"/"atlas.npz"),
                  deficit_sha=terrain.digest(root/"H-ext8.json"),
                  rectangles=[dict(bounds=b, stations=len(s)) for b, s in zip(RESERVES, stations)], checks=[])
    for spread in (5., 2.5):
        raw = proxies(atlas, spread)
        quality = calibration(raw, observed, surveyed[:6])
        # Use actual stems inside primary areas. Do not double count a cluster
        # across the map edge, or reuse an occupied portion of the survey.
        near = np.linalg.norm(raw[:, None]-observed, axis=2).min(axis=1)
        points = np.vstack((observed, raw[~overlaps_any(raw, surveyed[:6]) & (near > 1.)]))
        points = points[~overlaps_any(points, excluded + [surveyed[5]], 2.)]
        for altitude in (3.2, 2.2):
            candidates = screen(atlas, points, surveyed, dev, hold, altitude)
            result["checks"].append(dict(spread=spread, altitude=altitude, calibration=quality,
                                         all_groups=len(candidates), regions=[
                                             summarize(b, points, candidates, s) for b, s in zip(RESERVES, stations)]))
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path, help="local static audit directory")
    print(terrain.canonical(study(parser.parse_args().root)).decode("ascii"))
