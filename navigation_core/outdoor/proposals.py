"""LiDAR-restricted RGB search. Identifies regions only, never a semantic goal.

The detector and geometric estimator must still independently accept the region.
No point from this code becomes a navigation coordinate.
"""
from collections import Counter
import math
import numpy as np

from ._ranging_geometry import FRESH_NS
from .relook import Window, overlap, distinct


VERSION = "foreground-proposals-2"
# 59 degrees over 39 intervals is about 6.8 pixels at focal length 256.
# Four-pixel cells make the vertical neighbours disappear on ordinary ground.
STRIDE = 8
COLS = 512 // STRIDE


def _returns(camera, scans):
    if len(scans) == 0:
        return None, "no_scan"
    scan = scans[-1]
    if (not 0 <= camera.stamp_ns-scan.stamp_ns <= FRESH_NS or
            any(a.stamp_ns >= b.stamp_ns for a,b in zip(scans, scans[1:]))):
        return None, "clock_mismatch"
    points = np.asarray(scan.points_enu, float)
    rays = points - scan.origin
    length = np.linalg.norm(rays, axis=1)
    valid = (length >= .14999) & (length <= 70.05)
    if not valid.any():
        return None, "empty_scan"
    xyz = points[valid]
    unit = rays[valid]/length[valid,None]
    # A repeated direction cannot outvote its first physical hit. Exact ties
    # are resolved in space, so reordering packets doesn't change the result.
    bins = np.rint(unit*2048.).astype(np.int64)
    order = np.lexsort((*unit.T, length[valid], *bins.T))
    indices = order[np.r_[True, np.any(np.diff(bins[order], axis=0), axis=1)]]
    xyz = xyz[indices]
    uv, z = camera.project(xyz)
    uv += .5
    keep = (z > .05) & (uv >= 0.).all(axis=1) & (uv < 512.).all(axis=1)
    if not keep.any():
        return None, "no_visible_scan"
    xyz, uv, z = xyz[keep]-camera.origin, uv[keep], z[keep]
    x, y = np.floor(uv/STRIDE).astype(int).T
    cell = y*COLS+x
    order = np.lexsort((*xyz.T, z, cell))
    front = order[np.r_[True, np.diff(cell[order]) != 0]]
    return (xyz[front], uv[front], z[front], cell[front]), "ok"


def _neighbors(cell):
    # Eight-connected sites, with no bridging across unmeasured cells.
    grid = np.full((COLS+2, COLS+2), -1, int)
    y, x = np.divmod(cell, COLS)
    x, y = x+1, y+1
    grid[y,x] = np.arange(len(cell))
    return grid[y[:,None]+[-1,0,1,0,-1,1,1,-1], x[:,None]+[0,1,0,-1,1,1,-1,-1]]


def _ground(xyz, neighbors):
    """Estimate one broad local gravity-consistent surface below the sensor."""
    # Form normal hypotheses from nearby returns, then score on the full
    # angular raster. A vertical wall, sparse twig or flat tabletop alone cannot
    # substitute for a sufficiently broad reference.
    early, later = neighbors[:,:4], neighbors[:,[1,2,3,0]]
    who, col = np.nonzero((early >= 0) & (later >= 0))
    if len(who) < 24:
        return None
    p = xyz[who]
    normals = np.cross(xyz[early[who,col]]-p, xyz[later[who,col]]-p)
    good = (np.abs(normals[:,2]) > 1.e-6) & (np.linalg.norm(normals[:,:2], axis=1) <= .3*abs(normals[:,2]))
    abc = normals[good]/normals[good,2,None]
    abc[:,2] = (abc*p[good]).sum(axis=1)
    abc = abc[(abc[:,2] < -.35) & (p[good,2] < -.25)]
    if len(abc) < 12:
        return None
    quantized = np.rint(abc/[.04,.04,.13]).astype(int)
    groups, counts = np.unique(quantized, axis=0, return_counts=True)
    A = np.column_stack((xyz[:,:2], np.ones(len(xyz))))
    best, winner = 0, None
    for j in np.argsort(-counts, kind="stable")[:10]:
        if counts[j] < 4:
            continue
        ax, ay, h = np.median(abc[(quantized == groups[j]).all(axis=1)], axis=0)
        coef = np.array([-ax,-ay,h])
        for _ in range(2):
            mask = abs(A@coef-xyz[:,2]) < .105
            if mask.sum() < 35:
                break
            coef = np.linalg.lstsq(A[mask], xyz[mask,2], rcond=None)[0]
        height = xyz[:,2]-A@coef
        ok = abs(height) <= .105
        if (ok.sum() <= max(34, best) or coef[2] >= -.35 or np.linalg.norm(coef[:2]) > .3 or
                np.min(np.linalg.eigvalsh(np.cov(xyz[ok,:2], rowvar=False))) < .7 or
                np.count_nonzero(height < -.2) > .3*ok.sum()):
            continue
        best, winner = int(ok.sum()), height
    return winner


def _components(uv, z, neighbors, active, focal):
    seen = np.zeros(len(z), dtype=bool)
    # Bound slope by the angular separation of adjacent rays. Do not connect
    # two layers via a third, far-away depth band.
    gap = np.linalg.norm(uv[:,None]-uv[neighbors], axis=2)
    threshold = .065 + 1.6*np.minimum(z[:,None], z[neighbors])*gap/focal
    linked = ((neighbors >= 0) & active[neighbors] &
              (abs(z[:,None]-z[neighbors]) <= threshold))
    for start in np.flatnonzero(active):
        if seen[start]:
            continue
        seen[start] = True
        group = [int(start)]
        for i in group:
            for j in neighbors[i, linked[i]]:
                if not seen[j]:
                    seen[j] = True
                    group.append(int(j))
        yield np.asarray(group)


def _windows(box):
    a,b,c,d = box
    extent = max(c-a, d-b)
    for factor, side, maximum in ((2.5, 96, 320), (4., 160, 448)):
        size = min(maximum, max(side, int(math.ceil(factor*extent))))
        x,y = [max(0,min(512-size,int(math.floor((s-size)/2)))) for s in (a+c,b+d)]
        yield (x, y, x+size, y+size)


def _boundary(uv, lo, hi, inside, shell, backed):
    """Count distinct foreground AND background directions beyond the rectangle.

    Interior holes do not prove an outer contour. One background cell can
    border several foreground cells. It still represents one ray and one side.
    """
    outside = ((uv[shell] < lo) | (uv[shell] > hi)).any(axis=1)
    mask = backed & outside
    cells = np.unique(shell[mask])
    points = uv[cells]
    excess = np.column_stack((lo-points,points-hi))
    sides = np.unique(np.argmax(excess,axis=1))
    return len(np.unique(inside[mask])), len(cells), len(sides)


def propose(camera, scans):
    if (camera.width,camera.height) != (512,512):
        raise ValueError("expected calibrated 512 square original")
    state = dict(version=VERSION, reason="", rejected={}, groups=[])
    rows, status = _returns(camera, scans)
    if rows is None:
        return dict(state, reason=status)
    xyz, uv, z, cell = rows
    neighbors = _neighbors(cell)
    height = _ground(xyz, neighbors)
    state.update(visible=int(len(uv)))
    if height is None:
        return dict(state, reason="no_ground")
    state.update(floor=int((abs(height) <= .105).sum()))
    options, rejected = [], Counter()
    for group in _components(uv, z, neighbors, height > .12, min(camera.K[0,0], camera.K[1,1])):
        if len(group) < 5:
            rejected["sparse"] += 1
            continue
        pts = uv[group]
        lo, hi = pts.min(axis=0), pts.max(axis=0)
        width = hi-lo
        if width.min() < 5. or width.max() > 172. or min(lo.min(),512-hi.max()) < 2.:
            rejected["thin_large_or_clipped"] += 1
            continue
        area = np.prod(width+STRIDE)
        fill = min(1., len(group)*STRIDE**2/area)
        if fill < .15 or np.linalg.eigvalsh(np.cov(pts.T))[0] < 1.6:
            rejected["thin_or_scattered"] += 1
            continue
        member = np.zeros(len(z), bool)
        member[group] = True
        ring = neighbors[group]
        inside, direction = np.nonzero((ring >= 0) & ~member[ring])
        shell = ring[inside,direction]
        delta = z[shell]-z[group[inside]]
        edge = .07+.023*z[group[inside]]
        backed = delta > edge
        border, outer, sides = _boundary(uv,lo,hi,inside,shell,backed)
        closer = len(np.unique(inside[delta < -edge]))
        if min(border,outer) < 3 or sides < 2 or closer > border:
            rejected["unsupported_boundary"] += 1
            continue
        margin = min(border,outer)/max(len(np.unique(inside)),1)
        # Prefer supported compact contours. Saturate the evidence so a wall
        # or an oversampled area cannot win by raw point count alone.
        score = min(len(group)/15.,1.)**.5 * fill**.5 * margin * (1.-.45*closer/border)
        box = np.r_[lo,hi].round(4).tolist()
        options.append(dict(box=box, cells=len(group), border=border, outer=outer, sides=sides, closer=closer,
                            quality=round(float(score),7), windows=[list(w) for w in _windows(box)]))
    selected = state["groups"]
    for row in sorted(options,key=lambda p: (-p["quality"],-p["sides"],p["box"])):
        if any(overlap(row["windows"][0],prior["windows"][0]) > .45 or
               overlap(row["box"],prior["box"]) > .18 for prior in selected):
            rejected["overlap"] += 1
        elif len(selected) == 3:
            rejected["quota"] += 1
        else:
            selected.append(row)
    return dict(state, rejected=dict(rejected), reason="regions" if selected else "no_region")


def windows(groups):
    for k, group in enumerate(groups):
        for i, rect in enumerate(group["windows"]):
            yield Window("beam%d_%d"%(k,i), "beam%d"%k, tuple(rect), (1024,512)[i], mirror=bool(i))


def _votes(box, items):
    return [p for p in items if p["box"] and not p["cut"] and overlap(box,p["box"]) >= .35]


def _compete(first, second):
    return first and second and overlap(first,second) < .18


def protected(q2, originals):
    # Two different physical crops, not two scales of the same rectangle.
    usable = _votes(q2["box"], distinct(originals))
    return len(usable) >= 3 and len({i["window"].rect for i in usable}) >= 2


def _aligned(box, roi):
    # The proposed contour must actually belong to the detector box. A crop
    # contains context and can contain an entirely different object.
    box = [x*.512 for x in box]
    overlap_x = min(box[2],roi[2])-max(box[0],roi[0])
    overlap_y = min(box[3],roi[3])-max(box[1],roi[1])
    a = (roi[2]-roi[0])*(roi[3]-roi[1])
    b = (box[2]-box[0])*(box[3]-box[1])
    return (overlap_x > 0 and overlap_y > 0 and .125*a <= b <= 8.*a and
            overlap_x*overlap_y >= .5*min(a,b))


def decide(q2, original, extra, groups):
    """Only a genuine, non-truncated box can challenge Q2, never a cluster."""
    original, extra = list(original), list(extra)
    keep = dict(box=q2["box"], selected=q2["selected"], support=[], status=q2["status"])
    all_votes = distinct(original+extra)
    if len(all_votes) != len(original)+len(extra):
        return dict(keep, change="duplicate_request")
    if protected(q2, original):
        return dict(keep, change="strong_q2")
    proposals, corroborated = [], []
    for k, roi in enumerate(groups):
        pair = [w for w in extra if w["window"].family == "beam%d"%k]
        if (len(pair) != 2 or len({s["window"].rect for s in pair}) != 2 or
                any(x["cut"] or x["box"] is None or not _aligned(x["box"], roi["box"]) for x in pair)
                or overlap(pair[0]["box"], pair[1]["box"]) < .48):
            continue
        for vote in pair:
            box = vote["box"]
            corroborated.append(box)
            other = _votes(box, original)
            sources = {x["window"].rect for x in other} - {p["window"].rect for p in pair}
            unique = sorted([v["name"] for v in pair+other])
            if not sources:
                continue
            score = sum(overlap(box, p["box"]) for p in pair+other)/len(unique)
            proposals.append((len(sources), score, vote["name"], unique, box))
    if not proposals:
        return dict(keep, change="no_cross_family_support")
    _, _, name, supports, new = max(proposals)
    if any(_compete(box,new) for box in corroborated):
        return dict(keep, change="distinct_proposals")
    old = q2["box"]
    if any(_compete(p["box"],new) and len(_votes(p["box"],original)) >= 2
           for p in original if p["box"] and not p["cut"]):
        return dict(keep, change="other_instance")
    if old and overlap(old,new) >= .55:
        return dict(keep, change="consistent")
    if old and len(_votes(old, original)) >= 2:
        return dict(keep, change="q2_support")
    return dict(box=new, selected=name, support=supports, status="ok",
                change="from_empty" if old is None else "updated")
