"""Design CabinLake fixed routes offline, isolated from observation, planning and control."""
import argparse
from collections import Counter
from hashlib import sha256
from itertools import combinations
import json
import math
from pathlib import Path

import cv2
import numpy as np

from tools.outdoor import terrain


GRID = .1
LEVELS = np.arange(-3, 4)*.2
MID = len(LEVELS)//2
TREE, WATER = terrain.LABELS.index("tree"), terrain.LABELS.index("water")
KINDS = ("detour", "forest", "unknown", "dynamic", "turn", "straight")
SEED = 67931


def atlas(folder):
    record = json.loads((folder/"summary.json").read_bytes())
    if (record["schema"] != terrain.VERSION or record["survey_only"] is not True or
            record["hashes"]["atlas.npz"] != terrain.digest(folder/"atlas.npz")):
        raise ValueError("unverified surface map")
    with np.load(folder/"atlas.npz", allow_pickle=False) as raw:
        return {key: raw[key] for key in raw.files}


def tiles(data, width=30., stride=20.):
    """Rank survey windows by direct coverage. These statistics are not floor labels."""
    z, labels = data["surface_z"], data["classes"]
    res, origin = float(data["resolution"]), data["origin_xy"]
    out = []
    size, jump = int(round(width/res)), int(round(stride/res))
    if min(size, jump) < 1:
        raise ValueError("empty tile")
    for y in range(0, z.shape[0]-size+1, jump):
        for x in range(0, z.shape[1]-size+1, jump):
            area = np.s_[y:y+size, x:x+size]
            block = z[area]
            mask = np.isfinite(block)
            if mask.mean() < .65:
                continue
            low, median, high = map(float, np.percentile(block[mask], [10, 50, 90]))
            a = origin + res*np.array([x, y])
            b = a+size*res
            out.append(dict(bounds=[*a, *b], surface_z=[low, median, high],
                            station_target_z=round(max(1.5, low+3.8), 1),
                            coverage=float(mask.mean()), two_down=float((data["down_views"][area] >= 2).mean()),
                            near_low=float((np.abs(block-low) < .4).mean()),
                            elevated=float((block > low+2.).mean()), trees=float((labels[area] == TREE).mean()),
                            water=float((labels[area] == WATER).mean()),
                            laser=float((data["laser_views"][area] > 0).mean())))
    return sorted(out, key=lambda t: (-t["two_down"], -t["coverage"], t["bounds"]))


def stations(bounds, z, spacing=5., coarse=None, canopy=False):
    """Generate station centers. Avoid measured solids in the static fixture when possible."""
    xmin, ymin, xmax, ymax = bounds
    if (not 1.5 <= spacing <= 10. or not np.isfinite(bounds).all() or
            not 0 < xmax-xmin <= 150. or not 0 < ymax-ymin <= 150. or not .8 < z < 80.):
        raise ValueError("invalid survey patch")
    xs = np.linspace(xmin, xmax, int(math.ceil((xmax-xmin)/spacing))+1)
    ys = np.linspace(ymin, ymax, int(math.ceil((ymax-ymin)/spacing))+1)
    output = []
    if coarse is not None:
        surface = coarse["surface_z"]
        scale = float(coarse["resolution"])
        room = clearance(np.isfinite(surface) & (surface < z-.5), scale)
        if canopy:
            # Only a static camera can be placed in an unconfirmed gap under
            # an elevated canopy. A fresh low-altitude survey is mandatory.
            under = (surface > z+3.) & (coarse["laser_top_z"] < z-1.)
            room[under & (room == 0)] = 1.1
    for j, y in enumerate(ys):
        rows = []
        for i, x in enumerate(xs):
            xy = np.array([x, y])
            if coarse is not None:
                # A visible canopy is not automatically treated as an empty
                # space beneath it. Do the unobstructed static stations first.
                cell = np.floor((xy-coarse["origin_xy"])/scale).astype(int)
                shift = int(math.ceil(spacing*.35/scale))
                u, v = np.meshgrid(np.arange(-shift, shift+1), np.arange(-shift, shift+1))
                dx, dy = u+cell[0], v+cell[1]
                ok = (dx >= 0) & (dy >= 0) & (dx < room.shape[1]) & (dy < room.shape[0])
                if not ok.any():
                    continue
                cells = np.c_[dx[ok], dy[ok]]
                candidates = coarse["origin_xy"]+scale*(cells+.5)
                dist = np.linalg.norm(candidates-xy, axis=1)
                inside = (room[dy[ok],dx[ok]] >= 1.1) & (dist <= spacing*.35)
                if not inside.any():
                    continue
                xy = candidates[inside][np.argmin(dist[inside])]
            # Three adjacent horizontal cameras, alternating blind directions.
            # A 1.25 m lift puts even the top band below the horizon. A
            # horizontal ray with no return must never clear that band.
            yaw = ((i+2*j) % 4)*math.pi/2
            rows.append(dict(enu=[*map(float, xy), round(z+1.25, 6)], yaw_enu=yaw, channels=[3,0,1,2]))
        output.extend(rows if j % 2 == 0 else reversed(rows))
    if not output:
        raise ValueError("no clear station sites, inspect the coarse patch")
    terrain.plan(stations=output)
    return output


def clearance(mask, resolution=GRID):
    # Shrink by a cell half-diagonal. Outside the survey is always unknown.
    distance = cv2.distanceTransform(np.pad(mask.astype(np.uint8), 1), cv2.DIST_L2, cv2.DIST_MASK_PRECISE)
    return np.maximum(0., (distance[1:-1, 1:-1]-math.sqrt(.5))*resolution)


def near(mask, radius=1):
    kernel = np.ones((1+2*radius, 1+2*radius), np.uint8)
    return cv2.dilate(mask.astype(np.uint8), kernel).astype(bool)


def plane_fit(data, xy, z, radius=1.25):
    """Ground and launch column test using only directly viewed flat patches and measured rays."""
    step = float(data["resolution"])
    center = (np.asarray(xy)-data["origin_xy"])/step
    x0, y0 = np.floor(center-radius/step).astype(int)
    x1, y1 = np.ceil(center+radius/step).astype(int)
    h, w = data["surface_z"].shape
    if min(x0, y0) < 0 or x1 > w or y1 > h:
        return None
    v, u = np.mgrid[y0:y1, x0:x1]
    dx, dy = (u+.5-center[0])*step, (v+.5-center[1])*step
    dist = np.hypot(dx, dy)
    disk, core = dist <= radius, dist <= .85
    block = np.s_[y0:y1, x0:x1]
    surface, lower = data["surface_z"][block], data["lower_z"][block]
    observed = disk & np.isfinite(surface) & np.isfinite(lower)
    if (observed.sum() < max(16, .90*disk.sum()) or not observed[core].all() or
            np.isin(data["classes"][block][core], [TREE, WATER, 3, 4]).any()):
        return None
    a = np.c_[dx[observed], dy[observed], np.ones(observed.sum())]
    slope_e, slope_n, floor = np.linalg.lstsq(a, surface[observed], rcond=None)[0]
    slope = math.hypot(slope_e, slope_n)
    predicted = slope_e*dx+slope_n*dy+floor
    residual = np.maximum(abs(surface-predicted), abs(lower-predicted))
    laser = data["laser_top_z"][block]
    agree = int((observed & (abs(laser-predicted) <= .20)).sum())
    p95 = float(np.percentile(residual[observed], 95))
    # The flight process spawns at PlayerStart z=0, then settles and ascends.
    # A high, level canopy or a submerged surface is not a launch site.
    if (not 1.5 <= z-floor <= 20. or not -1.8 <= floor <= .20 or slope > .15 or p95 > .12 or
            residual[core].max() > .20 or np.any((laser > predicted+.22) & core) or agree < 5):
        return None
    return dict(floor_z=round(float(floor), 6), agl_m=round(float(z-floor), 6), slope=round(slope, 6),
                p95_m=round(p95, 6), laser_cells=agree, down_fraction=round(float(observed.sum()/disk.sum()), 6))


class Slice:
    """Projection tests at physical heights through the commanded cruise altitude."""
    def __init__(self, bounds, altitude):
        self.origin = np.array(bounds[:2], float)
        self.z = float(altitude)
        dims = np.ceil((np.asarray(bounds[2:])-self.origin)/GRID).astype(int)
        if not .8 < self.z < 80. or np.any(dims < 10) or dims.prod() > 2000000:
            raise ValueError("use a smaller 0.1 m survey patch")
        self.shape = tuple(dims[::-1])
        shape = (len(LEVELS), *self.shape)
        self.seen = np.zeros(shape, np.uint16)
        self.hits = np.zeros(shape, np.uint16)
        self.laser = np.zeros(shape, np.uint16)
        self.trees = np.zeros(self.shape, np.uint16)
        self.all_depth = np.zeros(shape, bool)
        self.all_laser = np.zeros(shape, bool)
        self.used = []

    def bin(self, points, volume):
        indices, inside = terrain.indices(points, self.origin, GRID, self.shape)
        bins = np.floor((points[inside, 2]-self.z+.7)/.2).astype(int)
        ok = (bins >= 0) & (bins < len(LEVELS))
        volume.reshape(len(LEVELS), -1)[bins[ok], indices[ok]] = True
        return inside, ok, indices[ok]

    def observe(self, depth, good, meta, free):
        """Only visible, pre-return volume is clear. Invalid sky never clears cells."""
        camera, axes = np.asarray(meta["camera_enu"]), np.asarray(meta["axes_enu"])
        minimum = cv2.erode(np.where(good, depth, 0.).astype(np.float32), np.ones((3,3), np.uint8))
        xy = (camera[:2]-self.origin)/GRID
        reach = int(17./GRID)
        x0, y0 = np.maximum(np.floor(xy).astype(int)-reach, 0)
        x1, y1 = np.minimum(np.ceil(xy).astype(int)+reach, self.shape[::-1])
        if x1 <= x0 or y1 <= y0:
            return
        y, x = np.mgrid[y0:y1, x0:x1]
        east = (x+.5-xy[0])*GRID
        north = (y+.5-xy[1])*GRID
        offsets = east[:, :, None]*axes[0]+north[:, :, None]*axes[1]
        for i, dz in enumerate(LEVELS):
            du, dv, plane = np.moveaxis(offsets+(self.z+dz-camera[2])*axes[2], -1, 0)
            visible = (plane > .25) & (plane < 12.) & (abs(du) < .98*plane) & (abs(dv) < .98*plane)
            if not visible.any():
                continue
            d = plane[visible]
            u = np.floor(256.+256.*du[visible]/d).astype(int)
            v = np.floor(256.+256.*dv[visible]/d).astype(int)
            free[i, y[visible], x[visible]] |= minimum[v, u] > d+.12

    def station(self, path, rec):
        position = np.asarray(rec["station"]["enu"])
        if any(math.dist(position, other) < 1. for other in self.used):
            raise ValueError("independent survey stations need at least a 1 m baseline")
        self.used.append(position)
        hit, scan, clear = (np.zeros_like(self.all_depth) for _ in range(3))
        tree = np.zeros(self.shape, bool)
        for camera in rec["cameras"]:
            depth, good, labels, meta = terrain.frame(path, rec, camera)
            self.observe(depth, good, meta, clear)
            v, u = np.nonzero(good & (depth < 12.))
            xyz = terrain.project(depth[v, u], meta, u, v)
            inside, ok, idx = self.bin(xyz, hit)
            tree.reshape(-1)[idx[labels[v,u][inside][ok] == TREE]] = True
        for _, points in terrain.laser(path, rec):
            self.bin(points, scan)
        self.all_depth |= hit
        self.all_laser |= scan
        self.seen += clear
        for k in range(len(LEVELS)):
            self.hits[k] += near(hit[k])
            self.laser[k] += near(scan[k])
        self.trees += near(tree)

    def materialize(self):
        # Dilation only corroborates real surface hits at the same height.
        # A pure dilation halo cannot become a chord obstruction witness.
        actual = self.all_depth & (self.hits >= 2) & (self.laser > 0)
        blocked = np.any(self.all_depth | self.all_laser, axis=0)
        visible = np.all(self.seen > 0, axis=0) & (self.seen[MID] >= 2)
        clear = visible & ~blocked
        center = actual[MID]
        trunk = center & (self.trees >= 2) & (actual.sum(axis=0) >= 3)
        return dict(origin_xy=self.origin, resolution=np.asarray(GRID), z=np.asarray(self.z),
                    levels=LEVELS, visible=visible, blocked=blocked, clear=clear,
                    clearance=clearance(clear), center=center, trunk=trunk, tree_votes=self.trees,
                    seen=self.seen, depth_votes=self.hits, laser_votes=self.laser, actual=actual,
                    depth_hits=self.all_depth, laser_hits=self.all_laser)


def fuse(root, z):
    spec = json.loads((root/"plan.json").read_bytes())
    if spec["schema"] != terrain.VERSION or spec["preset"] != "custom":
        raise ValueError("a dedicated fine survey is required")
    data = atlas(root)
    if abs(float(data["resolution"])-GRID) > 1.e-7:
        raise ValueError("capture the patch with --resolution 0.1")
    accepted, _ = terrain.verified(root, spec)
    if not accepted:
        raise ValueError("empty fine survey")
    view = Slice(spec["bounds"], z)
    for folder, row in accepted.values():
        view.station(folder, row)
    packet = view.materialize()
    np.savez_compressed(root/"slice.npz", **packet)
    image = np.zeros((*view.shape, 3), np.uint8)
    image[packet["clear"]] = (102,83,50)
    image[packet["clearance"] >= .8] = (180,205,117)
    image[packet["blocked"]] = (72,84,159)
    image[packet["center"]] = (51,180,255)
    image[packet["trunk"]] = (30,215,52)
    terrain.encode_png(root/"slice.png", image[::-1])
    result = dict(schema=terrain.VERSION, bounds=spec["bounds"], altitude=float(z),
                  stations=len(accepted), planned=len(spec["stations"]), resolution=GRID,
                  clear_m2=float(packet["clear"].sum()*GRID**2),
                  corridor_m2=float((packet["clearance"] >= .8).sum()*GRID**2),
                  solid_cells=int(packet["center"].sum()), tree_cells=int(packet["trunk"].sum()),
                  hashes={name: terrain.digest(root/name) for name in
                          ("plan.json", "capture.jsonl", "summary.json", "slice.npz", "slice.png")})
    (root/"slice.json").write_bytes(terrain.canonical(result))
    return result


def identity(obj):
    return sha256(terrain.canonical(obj)).hexdigest()


def read_record(path):
    obj = json.loads(path.read_bytes())
    if identity(obj) != terrain.digest(path):
        raise ValueError("noncanonical record: "+path.name)
    return obj


def verify_arrays(rebuilt, saved):
    if set(rebuilt) != set(saved):
        raise ValueError("incomplete survey arrays")
    for key, array in rebuilt.items():
        other = saved[key]
        if (array.shape != other.shape or array.dtype != other.dtype or
                not np.allclose(array, other, rtol=0., atol=2.e-5, equal_nan=True)):
            raise ValueError("survey replay mismatch: "+key)


def rounded(xy, height=None):
    point = np.asarray(xy, float).round(5).tolist()
    return point if height is None else [*point, float(height)]


def line(a, b, interval=.05):
    return np.linspace(a, b, 1+int(math.ceil(math.dist(a, b)/interval)))


def stems(data):
    """Return separate, vertically supported, semantic and physical trunk candidates."""
    count, components, sizes, _ = cv2.connectedComponentsWithStats(near(data["trunk"]).astype(np.uint8))
    result = []
    for i in range(1, count):
        x, y, w, h, _ = sizes[i]
        if max(w, h) > 18:
            continue
        region = np.s_[y:y+h, x:x+w]
        member = (components[region] == i) & data["trunk"][region]
        if member.sum() < 2:
            continue
        rows, cols = np.nonzero(member)
        yx = np.c_[x+cols,y+rows]
        observed = np.flatnonzero(data["actual"][:,y+rows,x+cols].any(axis=1))
        if not (len(observed) >= 4 and observed[-1]-observed[0] >= 4):
            continue
        center = data["origin_xy"]+(yx.mean(axis=0)+.5)*GRID
        result.append(dict(center=rounded(center), pixels=int(member.sum()),
                           span_z_m=round((int(observed[-1])-int(observed[0]))*.2, 2)))
    return result


class Patch:
    def __init__(self, surface, data, proof, mount):
        self.surface, self.data, self.proof, self.mount = surface, data, proof, mount
        self.origin = data["origin_xy"]
        self.z = float(data["z"])
        self.h, self.w = data["clearance"].shape
        self.stems = stems(data)
        self.xy = np.array([t["center"] for t in self.stems], float).reshape(-1,2)

    @classmethod
    def read(cls, root, mount, *, raw=False):
        receipt = read_record(root/"slice.json")
        files = ("plan.json", "capture.jsonl", "summary.json", "slice.npz")
        if (receipt["schema"] != terrain.VERSION or receipt["resolution"] != GRID or
                any(receipt["hashes"][f] != terrain.digest(root/f) for f in files)):
            raise ValueError("unverified fine survey")
        summary, plan = read_record(root/"summary.json"), read_record(root/"plan.json")
        captured = [json.loads(s) for s in (root/"capture.jsonl").read_bytes().splitlines()]
        keys = [s["id"] for s in captured if s["stored"] is True]
        stations = plan["stations"]
        if (any(summary["hashes"][f] != receipt["hashes"][f] for f in ("plan.json", "capture.jsonl")) or
                plan["schema"] != terrain.VERSION or plan["preset"] != "custom" or
                plan["resolution"] != GRID or plan["labels"] != list(terrain.LABELS) or
                not plan["bounds"] == summary["bounds"] == receipt["bounds"] or
                not receipt["planned"] == summary["planned"] == len(stations) or
                not receipt["stations"] == summary["captured"] == len(keys) == len(set(keys)) or
                not keys or not set(keys) <= {s["id"] for s in stations} or
                any(set(s["channels"]) != {0,1,2,3} for s in stations) or
                not summary["aligned_scans"]):
            raise ValueError("mixed survey products")
        with np.load(root/"slice.npz", allow_pickle=False) as src:
            data = {k: src[k] for k in src.files}
        surface = atlas(root)
        view = Slice(plan["bounds"], receipt["altitude"])
        if (not np.array_equal(data["origin_xy"], surface["origin_xy"]) or
                not np.array_equal(data["origin_xy"], view.origin) or
                not np.array_equal(data["levels"], LEVELS) or
                not data["clearance"].shape == surface["surface_z"].shape == view.shape or
                float(data["z"]) != receipt["altitude"] or float(data["resolution"]) != GRID):
            raise ValueError("wrong survey frame")
        if raw:
            accepted, _ = terrain.verified(root, plan)
            for folder, row in accepted.values():
                view.station(folder, row)
            verify_arrays(terrain.raster(plan, accepted), surface)
        else:
            # Recompute all masks from measured layers even on a compact copy.
            for attr, key in (("seen", "seen"), ("hits", "depth_votes"), ("laser", "laser_votes"),
                              ("trees", "tree_votes"), ("all_depth", "depth_hits"), ("all_laser", "laser_hits")):
                setattr(view, attr, data[key])
        verify_arrays(view.materialize(), data)
        return cls(surface, data, receipt, mount)

    def sample(self, key, points):
        x, y = np.floor((np.asarray(points)-self.origin)/GRID).astype(int).T
        valid = (x >= 0) & (x < self.w) & (y >= 0) & (y < self.h)
        values = self.data[key][...,np.clip(y, 0, self.h-1),np.clip(x, 0, self.w-1)]
        return values*valid

    def clearance(self, points):
        return float(self.sample("clearance", points).min())

    def starts(self):
        result = []
        for y in range(15, self.h-15, 12):
            for x in range(15, self.w-15, 12):
                if self.data["clearance"][y,x] < 1.1:
                    continue
                xy = self.origin+(np.array([x, y])+.5)*GRID
                floor = plane_fit(self.surface, xy, self.z)
                if floor:
                    result.append((xy, floor))
        return result

    def obstruction(self, a, b, *, occlusion=False):
        """Witness a real surface through a straight chord with lateral support."""
        path = line(a, b)
        if occlusion:
            # Ray from the physical sensor mount to the nominal center-height
            # witness, not a ray from camera height or a projection of the roof.
            height = self.mount*np.linspace(1., 0., len(path))
            index = np.rint(height/.2).astype(int)+MID
            inside = self.sample("actual", path)[index, np.arange(len(path))]
        else:
            inside = self.sample("center", path)
            index = np.full(len(path), MID)
        hit = np.flatnonzero(inside)
        if not len(hit):
            return None
        axis = (b-a)/math.dist(a,b)
        left = np.array([-axis[1], axis[0]])
        for k in hit:
            center, level = path[k], index[k]
            if min(math.dist(center, a), math.dist(center, b)) < (.65 if occlusion else 2.7):
                continue
            # Near a curved trunk, adjacent supported pixels may lie a few
            # centimeters up or downstream from the central ray.
            sub = center+np.arange(-2,3)[:,None]*axis*GRID
            if not all(self.sample("actual", sub+offset*left)[level].any() for offset in (-.10,.10)):
                continue
            position = rounded(center, self.z+LEVELS[level])
            cell = np.floor((center-self.origin)/GRID).astype(int)
            ij = (level,cell[1],cell[0])
            return dict(point=position, index_xyz=[int(cell[0]), int(cell[1]), int(level)],
                        along_m=round(math.dist(a,center), 5),
                        depth_votes=int(self.data["depth_votes"][ij]),
                        laser_votes=int(self.data["laser_votes"][ij]))
        return None

    def detour(self, start, end, axis, left):
        block = self.obstruction(start, end)
        if not block:
            return None
        cross = np.asarray(block["point"][:2])
        for shift in (1.3,-1.3,1.8,-1.8,2.3,-2.3,2.8,-2.8):
            a, b = cross-.65*axis+shift*left, cross+.65*axis+shift*left
            path = np.vstack([line(start, a), line(a, b), line(b, end)])
            margin = self.clearance(path)
            if margin >= .8:
                # These intermediate coordinates belong in the private
                # feasibility record. The vehicle receives only the far end.
                return dict(blocker=block, normal=rounded(axis), clearance_m=margin,
                            free_alternative=[rounded(a, self.z), rounded(b, self.z)])
        return None

    def forest(self, start, end, axis, left):
        if len(self.xy) < 4:
            return None
        distance = math.dist(start, end)
        forward, lateral = (self.xy-start)@axis, (self.xy-start)@left
        in_band = (forward > 1.) & (forward < distance-1.) & (abs(lateral) <= 4.) & (abs(lateral) > .8)
        gates = []
        for a in np.flatnonzero(in_band & (lateral > 0.)):
            for b in np.flatnonzero(in_band & (lateral < 0.)):
                width = float(lateral[a]-lateral[b])
                if 1.8 <= width <= 7. and abs(forward[a]-forward[b]) <= 2.:
                    # Intersect the direct chord with the measured stem-to-stem
                    # segment, whose ends may be longitudinally staggered.
                    along = (forward[b]*lateral[a]-forward[a]*lateral[b])/width
                    gates.append((float(along), int(a), int(b), width))
        chosen, used = [], set()
        for along, i, j, width in sorted(gates):
            if i in used or j in used or chosen and along < chosen[-1]["along_m"]+2.5:
                continue
            used.update((i, j))
            span = self.xy[i]-self.xy[j]
            normal = np.array([span[1],-span[0]])/np.linalg.norm(span)
            chosen.append(dict(point=rounded(start+along*axis, self.z), normal=rounded(normal), along_m=along,
                               left=self.stems[i], right=self.stems[j], width_m=width,
                               stem_distance_m=math.dist(self.xy[i], self.xy[j])))
            if len(chosen) == 2:
                return dict(pairs=chosen)
        return None

    def shadow(self, start, vertex, direction):
        for after in (1.5, 2., 2.5, 3., 3.5):
            point = vertex+after*direction
            if not 3.5 <= math.dist(start, point) <= 7.:
                continue
            hidden = [point+t*direction for t in (-.2, 0., .2)]
            blocks = []
            for p in hidden:
                hit = self.obstruction(start, p, occlusion=True)
                if not hit:
                    break
                blocks.append(hit)
            if len(blocks) == len(hidden):
                return dict(strip=[rounded(p, self.z) for p in hidden], normal=rounded(direction),
                            blockers=blocks, initial_distance_m=math.dist(start, point))
        return None

    def candidates(self, start, floor, angle, kinds):
        axis = np.array([math.cos(angle),math.sin(angle)])
        left = np.array([-axis[1], axis[0]])
        distance = np.arange(0., 25.01, .05)
        ray = start+distance[:,None]*axis
        free = self.sample("clearance", ray)
        blocked = np.flatnonzero(free < .8)
        reach = distance[max(0, blocked[0]-1)] if blocked.size else distance[-1]

        patch_id = identity(self.proof)
        def option(kind, points, margin, detail=None, redirect=None, trigger=None):
            return dict(kind=kind, start_enu=rounded(start, self.z), yaw_enu=float(angle),
                        vertices=[rounded(p,self.z) for p in points],
                        retarget_route=None if redirect is None else [rounded(redirect, self.z)],
                        trigger_m=trigger, witness=dict(floor=floor, clearance_m=float(margin),
                        patch=patch_id, geometry=detail))

        if "straight" in kinds and reach >= 12.:
            length = next(t for t in (24.,20.,16.,12.) if reach >= t)
            yield option("straight", [start+length*axis], free[:int(round(length*20))+1].min())
        if "detour" in kinds and 2. <= reach < 13. and np.any(self.sample("center", ray)):
            for length in (9.,12.,15.,18.):
                end = start+length*axis
                if reach >= length or self.clearance([end]) < 1.:
                    continue
                detail = self.detour(start, end, axis, left)
                if detail:
                    yield option("detour", [end], detail["clearance_m"], detail)
                    break
        if "forest" in kinds and reach >= 7.:
            length = min(18., math.floor(reach))
            end = start+length*axis
            detail = self.forest(start, end, axis, left)
            if detail:
                yield option("forest", [end], free[:int(round(length*20))+1].min(), detail)
        if "dynamic" in kinds and reach >= 9.:
            for sign in (-1., 1.):
                pivot = start+3.6*axis
                target = pivot+3.5*axis+sign*6.*left
                margin = min(free[:181].min(), self.clearance(line(pivot,target)))
                if margin >= 1.0:
                    yield option("dynamic", [start+9.*axis], margin, redirect=target, trigger=3.6)
        if not ({"turn", "unknown"} & kinds) or reach < 4.5:
            return
        vertex = start+4.5*axis
        for direction in (left, -left):
            target = vertex+6.5*direction
            margin = min(free[:91].min(), self.clearance(line(vertex,target)))
            if margin < .8:
                continue
            if "unknown" in kinds:
                detail = self.shadow(start, vertex, direction)
                if detail:
                    yield option("unknown", [vertex, target], margin, detail)
            if "turn" in kinds:
                yield option("turn", [vertex, target], margin)


def geometry(candidate):
    return {k: candidate[k] for k in ("kind", "start_enu", "yaw_enu", "vertices", "retarget_route", "trigger_m")}


def footprints(route):
    a = np.array(route["start_enu"][:2])
    path = []
    for v in route["vertices"]:
        b = np.array(v[:2])
        path.append(line(a, b, .25))
        a = b
    if route.get("retarget_route"):
        source = np.array(route["start_enu"][:2])
        a = source+(a-source)*route["trigger_m"]/math.dist(source,a)
        for v in route["retarget_route"]:
            b = np.array(v[:2])
            path.append(line(a,b,.25))
            a = b
    return np.vstack(path)


def independent(candidate, others, min_sep):
    """Exclude reversed or near-duplicate geometry even if the labels differ."""
    def ends(r):
        return np.array(r["start_enu"][:2]), np.array((r.get("retarget_route") or r["vertices"])[-1][:2])
    a, b = ends(candidate)
    for r in others:
        c, d = ends(r)
        if (math.dist(a,c) < min_sep or max(math.dist(a,d),math.dist(b,c)) < 2. or
                candidate["kind"] == r["kind"] and math.dist(b,d) < 2.):
            return False
        if candidate["kind"] == r["kind"] == "detour":
            if math.dist(candidate["witness"]["geometry"]["blocker"]["point"],
                         r["witness"]["geometry"]["blocker"]["point"]) < 2.:
                return False
        if candidate["kind"] == r["kind"] == "forest":
            def stems_of(row):
                return {tuple(pair[side]["center"]) for pair in row["witness"]["geometry"]["pairs"]
                        for side in ("left", "right")}
            if any(math.dist(a,b) < .8 for a in stems_of(candidate) for b in stems_of(r)):
                return False
        if candidate["kind"] == r["kind"] == "unknown":
            if math.dist(candidate["witness"]["geometry"]["strip"][1],
                         r["witness"]["geometry"]["strip"][1]) < 2.:
                return False
    return True


# A quarter degree moves the end of an 18 m chord by less than one cell.
FOREST_BEARINGS = 1440


def forest_windows(patch, angle, launches):
    """Launch cells in the common strip of two possible measured gates.

    The projection is only a prefilter. Every proposal must still pass the
    unmodified ground fit, five-centimetre ray and actual forest witness.
    """
    axis = np.array([math.cos(angle), math.sin(angle)])
    left = np.array([-axis[1], axis[0]])
    f, y = patch.xy @ axis, patch.xy @ left
    gap = y[:, None] - y
    positive, negative = np.nonzero((gap >= 1.8) & (gap <= 7.) & (abs(f[:, None] - f) <= 2.))
    for first, second in combinations(zip(positive, negative), 2):
        ids = [*first, *second]
        if len(set(ids)) != 4:
            continue
        # All four stems must project strictly inside the two end margins.
        low, high = max(f[ids]) + 1. - 18., min(f[ids]) - 1.
        a, b, c, d = ids
        lo = max(y[a]-4., y[c]-4., y[b]+.8, y[d]+.8)
        hi = min(y[a]-.8, y[c]-.8, y[b]+4., y[d]+4.)
        if high <= low or hi < lo:
            continue

        def along(pair, offset):
            i, j = pair
            return f[j] + (f[i]-f[j]) * (offset-y[j]) / (y[i]-y[j])

        # The difference of the two intersections is affine in the offset.
        if max(abs(along(first, o)-along(second, o)) for o in (lo, hi)) < 2.5:
            continue
        corners = np.array([axis*s + left*o for s in (low, high) for o in (lo, hi)])
        x0, y0 = np.maximum(15, np.floor((corners.min(axis=0)-patch.origin)/GRID).astype(int))
        x1, y1 = np.minimum([patch.w-15, patch.h-15],
                            np.ceil((corners.max(axis=0)-patch.origin)/GRID).astype(int))
        if x1 <= x0 or y1 <= y0:
            continue
        ys, xs = np.nonzero(launches[y0:y1, x0:x1])
        if not len(xs):
            continue
        xy = patch.origin + (np.c_[x0+xs, y0+ys] + .5) * GRID
        s, t = (xy*axis).sum(axis=1), (xy*left).sum(axis=1)
        hits = ((s > low) & (s < high) & (t >= lo) & (t <= hi) &
                (abs(along(first, t)-along(second, t)) >= 2.5))
        if not hits.any():
            continue
        # A subset of Patch.candidates' samples can reject a blocked chord
        # cheaply. It cannot establish clearance or qualify a forest route.
        xy = xy[hits]
        need = np.maximum(7., np.floor(max(f[ids])-s[hits])+2.)
        sample = np.arange(0., 18.01, .05)[::5]
        probes = xy[:, None, :] + (sample[:, None]*axis)[None, :, :]
        room = patch.sample("clearance", probes.reshape(-1, 2)).reshape(len(xy), -1)
        keep = ((room >= .8) | (sample > need[:, None])).all(axis=1)
        if keep.any():
            yield patch.xy[ids], xy[keep]


def forest_stems(row):
    return [pair[key]["center"] for pair in row["witness"]["geometry"]["pairs"]
            for key in ("left", "right")]


def repeated_stem(centers, patch, used):
    """Retain the 0.8 m plan-view test and widen it across overlapping heights."""
    x0, y0, x1, y1 = patch.proof["bounds"]
    for prior, source in used:
        a0, b0, a1, b1 = source.proof["bounds"]
        overlap = min(x1, a1) > max(x0, a0) and min(y1, b1) > max(y0, b0)
        radius = 1.8 if patch.z != source.z and overlap else .8
        if any(math.dist(a, b) < radius for a in centers for b in prior):
            return True
    return False


def dense_forest(patch, rng, used):
    def enough_stems():
        return sum(not repeated_stem([p], patch, used) for p in patch.xy) >= 4

    if not enough_stems():
        return
    # A launch disk cannot have five agreeing laser cells if even the
    # enclosing square contains fewer than five finite laser observations.
    window = 2*math.ceil(1.25/float(patch.surface["resolution"])) + 1
    finite = np.isfinite(patch.surface["laser_top_z"]).astype(np.uint8)
    count = cv2.boxFilter(finite, cv2.CV_32S, (window, window),
                          normalize=False, borderType=cv2.BORDER_CONSTANT)
    launches = (patch.data["clearance"] >= 1.1) & (count >= 5)
    floors = {}
    for index in rng.permutation(FOREST_BEARINGS):
        angle = int(index) * (2.*math.pi/FOREST_BEARINGS)
        examined = set()
        for centers, points in forest_windows(patch, angle, launches):
            if repeated_stem(centers, patch, used):
                continue
            for i in rng.permutation(len(points)):
                start = points[i]
                key = tuple(start)
                if key in examined:
                    continue
                examined.add(key)
                if key not in floors:
                    floors[key] = plane_fit(patch.surface, start, patch.z)
                if floors[key] is None:
                    continue
                before = len(used)
                yield from patch.candidates(start, floors[key], angle, {"forest"})
                # The consumer appends only accepted, actual witness stems.
                if len(used) != before:
                    if not enough_stems():
                        return
                    if repeated_stem(centers, patch, used):
                        break


def supplement_forest(patches, extra, seed, count, result, old, rejected, origins):
    """Append only. All original candidates, selections and RNG draws are final."""
    rng = np.random.default_rng(seed)
    missing = count - sum(row["kind"] == "forest" for row in result)
    by_id = {identity(p.proof): p for p in (*patches, *extra)}
    used = [(forest_stems(row), by_id[row["witness"]["patch"]]) for row in result if row["kind"] == "forest"]
    stats = dict(method="measured-pairs-v1", bearings=FOREST_BEARINGS, cell_m=GRID,
                 original_selected=len(result), extra_patches=len(extra), grid_candidates=0,
                 grid_selected=0, dense_candidates=0, dense_selected=0)

    def accept(candidate):
        nonlocal missing
        patch = by_id[candidate["witness"]["patch"]]
        actual = forest_stems(candidate)
        if not independent(candidate, result, 2.) or repeated_stem(actual, patch, used):
            rejected["similar"] += 1
            return False
        new = footprints(candidate)
        if any(np.any(np.sum((path[:, None]-new)**2, axis=-1) < 8.25**2) for path in old):
            rejected["prior_corridor"] += 1
            return False
        result.append(candidate)
        used.append((actual, patch))
        missing -= 1
        return True

    # Extra patches never participate in the primary lottery or any other kind.
    grid = []
    for patch in extra:
        starts = patch.starts()
        origins.append(dict(patch=identity(patch.proof), starts=len(starts), stems=len(patch.stems),
                            bounds=patch.proof["bounds"], altitude=patch.z, forest_only=True))
        for index in rng.permutation(len(starts))[:160]:
            start, floor = starts[index]
            for i in range(16):
                grid.extend(patch.candidates(start, floor, i*math.pi/8, {"forest"}))
    stats["grid_candidates"] = len(grid)
    for index in rng.permutation(len(grid)):
        if not missing:
            break
        if accept(grid[index]):
            stats["grid_selected"] += 1
    for patch in (*patches, *extra):
        if not missing:
            break
        for row in dense_forest(patch, rng, used):
            stats["dense_candidates"] += 1
            if accept(row):
                stats["dense_selected"] += 1
                if not missing:
                    break
    return stats


def design(patches, split, count, kinds, seed, exclude, *, forest_supplement=False, forest_extra=()):
    """Predetermined geometrical screening and seeded selection, without controller outcomes."""
    if forest_extra and not forest_supplement or forest_supplement and (split != "H" or "forest" not in kinds):
        raise ValueError("forest supplement requires holdout forest and explicit opt-in")
    if not 1 <= count <= 50 or not kinds or not kinds <= set(KINDS):
        raise ValueError("invalid route quota")
    rng = np.random.default_rng(seed)
    origins, pool, rejected = [], {kind: [] for kind in kinds}, Counter()
    old = [footprints(r) for r in exclude if r["kind"] != "video"]
    for patch in patches:
        starts = patch.starts()
        origins.append(dict(patch=identity(patch.proof), starts=len(starts), stems=len(patch.stems),
                            bounds=patch.proof["bounds"], altitude=patch.z))
        for index in rng.permutation(len(starts))[:160]:
            start, floor = starts[index]
            for i in range(16):
                for row in patch.candidates(start, floor, i*math.pi/8, kinds):
                    pool[row["kind"]].append(row)
    result = []
    for kind in KINDS:
        if kind not in pool:
            continue
        candidates = pool[kind]
        attempts = []
        for i in rng.permutation(len(candidates)):
            candidate = candidates[i]
            if not independent(candidate, result+attempts, 2. if split == "H" else 1.):
                rejected["similar"] += 1
                continue
            if old:
                new = footprints(candidate)
                if any(np.any(np.sum((path[:, None]-new)**2, axis=-1) < 8.25**2) for path in old):
                    rejected["prior_corridor"] += 1
                    continue
            attempts.append(candidate)
            if len(attempts) == count:
                break
        result.extend(attempts)
    rng.shuffle(result)
    if forest_supplement:
        supplemental = supplement_forest(patches, forest_extra, seed, count, result, old, rejected, origins)
    missing = {k: count-sum(r["kind"] == k for r in result) for k in kinds}
    stats = dict(seed=seed, sources=origins, candidates={k: len(v) for k,v in pool.items()},
                 rejected=dict(rejected), missing={k:v for k,v in missing.items() if v},
                 requested_per_kind=count, selected=len(result))
    if forest_supplement:
        supplemental["original_candidates"] = stats["candidates"]["forest"]
        stats["candidates"]["forest"] += supplemental["grid_candidates"] + supplemental["dense_candidates"]
        stats["forest_supplement"] = supplemental
    return result, stats


def prior_areas(paths):
    old, limits = [], []
    for item in paths:
        rows = read_record(item)
        if not isinstance(rows, list) or not rows or any(row["split"] != "D" for row in rows):
            raise ValueError("expected development manifests")
        old.extend(rows)
        plan = item.parent/"design.json"
        if plan.exists():
            spec = read_record(plan)
            if spec["manifest_sha"] != identity(rows) or spec["split"] != "D":
                raise ValueError("development receipt mismatch")
            limits.extend(source["bounds"] for source in spec["sources"])
    return old, limits


def distinct_areas(limits, patch):
    x0, y0, x1, y1 = patch.proof["bounds"]
    return all(max(x0-a1, a0-x1, y0-b1, b0-y1) >= 2. for a0, b0, a1, b1 in limits)


def assemble(folders, *, split, count, kinds, seed, mount, exclusions, horizon=2., raw=False,
             forest_supplement=False, forest_extra=()):
    if forest_extra and not forest_supplement or forest_supplement and split != "H":
        raise ValueError("forest supplement requires holdout and explicit opt-in")
    if (not -.20 <= mount <= .40 or horizon not in (2.,2.8) or split not in ("D", "H") or
            split == "H" and (kinds != set(KINDS) or count < 4 or not exclusions)):
        raise ValueError("expected measured mount and horizon, full holdout >=24 and excluded development")
    old, limits = prior_areas(exclusions)
    patches = [Patch.read(f, mount, raw=raw) for f in folders]
    extra = [Patch.read(f, mount, raw=raw) for f in forest_extra]
    all_patches = patches + extra
    if not patches or len(set(identity(p.proof) for p in all_patches)) != len(all_patches):
        raise ValueError("missing or duplicate surveys")
    if split == "H":
        if not limits or not any(r["kind"] in KINDS for r in old):
            raise ValueError("development manifest with adjacent design.json required")
        if not all(distinct_areas(limits,p) for p in all_patches):
            raise ValueError("fine surveys overlap development areas")
        if any(p.proof["stations"] != p.proof["planned"] for p in all_patches):
            raise ValueError("incomplete holdout survey")
    rows, stats = design(patches, split, count, kinds, seed, old,
                         forest_supplement=forest_supplement, forest_extra=extra)
    stats.update(schema="cabinlake-routes-v1", split=split, mount_z=mount, horizon=horizon,
                 exclusions=[terrain.digest(e) for e in exclusions], prior_bounds=limits)
    manifest, proofs = [], {}
    for row in rows:
        name = split+"-"+row["kind"]+"-"+identity(geometry(row))[:12]
        details = dict(id=name, mount_z=mount, horizon=horizon, **geometry(row), **row["witness"])
        proofs[name] = details
        private = dict(id=name, sha256=identity(details))
        manifest.append(dict(id=name, split=split, **geometry(row), gate_m=.5, timeout_s=205.,
                             fault=None, mount_z=mount, horizon=horizon,
                             obstacle=private if row["kind"] in ("detour","forest") else None,
                             unknown=private if row["kind"] == "unknown" else None))
    stats.update(manifest_sha=identity(manifest), witnesses_sha=identity(proofs))
    return stats, manifest, proofs


def freeze(folders, output, **options):
    stats, manifest, proofs = assemble(folders, **options)
    if not output:
        return stats
    if not manifest or stats["split"] == "H" and stats["missing"]:
        raise ValueError("survey cannot fill frozen quotas: "+terrain.canonical(stats).decode())
    output.mkdir(parents=True, exist_ok=False)
    (output/"witnesses.json").write_bytes(terrain.canonical(proofs))
    (output/"manifest.json").write_bytes(terrain.canonical(manifest))
    (output/"design.json").write_bytes(terrain.canonical(stats))
    return stats


def verify(folders, output, exclusions=(), raw=False, *, forest_extra=()):
    """Rebuild the complete seeded selection; never use flight outcomes or controller logs."""
    record = read_record(output/"design.json")
    roster = read_record(output/"manifest.json")
    details = read_record(output/"witnesses.json")
    stats, manifest, proofs = assemble(
        folders, split=record["split"], count=record["requested_per_kind"],
        kinds=set(record["candidates"]), seed=record["seed"], mount=record["mount_z"],
        exclusions=exclusions, horizon=record["horizon"], raw=raw,
        forest_supplement="forest_supplement" in record, forest_extra=forest_extra)
    if (not manifest or stats["split"] == "H" and stats["missing"] or
            identity(stats) != identity(record) or stats["manifest_sha"] != identity(roster) or
            stats["witnesses_sha"] != identity(details)):
        raise ValueError("invalid route geometry, survey provenance or seeded selection")
    return dict(geometry_replayed=True, raw_replayed=raw, manifest_sha=identity(manifest),
                witnesses_sha=identity(proofs), design_sha=identity(stats), routes=len(manifest),
                split=stats["split"], by_kind=dict(Counter(r["kind"] for r in manifest)))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="action", required=True)
    tile = commands.add_parser("tiles")
    tile.add_argument("root", type=Path)
    tile.add_argument("--width", type=float, default=30.)
    tile.add_argument("--stride", type=float, default=20.)
    grid = commands.add_parser("stations")
    grid.add_argument("out", type=Path)
    grid.add_argument("--bounds", type=float, nargs=4, required=True)
    grid.add_argument("--z", type=float, required=True)
    grid.add_argument("--spacing", type=float, default=5.)
    grid.add_argument("--coarse", type=Path)
    grid.add_argument("--canopy", action="store_true")
    build = commands.add_parser("fuse")
    build.add_argument("root", type=Path)
    build.add_argument("--z", type=float, required=True)
    design_cmd = commands.add_parser("design")
    design_cmd.add_argument("surveys", type=Path, nargs="+")
    design_cmd.add_argument("--split", choices=("D", "H"), default="D")
    design_cmd.add_argument("--count", type=int, default=1)
    design_cmd.add_argument("--kinds", nargs="+", choices=KINDS, default=KINDS)
    design_cmd.add_argument("--mount-z", required=True, type=float)
    design_cmd.add_argument("--horizon", type=float, choices=(2.,2.8), default=2.)
    design_cmd.add_argument("--seed", type=int, default=SEED)
    design_cmd.add_argument("--exclude", nargs="+", type=Path, default=[])
    design_cmd.add_argument("--forest-supplement", action="store_true",
                            help="H only: append independent measured forest routes after the primary draw")
    design_cmd.add_argument("--forest-extra", nargs="+", type=Path, default=[],
                            help="ordered additional surveys for the forest supplement only")
    design_cmd.add_argument("--out", type=Path)
    check = commands.add_parser("verify")
    check.add_argument("design", type=Path)
    check.add_argument("surveys", type=Path, nargs="+")
    check.add_argument("--exclude", nargs="+", type=Path, default=[])
    check.add_argument("--forest-extra", nargs="+", type=Path, default=[])
    check.add_argument("--raw", action="store_true")
    args = parser.parse_args()
    if args.action == "tiles":
        result = tiles(atlas(args.root), args.width, args.stride)
    elif args.action == "stations":
        reference = atlas(args.coarse) if args.coarse else None
        rows = stations(args.bounds, args.z, args.spacing, reference, args.canopy)
        with args.out.open("xb") as dest:
            dest.write(terrain.canonical(rows))
        result = dict(stations=len(rows), sha256=terrain.digest(args.out))
    elif args.action == "design":
        result = freeze(args.surveys, args.out, split=args.split, count=args.count,
                        kinds=set(args.kinds), seed=args.seed, mount=args.mount_z, exclusions=args.exclude,
                        horizon=args.horizon, forest_supplement=args.forest_supplement,
                        forest_extra=args.forest_extra)
    elif args.action == "verify":
        result = verify(args.surveys, args.design, args.exclude, args.raw, forest_extra=args.forest_extra)
    else:
        result = fuse(args.root, args.z)
    print(terrain.canonical(result).decode())


if __name__ == "__main__":
    main()
