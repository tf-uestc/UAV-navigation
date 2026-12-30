"""Design CabinLake fixed routes offline, isolated from observation, planning and control."""
import argparse
from collections import Counter
from hashlib import sha256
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
    return dict(floor_z=float(floor), agl_m=float(z-floor), slope=slope, p95_m=p95,
                laser_cells=agree, down_fraction=float(observed.sum()/disk.sum()))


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
    args = parser.parse_args()
    if args.action == "tiles":
        result = tiles(atlas(args.root), args.width, args.stride)
    elif args.action == "stations":
        reference = atlas(args.coarse) if args.coarse else None
        rows = stations(args.bounds, args.z, args.spacing, reference, args.canopy)
        with args.out.open("xb") as dest:
            dest.write(terrain.canonical(rows))
        result = dict(stations=len(rows), sha256=terrain.digest(args.out))
    else:
        result = fuse(args.root, args.z)
    print(terrain.canonical(result).decode())


if __name__ == "__main__":
    main()
