"""F7. Current-scan relief with separately verified, native near-range evidence."""
from dataclasses import dataclass

import cv2
import numpy as np

from . import near_backup
from .contracts import Estimate, TargetView
from ._ranging_geometry import FRESH_NS


__all__ = ("supplement",)


@dataclass(frozen=True)
class _Grid:
    x: np.ndarray
    y: np.ndarray
    z: np.ndarray
    source: np.ndarray
    step: int
    focus: float

    @property
    def inside(self):
        return (self.x >= -1.) & (self.x < 1.) & (self.y >= -1.) & (self.y < 1.)

    @property
    def core(self):
        return np.maximum(abs(self.x), abs(self.y)) < .5


@dataclass(frozen=True)
class _Rays:
    origin: np.ndarray  # in the camera's optical coordinates
    end: np.ndarray
    row: np.ndarray
    stamp: int


def _latest(view, proof):
    if not view.scans:
        proof["laser"] = "no_scan"
        return None
    scan = view.scans[-1]
    proof.update(scan_ns=scan.stamp_ns, camera_origin=view.camera.origin.tolist(),
                 laser_origin=scan.origin.tolist())
    if not 0 <= view.camera.stamp_ns-scan.stamp_ns <= FRESH_NS:
        proof["laser"] = "stale_scan"
        return None
    camera = view.camera
    start = (scan.origin-camera.origin) @ camera.optical_to_enu
    end = (scan.points_enu-camera.origin) @ camera.optical_to_enu
    length = np.linalg.norm(end-start, axis=1)
    # Physical beams outside the camera image can still traverse a visible patch.
    rows = np.flatnonzero((length >= .14999) & (length <= 70.05))
    if not len(rows):
        proof["laser"] = "empty_scan"
        return None
    return _Rays(start, end[rows], rows, scan.stamp_ns)


def _project(points, k):
    with np.errstate(invalid="ignore", divide="ignore"):
        return points[:, :2] / points[:, 2:] * k.diagonal()[:2] + k[:2, 2]


def _first(key, *order):
    idx = np.lexsort(tuple(reversed(order)) + (key,))
    return idx[np.r_[True, np.diff(key[idx]) != 0]]


def _laser_grid(view, rays):
    """Nearest per RGB direction, then one observed depth medoid per angular cell."""
    cam = view.camera
    uv = _project(rays.end, cam.K)
    in_frame = ((rays.end[:, 2] > 0) & (uv >= 0.).all(axis=1)
                & (uv < (cam.width, cam.height)).all(axis=1))
    idx = np.flatnonzero(in_frame)
    if not len(idx):
        return None
    u, v = uv[idx].astype(int).T
    idx = idx[_first(v*cam.width+u, rays.end[idx, 2], uv[idx, 0], uv[idx, 1])]
    # 12 pixels subtend about 2.7 degrees on axis for the 512 sensor. No
    # support is interpolated across empty cells or empty scanning rings.
    step = 12
    shape = ((cam.height+step-1)//step, (cam.width+step-1)//step)
    col, row = (uv[idx]/step).astype(int).T
    cell = row*shape[1]+col
    order = np.lexsort((uv[idx, 1], uv[idx, 0], rays.end[idx, 2], cell))
    _, begin, count = np.unique(cell[order], return_index=True, return_counts=True)
    middle = order[begin+(count-1)//2]
    chosen = idx[middle]
    grid = row[middle], col[middle]
    center, half = _box(view, cam.width, cam.height)
    v, u = np.indices(shape)
    x, y = ((u+.5)*step-center[0])/half[0], ((v+.5)*step-center[1])/half[1]
    # Membership is determined by the actual hit, not the grid centre.
    x[grid], y[grid] = ((uv[chosen]-center)/half).T
    z = np.zeros(shape)
    source = np.full(shape, -1, int)
    z[grid], source[grid] = rays.end[chosen, 2], rays.row[chosen]
    return _Grid(x, y, z, source, step, float(min(cam.K[0, 0], cam.K[1, 1])))


def _box(view, width, height):
    a, b = np.array(view.box).reshape(2, 2)*[width/1000., height/1000.]
    return .5*(a+b), .5*(b-a)


def _native_grid(packet, proof):
    center, half = _box(packet, 256, 256)
    if min(half) < 8.:
        proof["near"] = "small_native_window"
        return None
    u, v = np.meshgrid(np.arange(256), np.arange(256))
    x, y = (u-center[0])/half[0], (v-center[1])/half[1]
    d = packet.depth_m
    # All out-of-band data are erased before any geometric or statistical test.
    s = np.where(np.isfinite(d) & (d >= .30) & (d <= 3.), d, 0.).astype(float)
    k = packet.camera.K
    z = s/np.sqrt(1.+((u-k[0, 2])/k[0, 0])**2+((v-k[1, 2])/k[1, 1])**2)
    return _Grid(x, y, z, s, 1, float(min(k[0, 0], k[1, 1])))


def _components(g):
    """Build only local links. Total surface relief is not limited by one global Z band."""
    valid = g.z > 0.
    ring = valid & ~g.inside & (np.maximum(abs(g.x), abs(g.y)) < 1.5)
    bg = near_backup._ring_plane(g.x, g.y, g.z, ring)
    valid &= ~bg
    h, w = valid.shape
    graph = np.zeros((2*h-1, 2*w-1), np.uint8)
    graph[::2, ::2] = valid
    for a, b, edge in ((np.s_[:-1, :], np.s_[1:, :], graph[1::2, ::2]),
                       (np.s_[:, :-1], np.s_[:, 1:], graph[::2, 1::2])):
        # A slope of 1.8 m per lateral metre, plus the measurement tolerance.
        limit = .018 + (.012 + 1.8*g.step/g.focus)*np.minimum(g.z[a], g.z[b])
        edge[:] = valid[a] & valid[b] & (abs(g.z[a]-g.z[b]) <= limit)
    _, labels = cv2.connectedComponents(graph, connectivity=4)
    return labels[::2, ::2]


def _cliffs(g, patch):
    """Look across a measured step on opposite sides. Empty space never counts."""
    evidence = []
    if g.step == 1:
        residual = abs(g.source-cv2.medianBlur(g.source.astype(np.float32), 3))
    for axis, along, across in ((1, g.x, g.y), (0, g.y, g.x)):
        for sign in (-1, 1):
            # Both the following measured point and a second backing sample
            # must be behind the boundary. No wraparound at an image edge.
            a, b = np.roll(g.z, -sign, axis), np.roll(g.z, -2*sign, axis)
            threshold = g.z+.075+(.035+1.8*g.step/g.focus)*g.z
            bank = (patch & g.inside & (sign*along > .18) & (abs(across) < .95)
                    & (a > threshold) & (b > threshold))
            border = slice(-2, None) if sign > 0 else slice(None, 2)
            if axis:
                bank[:, border] = False
            else:
                bank[border] = False
            distinct = np.unique(np.nonzero(bank)[1-axis])
            qualified = len(distinct) >= (2 if g.step > 1 else 5) and np.ptp(across[bank]) >= .32
            if qualified and g.step == 1:
                # A stuck range outside a valid patch must not manufacture
                # positive background evidence. Check both measured banks.
                for shift in (-sign, -2*sign):
                    d = np.roll(g.source, shift, axis)[bank]
                    noise = np.median(np.roll(residual, shift, axis)[bank])
                    qualified &= (np.ptp(np.percentile(d, [10, 90])) >= max(.004, 6.*noise)
                                  and np.median(abs(d-np.median(d))) >= .0008)
            evidence.append(bool(qualified))
    return evidence


def _surface(g, proof, kind):
    labels = _components(g)
    core = g.core
    counts = np.bincount(labels[core])
    ids = sorted((i for i in np.flatnonzero(counts) if i), key=lambda i: -counts[i])
    minimum = 4 if g.step > 1 else 48
    if not ids or counts[ids[0]] < max(minimum, .34*core.sum()):
        proof[kind] = "weak_core"
        return None
    if len(ids) > 1 and counts[ids[1]] >= max(minimum, .20*counts[ids[0]]):
        proof[kind] = "competing_layers"
        return None
    patch = labels == ids[0]
    inside = patch & g.inside
    spill = int((patch & ~g.inside).sum())
    n = int(inside.sum())
    proof[kind+"_area"] = dict(core=int(counts[ids[0]]), inside=n, spill=spill)
    if n < (12 if g.step > 1 else 100) or spill > .18*n:
        proof[kind] = "unlocalized_surface"
        return None
    xy = np.column_stack((g.x[inside], g.y[inside]))
    if (min(np.ptp(xy, axis=0)) < .58 or
            np.linalg.eigvalsh(np.cov(xy.T, bias=True))[0] < .025):
        proof[kind] = "narrow_support"
        return None
    banks = _cliffs(g, patch)
    proof[kind+"_cliffs"] = banks
    if not ((banks[0] and banks[1]) or (banks[2] and banks[3])):
        proof[kind] = "no_paired_depth_edges"
        if g.step > 1:
            return None
    return inside


def _ambiguous(view, rays, g, median, proof):
    """Before accepting a grid, look for a second layer within its own cells."""
    cam = view.camera
    center, half = _box(view, cam.width, cam.height)
    uv = _project(rays.end, cam.K)
    core = (rays.end[:, 2] > .01) & np.all(abs(uv-center) < .50*half, axis=1)
    idx = np.flatnonzero(core)
    if not len(idx):
        return True
    u, v = uv[idx].astype(int).T
    idx = idx[_first(v*cam.width+u, rays.end[idx, 2], uv[idx, 0], uv[idx, 1])]
    u, v = (uv[idx]/g.step).astype(int).T
    represented = g.z[v, u]
    z = rays.end[idx, 2]
    closer = (z+.08 < .78*represented) | (z+.10 < .60*median)
    if closer.any():
        proof["closer_row"] = int(rays.row[idx][closer][0])
        return True
    # Compare against the *actual* angular offset to the retained sample.
    # Continuous relief can span a cell, but interleaved layers cannot share
    # votes merely because the closer one won a majority of its pixels.
    position = np.column_stack([g.x[v, u], g.y[v, u]])*half+center
    separation = np.linalg.norm(uv[idx]-position, axis=1)
    limit = .045+(.025+1.8*separation/g.focus)*np.minimum(z, represented)
    alternate = abs(z-represented) > limit
    cells = v*g.z.shape[1]+u
    count = np.bincount(cells)
    votes = np.bincount(cells[alternate], minlength=len(count))
    fraction = float(np.mean(votes[count > 0]/count[count > 0]))
    proof.update(core_directions=len(idx), competing_rows=rays.row[idx][alternate].tolist(),
                 competing_share=fraction)
    return alternate.sum() >= 3 and np.count_nonzero(votes) >= 2 and fraction >= .15


def _pure(view, rays, proof):
    g = _laser_grid(view, rays)
    if g is None:
        proof["laser"] = "outside_camera"
        return None
    patch = _surface(g, proof, "laser")
    if patch is None:
        return None
    interior = patch & g.core
    median = np.median(g.z[interior])
    closer = g.core & ~patch & (g.z > 0.) & (g.z < .84*median-.075)
    if closer.any() or interior.sum() < .70*max(1, (g.core & (g.z > 0.)).sum()):
        proof["laser"] = "competing_core"
        return None
    if _ambiguous(view, rays, g, median, proof):
        proof["laser"] = "mixed_cell_depths"
        return None
    row = g.source[interior]
    xyz = view.scans[-1].points_enu[row]
    distance = np.linalg.norm(xyz-view.camera.origin, axis=1)
    radius = np.hypot(g.x[interior], g.y[interior])
    cost = radius + .14*abs(distance-np.median(distance))/(.10+.07*median)
    winner = int(cost.argmin())
    if radius[winner] > .45:
        proof["laser"] = "unsupported_interior"
        return None
    proof.update(laser="accepted", modality="laser", selected_row=int(row[winner]),
                 supporting_rows=g.source[patch].tolist(), grid_step_px=g.step,
                 supporting_cells=np.argwhere(patch)[:, ::-1].tolist())
    return Estimate(tuple(map(float, xyz[winner])), None, "lidar", .68, int(patch.sum()),
                    "relief_laser")


def _interior(g, patch, proof):
    eroded = cv2.erode(patch.astype(np.uint8), np.ones((3, 3), np.uint8),
                       borderType=cv2.BORDER_CONSTANT, borderValue=0).astype(bool)
    median = cv2.medianBlur(g.source.astype(np.float32), 3)
    error = abs(median-g.source)
    inner = eroded & (error <= .015+.012*g.source)
    if (inner & g.core).sum() < 32 or inner.sum() < .50*patch.sum():
        proof["near"] = "fragmented_interior"
        return None
    d = g.source[inner]
    noise = np.median(error[inner])
    if (np.ptp(np.percentile(d, [10, 90])) < max(.008, 6.*noise)
            or np.median(abs(d-np.median(d))) < .0015 or noise > .012):
        proof["near"] = "constant_or_noisy_depth"
        return None
    edge = g.source[patch & ~eroded]
    if len(edge) and np.mean((edge < .32) | (edge > 2.96)) >= .50:
        proof["near"] = "depth_limit_contour"
        return None
    # A sloped plane also changes slant range. It cannot, by itself, justify
    # a foreground if its apparent silhouette is made only of missing data.
    z = g.z[inner]
    a = np.column_stack([g.x[inner], g.y[inner], np.ones_like(z)])
    fit = np.linalg.lstsq(a, 1./z, rcond=None)[0]
    residual = abs(z*(a @ fit)-1.)*z
    proof["nonplanar"] = bool(np.median(residual) > .012+.004*np.median(z)
                              and np.percentile(residual, 85) > .040+.01*np.median(z))
    proof["native_support"] = int(inner.sum())
    return inner


def _pixel(uv):
    return np.floor(np.clip(uv, 0., 255.)+.5).astype(int).T


def _crossings(rays, k, g, inner):
    """Locate a witnessed crossing on the actual laser segment, even for off-image endpoints.

    Project the segment between two optical-Z slabs. In the projected line
    parameter, inverse Z is affine. Require adjacent interior samples on
    opposite sides of the measured surface. No gap filling or ray extension.
    """
    lo = max(.04, g.z[inner].min()-.04)
    hi = g.z[inner].max()+.04
    start = rays.origin
    end = rays.end
    rows = np.flatnonzero((end[:, 2] > lo+.09) & (end[:, 2] > start[2]))
    if not len(rows) or start[2] >= lo:
        return np.empty((0, 3), int)
    delta = end[rows]-start
    slope = delta[:, :2]/delta[:, 2:]
    offset = start[:2]-slope*start[2]
    stop = np.minimum(hi, end[rows, 2])
    first = k[:2, 2]+k.diagonal()[:2]*(slope+offset/lo)
    last = k[:2, 2]+k.diagonal()[:2]*(slope+offset/stop[:, None])
    # Trim the projected path to the measured interior's bounding rectangle.
    y, x = np.nonzero(inner)
    left = np.array([x.min(), y.min()])-.5
    right = np.array([x.max(), y.max()])+.5
    step = last-first
    const = abs(step) < 1.e-9
    denom = np.where(const, 1., step)
    a, b = (left-first)/denom, (right-first)/denom
    enter = np.maximum(0., np.max(np.where(const, 0., np.minimum(a, b)), axis=1))
    leave = np.minimum(1., np.min(np.where(const, 1., np.maximum(a, b)), axis=1))
    outside = (const & ((first < left) | (first >= right))).any(axis=1)
    active = np.flatnonzero(~outside & (leave > enter))
    events = []
    for i in range(0, len(active), 256):
        q = active[i:i+256]
        span = np.max(np.abs(step[q])*(leave[q]-enter[q])[:, None])
        t = enter[q, None]+(leave[q]-enter[q])[:, None]*np.linspace(0., 1., int(np.ceil(1.5*span))+2)
        uv = first[q, None, :]+step[q, None, :]*t[..., None]
        u, v = _pixel(uv.reshape(-1, 2)).reshape(2, *t.shape)
        seen = inner[v, u]
        distance = g.z[v, u]
        z = 1./((1.-t)/lo+t/stop[q, None])
        passed = ((seen[:, 1:] & seen[:, :-1]) & (z[:, :-1] <= distance[:, :-1])
                  & (z[:, 1:] >= distance[:, 1:])
                  & (end[rows[q], 2, None] > distance[:, 1:]*1.035+.10))
        local = np.flatnonzero(passed.any(axis=1))
        if len(local):
            pos = passed[local].argmax(axis=1)+1
            events.append(np.column_stack([rows[q[local]], u[local, pos], v[local, pos]]))
    return np.concatenate(events) if events else np.empty((0, 3), int)


def _votes(rays, k, g, inner):
    """Rows are indexed into the actual scan. Never count occlusion as agreement."""
    crossed = _crossings(rays, k, g, inner)
    uv = _project(rays.end, k)
    inside = ((rays.end[:, 2] > 0.) & (uv >= -.5).all(axis=1) & (uv < 255.5).all(axis=1))
    idx = np.flatnonzero(inside)
    u, v = _pixel(uv[idx])
    if len(idx):
        keep = _first(v*256+u, rays.end[idx, 2], uv[idx, 0], uv[idx, 1])
        keep = keep[inner[v[keep], u[keep]]]
        idx, u, v = idx[keep], u[keep], v[keep]
    z = g.z[v, u]
    dz = rays.end[idx, 2]-z
    slant = np.linalg.norm(rays.end[idx], axis=1)
    agreement = ((abs(dz) <= .038+.015*z) & (slant >= .30) & (slant <= 3.))
    closer = dz < -.10-.035*z
    direct = np.column_stack([idx, u, v])
    opposite = np.concatenate([crossed, direct[closer]])
    passed = np.isin(idx, crossed[:, 0])
    matched = direct[agreement & ~passed]
    core_visible = int((g.core[v, u] & ~(dz > .10+.035*z)).sum())
    bypass = int(((dz > .10+.035*z) & ~passed).sum())
    return matched, opposite, core_visible, bypass, len(crossed)


def _cells(events, rays, g):
    target = np.full((8, 8), -1, int)
    if not len(events):
        return target
    idx, u, v = events.T
    col = np.floor((g.x[v, u]+1.)*4.).astype(int).clip(0, 7)
    row = np.floor((g.y[v, u]+1.)*4.).astype(int).clip(0, 7)
    error = abs(rays.end[idx, 2]-g.z[v, u])
    keep = _first(row*8+col, error, v, u, rays.end[idx, 0], rays.end[idx, 1])
    target[row[keep], col[keep]] = keep
    return target


def _record(events, rays, cells):
    y, x = np.nonzero(cells >= 0)
    idx, u, v = events[cells[y, x]].T
    return np.column_stack([x, y, rays.row[idx], u, v]).tolist()


def _consensus(g, rays, packet, inner, proof):
    """Separate discontinuity conflicts from votes in genuinely common sight lines."""
    if rays.origin[2] >= g.z[inner].min()-.04:
        proof["near"] = "unsupported_laser_origin"
        return None
    matches, opposed, visible, bypass, crossed = _votes(rays, packet.camera.K, g, inner)
    votes = _cells(matches, rays, g)
    veto = _cells(opposed, rays, g)
    proof.update(agree=_record(matches, rays, votes), oppose=_record(opposed, rays, veto),
                 crossed=crossed, unverified_far=bypass, core_observed=visible)
    bad = veto >= 0
    if (bad[2:6, 2:6].any() or bad.sum() > min(6., .25*(votes >= 0).sum())):
        proof["near"] = "laser_conflict"
        return None
    if not bad.any() and not visible and not len(matches):
        return np.empty((0, 3), int)
    # One contradictory cell and its neighbours cannot provide a vote.
    clear = (votes >= 0) & (cv2.dilate(bad.astype(np.uint8), np.ones((3, 3), np.uint8)) == 0)
    _, labels = cv2.connectedComponents(clear.astype(np.uint8), connectivity=4)
    counts = np.bincount(labels.ravel())[1:]
    if not len(counts):
        proof["near"] = "no_independent_laser_support"
        return None
    good = labels == (1+counts.argmax())
    row, col = np.nonzero(good)
    if (good.sum() < 6 or good[2:6, 2:6].sum() < 3 or min(np.ptp(col), np.ptp(row)) < 2
            or good.sum() < .65*clear.sum()):
        proof["near"] = "sparse_laser_overlap"
        return None
    return matches[votes[good]]


def _near_hit(view, packet, rays, proof):
    if not near_backup._aligned(view, packet) or packet.depth_m is None:
        proof["near"] = "missing_or_misaligned"
        return None
    proof["depth_ns"] = packet.camera.stamp_ns
    g = _native_grid(packet, proof)
    if g is None:
        return None
    patch = _surface(g, proof, "near")
    if patch is None:
        return None
    inner = _interior(g, patch, proof)
    if inner is None:
        return None
    has_edges = proof.get("near") != "no_paired_depth_edges"
    if rays is not None and abs(packet.camera.stamp_ns-rays.stamp) > FRESH_NS:
        proof["near"] = "stale_overlap"
        return None
    if rays is None and view.scans:
        proof["near"] = "unusable_scan"
        return None
    matches = (_consensus(g, rays, packet, inner, proof) if rays is not None
               else np.empty((0, 3), int))
    if matches is None:
        return None
    if len(matches):
        # Without two observed depth steps, require broad non-planar support
        # and a complete unclipped footprint confirmed across both sensors.
        edge = np.any(patch[[0, -1]]) or np.any(patch[:, [0, -1]])
        if not has_edges and (not proof["nonplanar"] or len(matches) < 10 or edge):
            proof["near"] = "unverified_footprint"
            return None
        indices, u, v = matches.T
        distance = np.linalg.norm(rays.end[indices], axis=1)
        rows = rays.row[indices]
        proof["supporting_rows"] = rows.tolist()
    else:
        # No permission to turn missing rays or a blank patch into an object.
        if not (has_edges and proof["nonplanar"] and (inner & g.core).sum() >= .55*g.core.sum()):
            proof["near"] = "unsupported_depth_only"
            return None
        v, u = np.nonzero(inner & g.core)
        distance = g.source[v, u]
    radius = np.hypot(g.x[v, u], g.y[v, u])
    central = radius < .55
    if not central.any():
        proof["near"] = "missing_central_measurement"
        return None
    med = np.median(distance[central])
    cost = radius+.10*abs(distance-med)/(.06+.04*med)
    i = int(cost.argmin())
    if radius[i] > .45:
        proof["near"] = "peripheral_measurement"
        return None
    pixel = [int(u[i]), int(v[i])]
    proof.update(near="accepted", native_pixel=pixel, slant_m=float(g.source[v[i], u[i]]))
    if len(matches):
        proof.update(modality="laser_verified_near", selected_row=int(rows[i]))
        point = view.scans[-1].points_enu[rows[i]]
        return Estimate(tuple(map(float, point)), None, "lidar", .58, len(matches), "relief_verified_laser")
    proof["modality"] = "near_depth"
    point = packet.camera.origin+packet.camera.rays(pixel)*distance[i]
    return Estimate(tuple(map(float, point)), None, "near_depth", .45, len(distance), "relief_near_depth")


def supplement(baseline: Estimate, view: TargetView, depth_view=None, *, evidence=None) -> Estimate:
    """Preserve an existing F4 estimate. On any failure keep its original abstention too."""
    proof = {} if evidence is None else evidence
    proof.clear()
    proof["modality"] = "F4" if baseline.surface_enu is not None else "abstain"
    if baseline.surface_enu is not None:
        return baseline
    rays = _latest(view, proof)
    result = _pure(view, rays, proof) if rays is not None else None
    if result is None:
        result = _near_hit(view, depth_view, rays, proof)
    if result is not None:
        proof["endpoint_enu"] = list(result.surface_enu)
        return result
    return baseline
