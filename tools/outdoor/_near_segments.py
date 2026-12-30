"""Offline geometry diagnostic only. Operate in one native depth-camera frame."""
from dataclasses import dataclass, replace

import cv2
import numpy as np


# These are diagnostic strata. A missing observation is never a vote.
SURFACES = ("no_native", "range_margin", "image_or_hole", "measured_edge",
            "weak_slant", "plane", "relief")
NONE, LIMIT, HOLE, EDGE, WEAK, PLANE, RELIEF = range(len(SURFACES))
WIDTH = 256


@dataclass(frozen=True)
class Surface:
    k: np.ndarray
    slant: np.ndarray
    z: np.ndarray
    kind: np.ndarray
    normal: np.ndarray
    cells: np.ndarray
    faces: np.ndarray
    bounds: tuple


def _plane(z, k):
    """Local 5-by-5 inverse-Z least squares and unit optical surface normal."""
    inv = np.divide(1., z, out=np.zeros_like(z), where=z > 0.)
    gradient = np.tile(np.arange(-2., 3.), (5, 1))/50.
    ax = cv2.filter2D(inv, -1, gradient)
    ay = cv2.filter2D(inv, -1, gradient.T)
    mean = cv2.blur(inv, (5, 5))
    # dx and dy are orthogonal with mean square 2 over this window.
    var = cv2.blur(inv*inv, (5, 5))-mean*mean-2.*(ax*ax+ay*ay)
    residual = np.sqrt(np.maximum(var, 0.))*z*z
    v, u = np.indices(z.shape)
    normal = np.stack((ax*k[0, 0], ay*k[1, 1], mean-ax*(u-k[0, 2])-ay*(v-k[1, 2])), axis=-1)
    length = np.linalg.norm(normal, axis=2)
    return residual, normal/np.maximum(length, 1.e-12)[..., None]


def _classify(slant, z, k):
    valid = slant > 0.
    # Require a complete local patch before fitting a visible plane.
    local = np.ones((5, 5), np.uint8)
    full = cv2.erode(valid.astype(np.uint8), local, borderType=cv2.BORDER_CONSTANT,
                     borderValue=0) > 0
    margin = valid & ((slant <= .315) | (slant >= 2.97))
    close = cv2.dilate(margin.astype(np.uint8), local) > 0
    edge = np.zeros_like(valid)
    for axis in (0, 1):
        a = np.swapaxes(z, axis, 0)
        jump = ((a[1:] > 0.) & (a[:-1] > 0.) &
                (abs(a[1:]-a[:-1]) > .025+.030*np.minimum(a[1:], a[:-1])))
        e = np.swapaxes(edge, axis, 0)
        e[:-1] |= jump
        e[1:] |= jump
    boundary = cv2.dilate(edge.astype(np.uint8), local) > 0
    residual, normal = _plane(z, k)
    kind = np.where(residual <= .002+.001*z, PLANE, RELIEF).astype(np.uint8)
    # A globally stuck or jittered radius contains no surface evidence.
    r = slant[valid]
    if len(r) < 12 or np.ptp(np.percentile(r, (10., 90.))) < .004:
        kind.fill(WEAK)
    kind[~full] = HOLE
    kind[boundary] = EDGE
    kind[close] = LIMIT
    kind[~valid] = NONE
    return kind, normal


def surface(camera, depth):
    """Discard distant values, then back-project the measured slant of each real pixel."""
    if (camera.height, camera.width) != (256, 256) or depth.shape != (256, 256):
        raise ValueError("expected the native array")
    valid = np.isfinite(depth) & (depth >= .30) & (depth <= 3.)
    slant = np.where(valid, depth, 0.).astype(float)
    v, u = np.indices(depth.shape)
    rays = camera.rays(np.stack([u, v], axis=-1)) @ camera.optical_to_enu
    points = rays*slant[..., None]
    z = points[..., 2]
    kind, normal = _classify(slant, z, camera.K)
    # A quad with any missing, disconnected or widely separated pair cannot
    # support even one triangle. Never bridge a gap at a diagonal.
    a, b, c, d = points[:-1, :-1], points[:-1, 1:], points[1:, :-1], points[1:, 1:]
    lo = np.minimum.reduce([p[..., 2] for p in (a, b, c, d)])
    hi = np.maximum.reduce([p[..., 2] for p in (a, b, c, d)])
    cells = (lo > 0.) & (hi-lo <= .025+.03*lo)
    # Store the two planes as n.X = 1. Both triangles use the measured
    # top-left to bottom-right diagonal. No plane is used across cells.
    n = np.stack([np.cross(b-a, d-a), np.cross(d-a, c-a)], axis=2)
    h = np.einsum("ijak,ijk->ija", n, a)
    cells &= (abs(h) > 1.e-14).all(axis=2)
    # Even when every four-neighbour edge is modest, the diagonal may
    # be unresolved. No direct witness is admitted beside a broken cell.
    intact = cells[:-1, :-1] & cells[:-1, 1:] & cells[1:, :-1] & cells[1:, 1:]
    centre = kind[1:-1, 1:-1]
    centre[(centre >= PLANE) & ~intact] = EDGE
    faces = np.divide(n, h[..., None], out=np.zeros_like(n), where=cells[..., None, None])
    bounds = ()
    if cells.any():
        y, x = np.nonzero(cells)
        bounds = (int(x.min()), int(x.max())+1, int(y.min()), int(y.max())+1,
                  float(lo[cells].min()), float(hi[cells].max()))
    return Surface(camera.K, slant, z, kind, normal, cells, faces, bounds)


def project(xyz, k):
    with np.errstate(invalid="ignore", divide="ignore"):
        return xyz[..., :2]/xyz[..., 2:]*k.diagonal()[:2]+k[:2, 2]


def _clip(s, origin, delta):
    """Restrict actual finite segments to the frustum with observable near depth."""
    x0, x1, y0, y1, lo, hi = s.bounds
    cx, cy = s.k[:2, 2]
    fx, fy = s.k.diagonal()[:2]
    # A constant-Z surface still needs a non-empty interval.
    planes = ((0., 0., 1., -lo+1.e-6), (0., 0., -1., hi+1.e-6),
              (fx, 0., cx-x0, 0.), (-fx, 0., x1-cx, 0.),
              (0., fy, cy-y0, 0.), (0., -fy, y1-cy, 0.))
    enter = np.zeros(len(delta))
    leave = np.ones(len(delta))
    for *axis, bias in planes:
        start = float(np.dot(origin, axis)+bias)
        slope = np.einsum("ij,j->i", delta, axis)
        intercept = np.divide(-start, slope, out=np.zeros_like(slope), where=abs(slope) > 1.e-14)
        enter = np.where(slope > 1.e-14, np.maximum(enter, intercept), enter)
        leave = np.where(slope < -1.e-14, np.minimum(leave, intercept), leave)
        if start < 0.:
            leave[abs(slope) <= 1.e-14] = -1.
    rows = np.flatnonzero(leave > enter)
    a = project(origin+delta[rows]*enter[rows, None], s.k)
    b = project(origin+delta[rows]*leave[rows, None], s.k)
    return rows, a, b


def _traverse(first, last):
    """One cell per open interval in a clipped projected segment.

    Projective interpolation is used only for enumerating candidate cells.
    Solve for the actual intersection parameter later in optical 3-space.
    """
    d = last-first
    cuts = [np.zeros((len(d), 1)), np.ones((len(d), 1))]
    for axis in (0, 1):
        f, step = first[:, axis, None], d[:, axis, None]
        next_grid = np.where(step > 0., np.floor(f)+1., np.ceil(f)-1.)
        crossings = next_grid+np.sign(step)*np.arange(int(np.ceil(abs(step).max()))+1)
        t = np.divide(crossings-f, step, out=np.ones_like(crossings), where=abs(step) > 1.e-12)
        cuts.append(np.where((t > 0.) & (t < 1.), t, 1.))
    cuts = np.sort(np.concatenate(cuts, axis=1), axis=1)
    m, j = np.nonzero(np.diff(cuts, axis=1) > 1.e-12)
    mid = .5*(cuts[m, j]+cuts[m, j+1])
    x, y = np.floor(first[m]+d[m]*mid[:, None]).astype(int).clip(0, 254).T
    return m, x, y


@dataclass(frozen=True)
class Hits:
    t: np.ndarray          # fraction of the real finite beam, +inf when unobserved
    pixel: np.ndarray      # UV on nearest real near-depth triangle
    incidence: np.ndarray  # minimum signed incidence in the camera-facing half-space
    tested_cells: int


def intersect(s, origin, end):
    """Nearest intersection per first beam. Include endpoints outside the image."""
    t = np.full(len(end), np.inf)
    incidence = np.zeros(len(end))
    pixels = np.full((len(end), 2), np.nan)
    tested = 0
    if not s.bounds or not len(end):
        return Hits(t, pixels, incidence, tested)
    direction = end-origin
    rows, first, last = _clip(s, origin, direction)
    for lo in range(0, len(rows), 128):
        sl = slice(lo, lo+128)
        local, x, y = _traverse(first[sl], last[sl])
        tested += len(local)
        ok = s.cells[y, x]
        if not ok.any():
            continue
        x, y, index = x[ok], y[ok], rows[sl][local[ok]]
        n = s.faces[y, x]
        denom = np.einsum("ijk,ik->ij", n, direction[index])
        alpha = np.divide(1.-n @ origin, denom, out=np.full_like(denom, np.inf),
                          where=abs(denom) > 1.e-12)
        a, side = np.nonzero((alpha >= 0.) & (alpha <= 1.+1.e-10))
        parameter = np.minimum(1., alpha[a, side])
        ids = index[a]
        point = origin+parameter[:, None]*direction[ids]
        uv = project(point, s.k)
        du, dv = (uv-np.column_stack((x[a], y[a]))).T
        valid = ((du >= -1.e-7) & (dv >= -1.e-7) & (du <= 1.+1.e-7) & (dv <= 1.+1.e-7)
                 & np.where(side == 0, dv <= du+1.e-7, du <= dv+1.e-7))
        if not valid.any():
            continue
        ids, parameter, uv = ids[valid], parameter[valid], uv[valid]
        normals = n[a[valid], side[valid]]
        order = np.lexsort((parameter, ids))
        keep = order[np.r_[True, np.diff(ids[order]) != 0]]
        parent = ids[keep]
        t[parent] = parameter[keep]
        pixels[parent] = uv[keep]
        normal = normals[keep]/np.linalg.norm(normals[keep], axis=1)[:, None]
        beam = direction[parent]/np.linalg.norm(direction[parent], axis=1)[:, None]
        eye = point[valid][keep]
        eye = eye/np.linalg.norm(eye, axis=1)[:, None]
        # n.X=1 fixes the orientation without a normal sign ambiguity.
        # A beam leaving the hidden side is not a common view.
        incidence[parent] = np.minimum(np.einsum("ij,ij->i", normal, beam),
                                       np.einsum("ij,ij->i", normal, eye))
    return Hits(t, pixels, incidence, tested)


@dataclass(frozen=True)
class Sweep:
    row: np.ndarray
    origin: np.ndarray
    end: np.ndarray
    pixels: np.ndarray
    nearest: np.ndarray
    valid_raw: np.ndarray
    hits: Hits
    zones: np.ndarray
    kind: np.ndarray
    comparison: np.ndarray
    dz: np.ndarray
    dr: np.ndarray
    perpendicular: np.ndarray
    segment_class: np.ndarray
    hit_zone: np.ndarray
    hit_kind: np.ndarray
    age_ms: float
    aligned: bool


REGIONS = ("core", "inner", "collar", "exterior", "unboxed")
COMPARISONS = ("unknown_patch", "timing", "grazing", "uncertain", "same_surface",
               "laser_before", "far_unverified", "crossed", "intervening_unknown", "opposite_face")
SEGMENTS = ("no_measured_hit", "timing", "uncertain_patch", "grazing",
            "uncertain_distance", "touch", "through", "opposite_face")


def region(box, xy):
    if box is None:
        return np.full(len(xy), 4, np.int8)
    lo, hi = np.asarray(box).reshape(2, 2)*.256
    coords = (2.*xy-lo-hi)/(hi-lo)
    result = np.full(len(xy), 3, np.int8)
    for index, radius in ((2, 1.45), (1, 1.), (0, .5)):
        result[np.all((coords >= -radius) & (coords < radius), axis=1)] = index
    return result


def _first(camera, scan):
    origin = (scan.origin-camera.origin) @ camera.optical_to_enu
    end = (scan.points_enu-camera.origin) @ camera.optical_to_enu
    points = end-origin
    length = np.linalg.norm(points, axis=1)
    valid = (length >= .14999) & (length <= 70.05)
    rows = np.flatnonzero(valid)
    if len(rows):
        keys = np.rint(points[rows]/length[rows, None]*2048.).astype(int)
        order = np.lexsort((rows, length[rows], *keys.T))
        first = np.r_[True, np.any(np.diff(keys[order], axis=0), axis=1)]
        rows = rows[order[first]]
    return rows, origin, end[rows], valid


def _nearest(end, k):
    xy = project(end, k)
    inside = (end[:, 2] > .01) & (xy >= -.5).all(axis=1) & (xy < 255.5).all(axis=1)
    pixels = np.zeros((len(end), 2), int)
    pixels[inside] = np.floor(xy[inside]+.5).astype(int)
    ids = np.flatnonzero(inside)
    if not len(ids):
        return pixels, inside
    u, v = pixels[ids].T
    keys = u+WIDTH*v
    order = np.lexsort((xy[ids, 1], xy[ids, 0], end[ids, 2], keys))
    keep = ids[order[np.r_[True, np.diff(keys[order]) != 0]]]
    nearest = np.zeros(len(end), bool)
    nearest[keep] = True
    return pixels, nearest


def _margin(z, k):
    # The stationarity gates and half a native pixel bound an ambiguous
    # band. This is a diagnostic exclusion and does not change F4N.
    return .012+(.002+.5/min(k[0, 0], k[1, 1]))*z


def observe(s, camera, photo_ns, scan, box, *, history=False):
    rows, origin, end, valid = _first(camera, scan)
    pixels, nearest = _nearest(end, s.k)
    age = camera.stamp_ns-scan.stamp_ns
    rgb_age = photo_ns-scan.stamp_ns
    limit = 1_000_000_000 if history else 200_000_000
    aligned = (0 <= age <= limit and 0 <= rgb_age <= limit
               and abs(camera.stamp_ns-photo_ns) <= 20_000_000)
    hits = intersect(s, origin, end)
    n = len(rows)
    hit_zone = np.full(n, -1, np.int8)
    hit_kind = np.zeros(n, np.int8)
    path = np.zeros(n, np.int8)
    seen = np.flatnonzero(np.isfinite(hits.t))
    if len(seen):
        uv = np.floor(hits.pixel[seen]+.5).astype(int)
        hit_zone[seen] = region(box, uv)
        hit_kind[seen] = s.kind[uv[:, 1], uv[:, 0]]
        z = origin[2]+hits.t[seen]*(end[seen, 2]-origin[2])
        delta = end[seen, 2]-z
        guard = _margin(z, s.k)
        gap = (1.-hits.t[seen])*np.linalg.norm(end[seen]-origin, axis=1)
        crossed = (delta > .10+.035*z+guard) & (gap > .10+.035*z+guard)
        touch = gap < .038+.015*z-guard
        label = np.where(crossed, 6, np.where(touch, 5, 4))
        label[hits.incidence[seen] < .25] = 3
        label[hits.incidence[seen] <= -.25] = 7
        label[hit_kind[seen] < PLANE] = 2
        path[seen] = label if aligned else 1

    zones = region(box, pixels)
    kind = np.zeros(n, np.int8)
    comparison = np.zeros(n, np.int8)
    dz, dr, dn = [np.full(n, np.nan) for _ in range(3)]
    ids = np.flatnonzero(nearest)
    if len(ids):
        u, v = pixels[ids].T
        kind[ids] = s.kind[v, u]
        z, slant = s.z[v, u], s.slant[v, u]
        direction = np.column_stack(((u-s.k[0, 2])/s.k[0, 0], (v-s.k[1, 2])/s.k[1, 1],
                                     np.ones(len(u))))
        native = direction*z[:, None]
        norm = s.normal[v, u]
        eye = end[ids]/np.linalg.norm(end[ids], axis=1)[:, None]
        laser = end[ids]-origin
        laser /= np.linalg.norm(laser, axis=1)[:, None]
        dot = np.minimum(np.sum(eye*norm, axis=1), np.sum(laser*norm, axis=1))
        dz[ids] = end[ids, 2]-z
        dr[ids] = np.linalg.norm(end[ids], axis=1)-slant
        dn[ids] = np.sum((end[ids]-native)*norm, axis=1)
        guard = _margin(z, s.k)
        band = .10+.035*z+guard
        same = (abs(dz[ids]) <= .038+.015*z-guard) & (abs(dr[ids]) <= .055+.028*slant-guard)
        status = np.full(len(ids), 3, np.int8)
        status[same] = 4
        status[dz[ids] < -band] = 5
        status[dz[ids] > band] = 6
        status[path[ids] == 4] = 3
        status[np.isin(path[ids], (2, 3))] = 8
        status[path[ids] == 6] = 7
        status[dot < .25] = 2
        status[(dot <= -.25) | (path[ids] == 7)] = 9
        status[kind[ids] < PLANE] = 0
        comparison[ids] = status if aligned else 1
    return Sweep(rows, origin, end, pixels, nearest, valid, hits, zones, kind, comparison, dz, dr, dn,
                 path, hit_zone, hit_kind, age/1.e6, aligned)


def cannot_reach(s, observation, members, projected_rows):
    """Conservative non-overlap certificate for a measured component only.

    Crossing its bounding slab is inconclusive. Missing pixels do not
    count as empty free space. Degenerate components are inconclusive.
    """
    y, x = np.nonzero(members)
    gaps = np.zeros(len(projected_rows), bool)
    if len(x) < 3 or not len(projected_rows):
        return gaps
    z = s.z[y, x]
    pad = float(_margin(z.max(), s.k))
    rect = (int(x.min())-2, int(x.max())+2, int(y.min())-2, int(y.max())+2,
            max(.02, float(z.min())-pad), float(z.max())+pad)
    o = observation.origin
    entry = _clip(replace(s, bounds=rect), o, observation.end[projected_rows]-o)[0]
    gaps[:] = True
    gaps[entry] = False
    return gaps
