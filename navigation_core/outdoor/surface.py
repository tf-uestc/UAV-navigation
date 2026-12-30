"""F3: spatially supported three-view surfaces with optional measured LiDAR.

The camera-side tracks come only from F2's full bilateral verification. F3N
is an opt-in fallback with a separately calibrated, native slant-range frame.
"""
from dataclasses import dataclass, replace

import cv2
import numpy as np

from . import parallax as stereo
from .contracts import Estimate, TargetView
from ._ranging_depth import near_depth
from ._ranging_geometry import FRESH_NS, Returns, box_pixels, project, reject


__all__ = ("estimate",)
_SOURCE = "lidar+rgb_parallax"


def _quantile(values, weights, fraction):
    order = np.argsort(values, kind="stable")
    mass = weights[order]
    cdf = (np.cumsum(mass) - .5 * mass) / mass.sum()
    return np.interp(fraction, cdf, values[order])


def _spatial(xy):
    return np.exp(-1.7 * np.sum(xy**2, axis=1))


def _width(z, disparity):
    # Surface thickness and angular measurement error, both in metres.
    return .07 + .028 * z + .15 * z / disparity


@dataclass(frozen=True)
class _Tracks:
    image_grid: np.ndarray
    common: np.ndarray
    uv: np.ndarray
    xy: np.ndarray
    xyz: np.ndarray
    z: np.ndarray
    d: np.ndarray
    error: np.ndarray
    inside: np.ndarray
    weight: np.ndarray
    box_mass: float
    ring_area: int
    continuation: np.ndarray
    color: np.ndarray
    strict: Estimate


def _color(bgr, pixels, offsets):
    """Test separation along the actual inner/outer Lab contrast direction."""
    u, v = pixels.astype(int).T
    lab = cv2.cvtColor(bgr, cv2.COLOR_BGR2LAB)[v, u].astype(float)
    radius = np.max(abs(offsets), axis=1)
    core, ring = radius <= .45, radius >= 1.05
    if min(core.sum(), ring.sum()) >= 6:
        outer = np.median(lab[ring], axis=0)
        axis = np.median(lab[core], axis=0) - outer
        if np.linalg.norm(axis) >= 20.:
            separation = ((lab - outer) @ axis) / (axis @ axis)
            if (np.mean(separation[core] > .5) >= .76 and
                    np.mean(separation[ring] > .5) <= .24):
                return np.clip(2. * separation - 1., -1., 1.)
    return np.zeros(len(pixels))


def _tracks(view, bgr, others):
    """Run the unchanged F2 measurements once, sharing them with both selectors."""
    camera = view.camera
    center, half = box_pixels(view)
    stereo._require(half.min() >= 2., "box_too_small")
    gray = stereo._gray(camera, bgr)
    sides = stereo._layout(camera, others)
    pixels, shape = stereo._sample_grid(camera, center, half)
    offsets = (pixels - center) / half
    roi = np.all((offsets >= -1.) & (offsets < 1.), axis=1)
    window = 7 if half.min() < 12 else 11
    pairs = [stereo._pair(camera, gray, *sides[sign], pixels, sign, window) for sign in (-1, 1)]
    common, xyz, disparity, error = stereo._reconstruct(camera, pixels, *pairs)
    try:
        strict = stereo._foreground(bgr, pixels, shape, offsets, common, xyz, disparity, error)
    except stereo._Abstain as exc:
        strict = reject(str(exc), source="rgb_parallax")
    xy = offsets[common]
    inside = roi[common]
    _, z = camera.project(xyz)
    return _Tracks(pixels.reshape(*shape, 2), common, pixels[common], xy, xyz, z, disparity,
                   error, inside, _spatial(xy) * np.exp(-error), float(_spatial(offsets[roi]).sum()),
                   int(np.count_nonzero(~roi)), stereo._continuation(xy, disparity, inside),
                   _color(bgr, pixels, offsets)[common], strict)


@dataclass(frozen=True)
class _Evidence:
    # A projected laser return may agree with at most one measured RGB track.
    points: Returns
    nearest: np.ndarray
    current: np.ndarray


def _measured(view):
    if not view.scans:
        return None
    points, _ = project(view, history=True)
    if points is None:
        return None
    return points.take(points.inside() & (points.age <= FRESH_NS))


def _evidence(view, points, tracks):
    if points is None or len(points.z) == 0:
        return None
    u, v = np.floor(points.uv).astype(np.int64).T
    pixel = v * view.camera.width + u
    order = np.lexsort((points.uv[:, 1], points.uv[:, 0], points.z, points.age, pixel))
    points = points.take(order[np.r_[True, np.diff(pixel[order]) != 0]])
    current = points.age == view.camera.stamp_ns - view.scans[-1].stamp_ns
    if not np.any(current):
        return None
    grid = tracks.image_grid
    ny, nx = grid.shape[:2]
    lookup = np.full((ny, nx), -1, dtype=int)
    lookup.flat[tracks.common] = np.arange(len(tracks.common))
    step = grid[1, 1] - grid[0, 0]
    cells = np.rint((points.uv - grid[0, 0]) / step).astype(int)
    best = np.full(len(points.z), np.inf)
    index = np.full(len(points.z), -1, dtype=int)
    # Associate by pixel distance *before* comparing depths. A candidate may
    # not skip a closer image correspondence to find a convenient range.
    for dx in (-1, 0, 1):
        for dy in (-1, 0, 1):
            col, row = (cells + [dx, dy]).T
            valid = (col >= 0) & (col < nx) & (row >= 0) & (row < ny)
            k = lookup[row.clip(0, ny-1), col.clip(0, nx-1)]
            dist = np.linalg.norm(tracks.uv[k] - points.uv, axis=1)
            use = valid & (k >= 0) & (dist < best) & (dist <= max(2., 1.5 * max(step)))
            index[use], best[use] = k[use], dist[use]
    z = tracks.z[index]
    consistent = abs(points.z - z) <= _width(z, tracks.d[index])
    index[~consistent] = -1
    return _Evidence(points, index, current)


def _seeds(t, evidence):
    usable = t.inside & (t.d >= 2.25)
    if np.count_nonzero(usable) < 4:
        return
    depths = list(_quantile(t.z[usable], t.weight[usable], [.04, .12, .25, .5, .75, .90]))
    if evidence is not None:
        agrees = evidence.nearest[evidence.current & (evidence.nearest >= 0)]
        if len(agrees):
            depths.extend(_quantile(t.z[agrees], t.weight[agrees], [.10, .5, .90]))
    # A strict F2 detection also proposes its physical layer for re-evaluation.
    if t.strict.surface_enu is not None:
        i = np.argmin(np.linalg.norm(t.xyz - t.strict.surface_enu, axis=1))
        depths.insert(0, t.z[i])
    fb = np.median(t.z * t.d)
    previous = []
    for depth in depths:
        width = _width(depth, fb / depth)
        if any(abs(depth - old) < .4 * width for old in previous):
            continue
        previous.append(depth)
        select = usable & (abs(t.z - depth) <= 1.5 * width)
        if np.count_nonzero(select) < 4:
            continue
        mid = _quantile(t.z[select], t.weight[select], .5)
        rows = np.flatnonzero(usable & (abs(t.z - mid) <= 1.5 * width))
        # Cluster in detector-relative image cells. Two isolated patches at
        # similar depth must not get credit for the empty area between them.
        cell = np.floor((t.xy[rows] + 1.) * 5.).astype(int).clip(0, 9)
        mask = np.zeros((10, 10), np.uint8)
        x, y = cell.T
        mask[y, x] = 1
        n, labels = cv2.connectedComponents(mask, connectivity=8)
        for label in range(1, n):
            component = rows[labels[y, x] == label]
            if len(component) >= 4:
                yield component, int(np.count_nonzero(labels == label))


@dataclass(frozen=True)
class _Patch:
    depth: float
    score: float
    estimate: Estimate


def _laser_hit(t, evidence, rows, median):
    if evidence is None:
        return None
    agree = np.isin(evidence.nearest, rows)
    now = agree & evidence.current
    if np.count_nonzero(agree) < 2 or not np.any(now):
        return None
    p = evidence.points
    # Require two distinct image tracks as well as two distinct laser pixels.
    if len(np.unique(evidence.nearest[agree])) < 2:
        return None
    width = _width(median, np.median(t.d[rows]))
    central = np.linalg.norm(p.xy, axis=1)
    now &= central < .78
    if not np.any(now):
        return None
    cost = central + .38 * abs(p.z - median) / width
    i = np.argmin(np.where(now, cost, np.inf))
    return tuple(map(float, p.xyz[i])), int(agree.sum())


def _assess(t, evidence, rows, cells):
    weight = t.weight[rows]
    xy = t.xy[rows]
    center = np.average(xy, axis=0, weights=weight)
    rel = xy - center
    covariance = (rel.T * weight) @ rel / weight.sum()
    minor, major = np.sqrt(np.maximum(np.linalg.eigvalsh(covariance), 0.))
    radius = np.linalg.norm(xy, axis=1)
    if radius.min() > .65 or np.linalg.norm(center) > .68 or major < .11:
        return None
    mass = weight.sum() / t.box_mass
    share = weight.sum() / t.weight[t.inside].sum()
    median = _quantile(t.z[rows], weight, .5)
    d = _quantile(t.d[rows], weight, .5)
    dispersion = _quantile(abs(t.z[rows] - median), weight, .5) / _width(median, d)
    error = _quantile(t.error[rows], weight, .5)
    if dispersion > .85 or error > min(.50, .095 * d):
        return None
    laser = _laser_hit(t, evidence, rows, median)
    narrow = minor < .075 or cells < 4
    if narrow and (laser is None or major < .16 or cells < 3):
        return None
    if mass < (.003 if laser else .008) or share < (.035 if laser else .08):
        return None

    # Co-planarity reduces independence, but a salient region with real
    # two-sided tracks can be a valid target on a wall or on the ground.
    ring = ~t.inside
    nr = int(ring.sum())
    threshold = .35 + .018 * d
    farther = t.d < d - threshold
    same = abs(t.d - d) < threshold
    near_plane = np.average(t.continuation[rows], weights=weight)
    same_fraction = np.count_nonzero(same & ring) / max(1, nr)
    continuous = near_plane >= .65 or (nr >= 8 and same_fraction >= .70)
    color = _quantile(t.color[rows], weight, .5)
    appearance = color >= .48 and mass >= .035 and not narrow
    exterior = np.count_nonzero(farther & ring) >= max(4, .18 * nr)
    margin = t.inside & (np.max(abs(t.xy), axis=1) > .6)
    interior = np.count_nonzero(farther & margin) >= max(5, .25 * margin.sum())
    localized = (t.ring_area >= 20 and mass >= .12 and nr / t.ring_area < .18 * mass
                 and cells >= 8 and share >= .55)
    distinction = (exterior or interior) and not continuous
    if continuous and not appearance:
        return None
    if not (distinction or appearance or localized or
            (laser and not continuous and same_fraction < .40 and share >= .18)):
        return None
    if color < -.45 or (narrow and not distinction and color <= 0.):
        return None
    # At weak disparity, a colored silhouette alone is insufficient evidence
    # for accepting a distant surface visible behind a close object.
    if d < 3.25 and not (distinction and (laser or (mass >= .12 and cells >= 8))):
        return None

    quality = (.18 * np.exp(-2. * center @ center) + .12 * np.exp(-2. * radius.min()**2)
               + .15 * min(1., mass / .23) + .12 * min(1., share / .68)
               + .12 * min(1., cells / 20.) + .12 * np.exp(-dispersion - error)
               + .08 * distinction + .05 * appearance + .12 * bool(laser))
    quality = float(min(.99, quality))
    if quality < .52:
        return None
    if laser:
        xyz, support = laser
        result = Estimate(xyz, None, "lidar", quality, support, "parallax_verified_lidar")
    else:
        deviation = abs(t.z[rows] - median) / _width(median, d)
        best = rows[np.argmin(radius + .55 * deviation + .25 * t.error[rows])]
        result = Estimate(tuple(map(float, t.xyz[best])), None, "rgb_parallax",
                          quality, len(rows), "weighted_surface")
    return _Patch(median, quality, result)


def _weighted(t, evidence):
    choices = []
    for rows, cells in _seeds(t, evidence):
        candidate = _assess(t, evidence, rows, cells)
        if candidate is not None:
            choices.append(candidate)
    if not choices:
        if t.strict.surface_enu is not None:
            nearest = np.argmin(np.linalg.norm(t.xyz - t.strict.surface_enu, axis=1))
            if t.d[nearest] < 3.25:
                return reject("weak_unsupported_parallax", source=_SOURCE)
        return t.strict
    choices.sort(key=lambda choice: -choice.score)
    winner = choices[0]
    for runner in choices[1:]:
        if abs(runner.depth - winner.depth) <= .20 + .08 * winner.depth:
            continue
        if winner.score - runner.score < .11 or runner.depth < winner.depth:
            return reject("competing_surfaces", source=_SOURCE)
    return winner.estimate


def _check_nearer(view, points, result):
    """Apply even to a strong F1 hit and even when stereo failed completely."""
    if points is None or result.surface_enu is None:
        return result
    z = view.camera.project(result.surface_enu)[1]
    near = ((np.linalg.norm(points.xy, axis=1) < .55) & (points.z < .65 * z)
            & (z - points.z > .60))
    if not np.any(near):
        return result
    # A single very large discrepancy can be a small obstacle seen through a
    # gap in the scan. A moderate conflict needs 2-D support to veto a laser.
    conflicting = result.source != "lidar" or np.any(points.z[near] < .20 * z)
    if not conflicting and near.sum() >= 3:
        _, idx = np.unique(np.floor(points.uv[near]), axis=0, return_index=True)
        if len(idx) >= 3:
            scatter = np.cov(points.xy[near][idx].T, bias=True)
            conflicting = np.linalg.eigvalsh(scatter)[0] > .035**2
    return reject("nearer_measured_return", source=_SOURCE) if conflicting else result


def _fused(view, points, bgr, others):
    reliable = None
    if view.scans:
        from .foreground import estimate as foreground
        laser = foreground(view)
        if laser.surface_enu is not None and laser.confidence >= .55 and laser.support >= 3:
            reliable = laser
    try:
        t = _tracks(view, bgr, others)
    except stereo._Abstain as exc:
        return reliable or reject(str(exc), source=_SOURCE)
    except (cv2.error, np.linalg.LinAlgError):
        return reliable or reject("degenerate_stereo_geometry", source=_SOURCE)
    evidence = _evidence(view, points, t)
    surface = _weighted(t, evidence)
    if surface.surface_enu is None:
        return reliable or surface
    distance = surface.range_m(view.camera)
    if reliable is not None:
        gap = reliable.range_m(view.camera) - distance
        if gap <= .20 + .06 * distance:
            return reliable
        if surface.source != "lidar":
            return reject("farther_lidar_conflict", source=_SOURCE)
    return surface


def _near(view, packet):
    def aligned(a, b):
        def normalized(cam):
            k = cam.K[:2].copy()
            k[:, 2] += .5
            return k / np.array([[cam.width], [cam.height]])
        return (a.name == b.name and (a.width, a.height) == (512, 512)
                and (b.width, b.height) == (256, 256)
                and abs(a.stamp_ns - b.stamp_ns) <= 20_000_000
                and np.allclose(a.origin, b.origin, atol=1.e-6, rtol=0.)
                and np.allclose(a.optical_to_enu, b.optical_to_enu, atol=1.e-6, rtol=0.)
                and np.allclose(normalized(a), normalized(b), atol=1.e-7, rtol=0.))

    if (not isinstance(packet, TargetView) or packet.scans or packet.box != view.box
            or not aligned(view.camera, packet.camera)):
        return reject("unaligned_native_depth", source="near_depth")
    observation = near_depth(packet)
    if observation.surface_enu is None:
        return observation
    center, half = box_pixels(packet)
    x0, y0 = np.ceil(center - .5 * half).astype(int)
    x1, y1 = np.ceil(center + .5 * half).astype(int)
    core = packet.depth_m[y0:y1, x0:x1]
    samples = core[np.isfinite(core) & (core >= .3) & (core <= 3.)]
    # A fronto-parallel plane has varying *slant* range. Reject stuck
    # samples and constant synthetic near patches even against a far border.
    values, counts = np.unique(np.round(samples.astype(float), 5), return_counts=True)
    if len(values) < 5 or counts.max() >= .7 * len(samples):
        return reject("constant_near_depth", source="near_depth")
    return observation


def estimate(view: TargetView, bgr, others, depth_view=None) -> Estimate:
    """F3 without a packet, F3N with a distinct native 256 x 256 depth view."""
    points = _measured(view)
    result = _check_nearer(view, points, _fused(view, points, bgr, others))
    if depth_view is None or result.surface_enu is not None:
        return result
    depth = _near(view, depth_view)
    if depth.surface_enu is not None:
        return _check_nearer(view, points, replace(depth, reason="near_depth_fallback:" + result.reason))
    return reject("surface:" + result.reason + "|near_depth:" + depth.reason,
                  source=_SOURCE + "+near_depth")
