"""F1: scene-supported LiDAR foreground selection from a detector rectangle."""
from dataclasses import dataclass, replace
from itertools import product

import numpy as np

from .contracts import Estimate, TargetView
from ._ranging_geometry import Returns, box_pixels, hit, project, reject


__all__ = ("estimate",)
_NEIGHBORS = tuple(product((-1, 0, 1), repeat=3))


def _directions(view):
    """Use a wider collar for tiny boxes. No depth packet enters the projection."""
    cam = view.camera
    center, half = box_pixels(view)
    size = np.array([cam.width, cam.height])
    outer = half + np.maximum(.8 * half, 16. * size / 512.)
    roi = np.clip(np.array([center - outer, center + outer]) / size, 0., 1.)
    expanded = TargetView(cam, tuple((roi * 1000.).ravel()), view.scans)
    points, reason = project(expanded, history=True)
    if points is None:
        return None, reason
    points = points.take(np.all(np.abs(points.uv - center) < outer, axis=1))
    if not len(points.z):
        return None, "empty_box"
    # Most recent scan first, nearest return within a scan. Repetition at a
    # pixel, even across scans, does not manufacture independent directions.
    u, v = np.floor(points.uv).astype(np.int64).T
    pixel = v * cam.width + u
    order = np.lexsort((points.uv[:, 1], points.uv[:, 0], points.z, points.age, pixel))
    first = np.r_[True, np.diff(pixel[order]) != 0]
    points = points.take(order[first])
    return replace(points, xy=(points.uv - center) / half), ""


def _side(xy):
    """Dominant left/right/top/bottom sector in box coordinates."""
    axis = np.abs(xy).argmax(axis=1)
    return 2 * axis + (xy[np.arange(len(xy)), axis] >= 0.)


def _design(points):
    # For a perspective view of a plane, 1/Z = a*x + b*y + c. Multiplying
    # through by Z makes the fitting error relative to the observed depth.
    return np.column_stack((points.xy, np.ones(len(points.z)))) * points.z[:, None]


def _planes(ring):
    """Fit several dominant external surfaces without using any in-box point."""
    matrix = _design(ring)
    tolerance = .018 + .07 / ring.z
    remaining = np.arange(len(ring.z))
    minimum = max(6, min(32, int(np.ceil(.08 * len(remaining)))))
    # Rows are sorted by pixel. Fixed proposals make the result independent of
    # scan row order and avoid a quadratic search over the entire collar.
    rng = np.random.default_rng(0)
    planes = []
    for _ in range(4):
        if len(remaining) < minimum:
            break
        sample = remaining[np.linspace(0, len(remaining) - 1, min(len(remaining), 512), dtype=int)]
        triples = matrix[rng.choice(sample, size=(128, 3))]
        triples = triples[np.abs(np.linalg.det(triples)) > 1.e-6]
        if len(triples) == 0:
            break
        proposals = np.linalg.solve(triples, np.ones((len(triples), 3, 1)))[:, :, 0]
        error = np.abs(matrix[sample] @ proposals.T - 1.) / tolerance[sample, None]
        plane = proposals[np.argmin(np.minimum(error, 1.).sum(axis=0))]
        for _ in range(2):
            mask = np.abs(matrix[remaining] @ plane - 1.) <= tolerance[remaining]
            selected = remaining[mask]
            if len(selected) < minimum:
                break
            plane = np.linalg.lstsq(matrix[selected], np.ones(len(selected)), rcond=None)[0]
        if len(selected) < minimum:
            break
        xy = ring.xy[selected]
        if len(np.unique(_side(xy))) >= 2 and np.max(np.ptp(xy, axis=0)) >= 1.:
            planes.append(plane)
        remaining = remaining[~mask]
    return np.asarray(planes, dtype=float).reshape(-1, 3)


def _neighbors(cell):
    x, y, z = cell
    for dx, dy, dz in _NEIGHBORS:
        yield x + dx, y + dy, z + dz


def _components(points, latest, half, size):
    """Only current returns form the graph. Old samples cannot bridge two seeds."""
    scale = np.clip(.40 * half, 8. * size / 512., 12. * size / 512.)
    # Angular spacing grows in metres with range. The depth bin is roughly
    # 0.19 + 0.031 * Z metres. A smooth connected slope still needs a scene test.
    bins = np.column_stack((points.uv / scale, 32. * np.log1p(points.z / 6.)))
    cells, inverse = np.unique(np.floor(bins).astype(np.int64), axis=0, return_inverse=True)
    current = np.unique(inverse[points.age == latest])
    keys = [tuple(map(int, cell)) for cell in cells]
    remaining = {keys[i] for i in current}
    # A directly adjacent historical cell may belong to at most one component.
    owner = {}
    for seed in sorted(remaining):
        if seed not in remaining:
            continue
        remaining.remove(seed)
        stack = [seed]
        while stack:
            for key in _neighbors(stack.pop()):
                if key in remaining:
                    remaining.remove(key)
                    stack.append(key)
                prior = owner.setdefault(key, seed)
                if prior != seed:
                    owner[key] = None
    groups = {}
    labels = [owner.get(key) for key in keys]
    for i, label in enumerate(inverse.ravel()):
        key = labels[label]
        if key is not None:
            groups.setdefault(key, []).append(i)
    for rows in groups.values():
        if len(rows) >= 3:
            yield points.take(rows)


def _appearance(bgr, center, half, points):
    """Optional contrast cue. Uninformative or heterogeneous colors are neutral."""
    if bgr is None:
        return None
    import cv2

    lab = cv2.cvtColor(bgr, cv2.COLOR_BGR2LAB).astype(np.float32)
    lo = np.maximum(np.floor(center - .45 * half).astype(int), 0)
    hi = np.minimum(np.ceil(center + .45 * half).astype(int), lab.shape[1::-1])
    stride = max(1, int(np.max(half) / 48.))
    inner = lab[lo[1]:hi[1]:stride, lo[0]:hi[0]:stride].reshape(-1, 3)
    u, v = np.floor(points.uv[~points.inside()]).astype(int).T
    outer = lab[v, u]
    if min(len(inner), len(outer)) < 6:
        return None
    a, b = np.median(inner, axis=0), np.median(outer, axis=0)
    difference = np.linalg.norm(a - b)
    scatter = sum(np.median(np.linalg.norm(block - ref, axis=1))
                  for block, ref in ((inner, a), (outer, b)))
    if difference < max(28., 1.4 * scatter):
        return None

    def agreement(group):
        u, v = np.floor(group.uv).astype(int).T
        samples = lab[v, u]
        d = np.linalg.norm(samples - b, axis=1) - np.linalg.norm(samples - a, axis=1)
        return float(np.clip(np.median(d) / difference, -1., 1.))

    return agreement


@dataclass(frozen=True)
class _Candidate:
    group: Returns
    depth: float
    score: float
    index: int


def _candidate(group, latest, ring, sides, planes, appearance):
    current = group.age == latest
    if np.count_nonzero(current) < max(1, .1 * len(group.z)):
        return None, "insufficient_current_support"
    radius = np.linalg.norm(group.xy, axis=1)
    closest = radius[current].min()
    weights = np.exp(-(group.age - latest) / 500_000_000.)
    center = np.average(group.xy, weights=weights, axis=0)
    offset = group.xy - center
    covariance = (offset.T * weights) @ offset / weights.sum()
    minor = np.sqrt(max(0., np.linalg.eigvalsh(covariance)[0]))
    if (closest > .75 or np.linalg.norm(center) > .72 or minor < .085 or
            (closest > .55 and np.ptp(group.xy[current], axis=0).max() < .5)):
        return None, "narrow_or_peripheral"
    low, depth, high = np.percentile(group.z, [10, 50, 90])
    if high - low > .22 + .18 * depth:
        return None, "incoherent_surface"

    # Require actual farther returns on several sides. Foreground cannot be
    # inferred from empty sky, missing rays or an extrapolated plane alone.
    margin = .14 + .045 * depth
    farther = ring.z > depth + margin
    near_layer = np.abs(ring.z - depth) <= .08 + .025 * depth
    if not np.any(farther & (ring.age == latest)):
        return None, "no_current_background"
    count = np.bincount(sides, minlength=4)
    far = np.bincount(sides[farther], minlength=4)
    same = np.bincount(sides[near_layer], minlength=4)
    if np.count_nonzero((same >= 2) & (same >= .3 * count)) >= 2:
        return None, "background_continuation"
    supported = (far >= 2) & (far >= .55 * count)
    contrast = np.count_nonzero(supported)
    if contrast < 2:
        return None, "no_foreground_contrast"
    opposite = (supported[0] and supported[1]) or (supported[2] and supported[3])
    relative = _design(group) @ planes.T
    predicted = (relative > 0.) & (relative < 1. - margin / depth)
    plane_behind = bool(np.any(np.mean(predicted, axis=0) >= .75))
    if not opposite and not plane_behind:
        return None, "one_sided_background"

    color = 0. if appearance is None else appearance(group)
    if color < -.35:
        return None, "color_disagreement"
    quality = (.22 * np.exp(-2.5 * closest**2) + .20 * np.exp(-2. * center @ center)
               + .15 * min(1., minor / .30) + .14 * min(1., weights.sum() / 14.)
               + .18 * contrast / 4. + .11 * plane_behind)
    score = float(np.clip(quality + .09 * color, 0., .99))
    if min(quality, score) < .42:
        return None, "weak_foreground"
    cost = radius + .25 * abs(group.z - depth) / (.12 + .03 * depth)
    index = int(np.argmin(np.where(current, cost, np.inf)))
    return _Candidate(group, depth, score, index), ""


def estimate(view: TargetView, bgr=None) -> Estimate:
    """Return a measured latest-scan surface or an explicit abstention.

    BGR is an optional rectified uint8 frame matching the supplied camera.
    It may veto or rank candidates but cannot supply range or override a
    geometry rejection. Neither target identity nor depth is an input to F1.
    """
    cam = view.camera
    if bgr is not None and (not isinstance(bgr, np.ndarray) or bgr.dtype != np.uint8 or
                            bgr.shape != (cam.height, cam.width, 3)):
        raise ValueError("expected a camera-aligned uint8 BGR frame")
    points, reason = _directions(view)
    if points is None:
        return reject(reason)
    latest = cam.stamp_ns - view.scans[-1].stamp_ns
    inside = points.inside()
    if not np.any(inside):
        return reject("empty_box")
    if not np.any(inside & (points.age == latest)):
        return reject("no_current_support")
    ring = points.take(~inside)
    if len(ring.z) < 4 or not np.any(ring.age == latest):
        return reject("missing_background")
    core = points.take(inside)
    planes = _planes(ring)
    # Remove points explained by measured external planes before graph growth.
    # This also handles a slanted road whose Z varies over the detector box.
    residual = np.abs(_design(core) @ planes.T - 1.)
    continuation = (residual <= .024 + .09 / core.z[:, None]).any(axis=1)
    foreground = core.take(~continuation)
    if not np.any(foreground.age == latest):
        return reject("background_continuation")
    center, half = box_pixels(view)
    sides = _side(ring.xy)
    appearance = _appearance(bgr, center, half, points)
    candidates = []
    reason = "no_connected_support"
    support = 0
    for group in _components(foreground, latest, half, np.array([cam.width, cam.height])):
        item, why = _candidate(group, latest, ring, sides, planes, appearance)
        if item is not None:
            candidates.append(item)
        elif len(group.z) > support:
            support, reason = len(group.z), why
    if not candidates:
        return reject(reason, support)
    candidates.sort(key=lambda item: -item.score)
    winner = candidates[0]
    for other in candidates[1:]:
        if winner.score - other.score < .12 or other.depth < winner.depth - .14 - .045 * winner.depth:
            return reject("ambiguous_foreground", len(winner.group.z))
    return hit(winner.group.xyz[winner.index], winner.score, len(winner.group.z))
