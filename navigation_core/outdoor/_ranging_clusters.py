"""Depth modes, connected angular support and observed 3-D extents."""
from dataclasses import dataclass

import numpy as np

from ._ranging_geometry import Returns, box_pixels, hit, reject


_SPARSE_HALF_PX = 11.  # approximately one vertical scan interval at 512x512


def _depth_coordinate(z):
    # One bin spans about 0.175 + 0.025 * Z metres. Absolute noise dominates
    # nearby, while a fixed angular sampling interval grows in metric size.
    return 40. * np.log1p(z / 7.)


def _age_weights(points):
    return np.exp(-(points.age - points.age.min()) / 450_000_000.)


def _peaks(points):
    radius_sq = np.sum(points.xy ** 2, axis=1)
    votes = _age_weights(points) * np.exp(-1.5 * radius_sq)
    bins = np.rint(_depth_coordinate(points.z)).astype(int)
    histogram = np.bincount(bins, weights=votes)
    smoothed = np.convolve(histogram, [1., 2., 1.])
    return np.flatnonzero((smoothed[1:-1] > smoothed[:-2]) &
                          (smoothed[1:-1] >= smoothed[2:]))


def _one_per_pixel(points, width):
    """A stationary scanner revisiting the same pixel adds no angular evidence."""
    u, v = np.floor(points.uv).astype(np.int64).T
    pixel = v * width + u
    order = np.lexsort((points.z, points.age, pixel))
    first = np.r_[True, np.diff(pixel[order]) != 0]
    return points.take(order[first])


def _cells(points, half):
    # At most 7x7 cells per band. Accommodate sparse scan lines on small boxes
    # and prevent disconnected patches at a similar depth from voting together.
    scale = np.minimum(half / [7., _SPARSE_HALF_PX], 3.)
    scale[half <= _SPARSE_HALF_PX] = .49
    return np.rint(points.xy * scale).astype(int)


def _components(points, half):
    occupied, labels = np.unique(_cells(points, half), axis=0, return_inverse=True)
    adjacent = np.max(abs(occupied[:, None] - occupied[None, :]), axis=2) <= 1
    remaining = np.ones(len(occupied), dtype=bool)
    while remaining.any():
        component = adjacent[np.argmax(remaining)]
        while True:
            expanded = adjacent[component].any(axis=0)
            if np.array_equal(expanded, component):
                break
            component = expanded
        remaining[component] = False
        yield points.take(component[labels]), np.count_nonzero(component)


def _neighbors(cells):
    return {(x + dx, y + dy) for x, y in cells
            for dx in (-1, 0, 1) for dy in (-1, 0, 1)}


def _anchored_band(points, inside, band, half, anchor):
    """Preserve the actual current component, including its original scan rows."""
    age = anchor.age[0]
    current = points.age == age
    measured = current & np.isin(points.row, anchor.row)
    cells, labels = np.unique(_cells(points, half), axis=0, return_inverse=True)
    owned = set(map(tuple, cells[np.unique(labels[measured])]))
    other = set(map(tuple, cells[np.unique(labels[inside & band & current])])) - owned
    # An old return must directly neighbor a current anchor cell. Do not let
    # a historical chain bridge to a different current component at the same Z.
    allowed = _neighbors(owned) - _neighbors(other)
    nearby = np.array([tuple(cell) in allowed for cell in cells])[labels]
    history = (points.age > age) & nearby
    return measured | (band & (~inside | history))


def _candidate_bands(points, inside, latest, half, anchor):
    depth = _depth_coordinate(points.z)
    if anchor is not None:
        peak = np.median(_depth_coordinate(anchor.points.z))
        yield _anchored_band(points, inside, abs(depth - peak) <= 1.5, half, anchor.points)
        return
    history = np.any(points.age > latest)
    for peak in _peaks(points.take(inside)):
        band = abs(depth - peak) <= 1.5
        seed = band & inside & (points.age == latest)
        if not np.any(seed):
            continue
        if not history:
            yield band
            continue
        # A sparse current scan can lack a reliable stand-alone cluster. Treat
        # each of its connected patches as a separate seed, never the old cloud.
        for patch, _ in _components(points.take(seed), half):
            yield _anchored_band(points, inside, band, half, patch)


def _background(ring, count, area_ratio):
    """Compare angular density to an image-clipped collar around the detection."""
    if len(ring.z) < 4 or area_ratio < .1:
        return 0.
    sides = (ring.xy >= 1.).any(axis=0).sum() + (ring.xy < -1.).any(axis=0).sum()
    continuation = min(1., len(ring.z) / (area_ratio * count))
    # A thin collar on a tiny box may contain just one scan line per side.
    return np.sqrt(continuation) * min(1., sides / 3.)


def _quality(group, occupied, small):
    support = len(group.z)
    if support < (2 if small else 3):
        return 0.
    radius = np.linalg.norm(group.xy, axis=1)
    if radius.min() > .82:
        return 0.
    weights = _age_weights(group)
    mean = np.average(group.xy, axis=0, weights=weights)
    residual = group.xy - mean
    covariance = (residual.T * weights) @ residual / weights.sum()
    minor, major = np.sqrt(np.maximum(np.linalg.eigvalsh(covariance), 0.))
    # A thin branch may cross the box centre. A broad patch scores better,
    # but two separate pixels can still support a small, distant target.
    score = (.28 * np.exp(-2.5 * radius.min() ** 2)
             + .17 * np.exp(-2. * mean @ mean)
             + .20 * min(1., weights.sum() / 8.)
             + .17 * min(1., occupied / 10.)
             + .18 * min(1., minor / .2))
    if minor < .05 and major > .23:
        if not small:
            score *= .68
        elif support >= 3 and major > .6:
            score *= .55
    return score * np.sqrt(weights.mean())


def _thin_continuation(part, ring):
    """Even a sparse line can span a small box and continue into its collar."""
    if len(ring.z) == 0 or len(part.z) > 4:
        return False
    xy = np.vstack((part.xy, ring.xy))
    if len(xy) < 3:
        return False
    spread = np.linalg.eigvalsh(np.cov(xy.T, bias=True))
    return spread[0] < .04 ** 2 and spread[1] > .4 ** 2


@dataclass(frozen=True)
class _Cluster:
    points: Returns
    confidence: float


def _choose(view, points, anchor=None):
    camera = view.camera
    center, half = box_pixels(view)
    size = [camera.width, camera.height]
    extent = np.minimum(size, center + 1.6 * half) - np.maximum(0., center - 1.6 * half)
    area_ratio = np.prod(extent / (2. * half)) - 1.
    inside = points.inside()
    latest = points.age[inside].min()
    best, rank = None, 0.
    background_only = False
    for band in _candidate_bands(points, inside, latest, half, anchor):
        layer = _one_per_pixel(points.take(band), camera.width)
        inner = layer.inside()
        if not np.any(inner):
            continue
        group = layer.take(inner)
        ring = layer.take(~inner)
        background = _background(ring, len(group.z), area_ratio)
        if background >= .9:
            background_only = True
            continue
        for part, occupied in _components(group, half):
            current = part.xy[part.age == latest]
            if len(current) == 0 or np.min(np.linalg.norm(current, axis=1)) > .95:
                continue
            if _thin_continuation(part, ring):
                background_only = True
                continue
            quality = _quality(part, occupied, half.min() <= _SPARSE_HALF_PX)
            confidence = quality * (1. - .82 * background)
            if confidence < .2:
                continue
            # Only a weak near-side tie break. A single near return cannot win.
            ordering = confidence / (1. + .004 * np.median(part.z))
            if ordering > rank:
                rank = ordering
                best = _Cluster(part, confidence)
    return best, "background_continuation" if background_only else "no_supported_cluster"


def _quantile(values, weights, fraction):
    order = np.argsort(values)
    weight = weights[order]
    cdf = (np.cumsum(weight) - .5 * weight) / weight.sum()
    return np.interp(fraction, cdf, values[order])


def _observed_box(camera, group, weights):
    """Fit upright PCA axes and trimmed extents. No prior on invisible thickness."""
    if len(group.z) < 5 or np.min(np.ptp(group.uv, axis=0)) < 1.5:
        return None
    points = group.xyz - camera.origin
    relative = points - np.average(points, axis=0, weights=weights)
    covariance = (relative.T * weights) @ relative
    if np.linalg.eigvalsh(covariance)[1] < 1e-8:
        return None
    axes = np.eye(3)
    axes[:2, :2] = np.linalg.eigh(covariance[:2, :2])[1]
    local = points @ axes
    bounds = np.array([_quantile(axis, weights, [.05, .95]) for axis in local.T])
    center = bounds.mean(axis=1)
    half = .5 * (bounds[:, 1] - bounds[:, 0])
    # Intersect the camera-to-centre segment with the front of this box.
    valid = abs(center) > 1e-9
    fraction = np.min(half[valid] / abs(center[valid]), initial=1.)
    front = center * (1. - fraction)
    index = np.argmin(np.linalg.norm(local - front, axis=1))
    return index, camera.origin + axes @ center


def clustered(view, points, mode):
    points = points.unique()
    anchor = None
    if mode == "R5" and points.age.max() != points.age.min():
        # Anchor on the most recent in-box scan. Only recruit compatible
        # historical surfaces; a strong old return never replaces a new one.
        newest = points.age[points.inside()].min()
        anchor, _ = _choose(view, points.take(points.age == newest))
    best, reason = _choose(view, points, anchor)
    if best is None:
        if anchor is None:
            return reject(reason)
        best = anchor
    group = best.points
    weights = _age_weights(group)
    box = _observed_box(view.camera, group, weights) if mode != "R3" else None
    if box is not None:
        index, center = box
    else:
        center = None
        depth = _depth_coordinate(group.z)
        deviation = abs(depth - _quantile(depth, weights, .5))
        index = np.argmin(np.linalg.norm(group.xy, axis=1) + .25 * deviation)
    # The five positive terms in _quality are bounded by weights that sum
    # to one. In binary64 the fully saturated sum can round one ULP above
    # one. Correct only that value, *after* all decisions and ranking.
    confidence = 1. if best.confidence == np.nextafter(1., 2.) else best.confidence
    return hit(group.xyz[index], confidence, len(group.z), center)
