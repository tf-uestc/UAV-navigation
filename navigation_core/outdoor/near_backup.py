"""F4N. Fill only a missing surface from one aligned native near-range exposure."""
from dataclasses import dataclass

import cv2
import numpy as np

from .contracts import Estimate, TargetView
from ._ranging_geometry import FRESH_NS, box_pixels, reject


__all__ = ("supplement",)


def _aligned(view, packet):
    def normalized(cam):
        k = cam.K[:2].copy()
        k[:, 2] += .5
        return k / np.array([[cam.width], [cam.height]])

    if not isinstance(packet, TargetView) or packet.scans or packet.box != view.box:
        return False
    a, b = view.camera, packet.camera
    return ((a.width, a.height) == (512, 512) and (b.width, b.height) == (256, 256)
            and a.name == b.name and abs(a.stamp_ns - b.stamp_ns) <= 20_000_000
            and np.allclose(a.origin, b.origin, atol=1.e-6, rtol=0.)
            and np.allclose(a.optical_to_enu, b.optical_to_enu, atol=1.e-6, rtol=0.)
            and np.allclose(normalized(a), normalized(b), atol=1.e-7, rtol=0.))


def _ring_plane(x, y, z, ring):
    """Find a measured planar continuation, including slanted ground, in inverse Z."""
    if ring.sum() < 60:
        return np.zeros_like(ring)
    matrix = np.column_stack((x[ring], y[ring], np.ones(ring.sum())))
    distance = z[ring]
    keep = np.ones(len(distance), bool)
    for _ in range(3):
        if keep.mean() < .60:
            return np.zeros_like(ring)
        sample = matrix[keep]
        if np.linalg.eigvalsh(sample.T @ sample / len(sample))[0] < .025:
            return np.zeros_like(ring)
        coef = np.linalg.lstsq(sample, 1. / distance[keep], rcond=None)[0]
        keep = abs(distance * (matrix @ coef) - 1.) <= .018 + .015 / distance
    if keep.mean() < .65:
        return np.zeros_like(ring)
    predicted = coef[0]*x + coef[1]*y + coef[2]
    return (z > 0.) & (abs(z * predicted - 1.) <= .018 + .015 / np.maximum(z, .1))


def _connected(valid, z):
    """Four-neighbour graph with an edge test, allowing gradual relief across the box."""
    h, w = valid.shape
    graph = np.zeros((2*h-1, 2*w-1), np.uint8)
    graph[::2, ::2] = valid
    for axis, out in ((0, graph[1::2, ::2]), (1, graph[::2, 1::2])):
        a, b = (slice(None, -1), slice(1, None))
        if axis == 1:
            a, b = (slice(None), a), (slice(None), b)
        out[:] = (valid[a] & valid[b] &
                  (abs(z[a] - z[b]) <= .025 + .030 * np.minimum(z[a], z[b])))
    _, labels = cv2.connectedComponents(graph, connectivity=4)
    return labels[::2, ::2]


@dataclass(frozen=True)
class _Region:
    u: np.ndarray
    v: np.ndarray
    x: np.ndarray
    y: np.ndarray
    slant: np.ndarray
    labels: np.ndarray
    inside: np.ndarray
    core: np.ndarray
    weights: np.ndarray
    median: np.ndarray


def _region(packet):
    center, half = box_pixels(packet)
    if min(half) < 3.:
        return None, "depth_box_too_small"
    lower = np.maximum(np.ceil(center - 1.45 * half).astype(int), 0)
    upper = np.minimum(np.ceil(center + 1.45 * half).astype(int), 256)
    u, v = np.meshgrid(*(np.arange(a, b) for a, b in zip(lower, upper)))
    x, y = (u-center[0])/half[0], (v-center[1])/half[1]
    inside = (x >= -1.) & (x < 1.) & (y >= -1.) & (y < 1.)
    core = (x >= -.5) & (x < .5) & (y >= -.5) & (y < .5)
    raw = packet.depth_m[v, u]
    near = np.isfinite(raw) & (raw >= .30) & (raw <= 3.)
    if (near & core).sum() < 9:
        return None, "insufficient_near_pixels"
    # Erase every out-of-band value before filtering, fitting, or ranking.
    slant = np.where(near, raw, 0.).astype(np.float32)
    k = packet.camera.K
    z = slant / np.sqrt(1. + ((u-k[0, 2])/k[0, 0])**2 + ((v-k[1, 2])/k[1, 1])**2)
    background = _ring_plane(x, y, z, near & ~inside)
    labels = _connected(near & ~background, z)
    if not np.any(labels[core]):
        return None, "continuous_near_background"
    weights = np.exp(-1.7 * (x*x + y*y))
    return _Region(u, v, x, y, slant, labels, inside, core, weights,
                   cv2.medianBlur(slant, 3)), ""


def _laser(view, packet, region):
    """Latest registered cloud, indexed by independently observed native pixels."""
    if not view.scans or max(abs(cam.stamp_ns - view.scans[-1].stamp_ns)
                             for cam in (view.camera, packet.camera)) > FRESH_NS:
        return None
    cloud = view.scans[-1].points_enu
    cam = packet.camera
    uv, z = cam.project(cloud)
    pixels = uv - [region.u[0, 0], region.v[0, 0]]
    valid = ((z > 0) & np.all(pixels >= -.5, axis=1) &
             np.all(pixels < np.array(region.u.shape[::-1]) - .5, axis=1))
    if not np.any(valid):
        return None
    u, v = np.floor(pixels[valid]+.5).astype(int).T
    distance = np.linalg.norm(cloud[valid] - cam.origin, axis=1)
    return v, u, distance


def _corroborate(region, interior, laser):
    if laser is None:
        return 0, False
    v, u, distance = laser
    here = interior[v, u]
    if not np.any(here):
        return 0, False
    y, x = v[here], u[here]
    pixel = y * region.u.shape[1] + x
    measured = region.slant[y, x]
    error = abs(distance[here] - measured)
    agree = error <= .055 + .028 * measured
    conflict = error > .14 + .045 * measured
    # Multiple echoes in the same native pixel never buy extra votes.
    opposed = np.unique(pixel[conflict])
    matched = np.setdiff1d(pixel[agree], opposed)
    core = region.core[y, x]
    core_good = np.setdiff1d(pixel[agree & core], opposed)
    core_bad = np.unique(pixel[conflict & core])
    # A single central contradiction stops a sparse rescue. Dense, genuinely
    # independent corroboration can withstand isolated returns in either direction.
    veto = (len(core_bad) >= max(1, .10 * len(core_good)) or
            len(opposed) >= max(2, .20 * len(matched)))
    return len(matched) if len(core_good) else 0, veto


@dataclass(frozen=True)
class _Candidate:
    score: float
    surface: tuple
    support: int
    votes: int


def _assess(r, label, laser, camera):
    patch = (r.labels == label)
    target = patch & r.inside
    core = target & r.core
    if core.sum() < 9 or target.sum() < 24:
        return None, "sparse_near_component"
    radius = np.hypot(r.x, r.y)
    interior = (cv2.erode(patch.astype(np.uint8), np.ones((3, 3), np.uint8),
                          borderType=cv2.BORDER_CONSTANT, borderValue=0) != 0) & target
    if interior.sum() < 12 or not np.any(interior & r.core):
        return None, "thin_near_component"
    # A featureless wall just inside the upper limit can appear to be a
    # localized disk when slant range exceeds the limit off-axis. Inspect
    # only the still-valid boundary samples. Closing is for this test only.
    filled = cv2.morphologyEx(patch.astype(np.uint8), cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
    edge = target & (cv2.erode(filled, np.ones((3, 3), np.uint8)) == 0)
    boundary = r.slant[edge]
    if len(boundary) >= 8 and np.mean((boundary <= .315) | (boundary >= 2.97)) >= .65:
        return None, "near_limit_cutoff"
    samples = r.slant[interior]
    noise = np.median(abs(samples - r.median[interior]))
    spread = np.diff(np.percentile(samples, [10, 90]))[0]
    # A stationary constant or jittered slant map is not evidence, even if
    # some laser returns happen to fall near the claimed range.
    if (spread < max(.004, 5. * noise) or noise > .018 or
            np.median(abs(samples - np.median(samples))) < .0008):
        return None, "constant_or_noisy_near_depth"
    votes, conflict = _corroborate(r, interior, laser)
    if conflict:
        return None, "near_lidar_conflict"
    backed = votes >= 2
    mass = r.weights[target].sum() / r.weights[r.inside].sum()
    coverage = core.sum() / r.core.sum()
    # A broad continuation outside the detector is likely the surrounding
    # wall or floor. Missing pixels are never treated as measured farther points.
    outside = (~r.inside).sum()
    spill = (patch & ~r.inside).sum() / max(1, outside)
    if spill > (.25 if backed else .10) or (not backed and outside < .15 * r.inside.sum()):
        return None, "unlocalized_near_surface"
    xy = np.column_stack((r.x[target], r.y[target]))
    minor = np.sqrt(max(0., np.linalg.eigvalsh(np.cov(xy.T, bias=True))[0]))
    if (mass < (.055 if backed else .22) or coverage < (.10 if backed else .35)
            or minor < (.055 if backed else .12)
            or min(np.ptp(xy, axis=0)) < (.22 if backed else .50)):
        return None, "weak_near_support"
    # Return a native measured pixel close to the robust central surface,
    # rather than an average suspended between near and far layers.
    use = interior & r.core & (abs(r.slant - r.median) <= .015 + .012*r.slant)
    if use.sum() < 6 or radius[use].min() > (.45 if backed else .30):
        return None, "rough_near_component"
    med = np.median(r.slant[use])
    i = np.argmin(radius[use] + .20 * abs(r.slant[use]-med) / max(.035, .35 * spread))
    pixel = [r.u[use][i], r.v[use][i]]
    point = camera.origin + camera.rays(pixel) * float(r.slant[use][i])
    score = (.25 + .22 * min(1., mass/.55) + .23 * min(1., coverage/.8)
             + .16*backed + .05*min(1., votes/6.) - .20*spill)
    return _Candidate(float(score), tuple(map(float, point)), int(interior.sum()), votes), ""


def supplement(baseline: Estimate, view: TargetView, depth_view: TargetView) -> Estimate:
    """Preserve every existing estimate, otherwise try aligned native near depth only."""
    if baseline.surface_enu is not None:
        return baseline

    def failed(reason):
        return reject("surface:" + baseline.reason + "|near_depth:" + reason,
                      source=baseline.source + "+near_depth")

    if not _aligned(view, depth_view):
        return failed("unaligned_native_depth")
    if depth_view.depth_m is None:
        return failed("missing_depth")
    region, reason = _region(depth_view)
    if region is None:
        return failed(reason)
    laser = _laser(view, depth_view, region)
    counts = np.bincount(region.labels[region.core])
    ids = np.flatnonzero(counts >= 9)
    ids = sorted((i for i in ids if i), key=lambda i: -counts[i])
    if len(ids) > 15:
        return failed("fragmented_near_depth")
    choices, reasons = [], []
    for label in ids:
        candidate, reason = _assess(region, label, laser, depth_view.camera)
        if candidate is not None:
            choices.append(candidate)
        else:
            reasons.append(reason)
    if not choices:
        return failed(reasons[0] if reasons else "fragmented_near_depth")
    choices.sort(key=lambda item: -item.score)
    best = choices[0]
    if len(choices) > 1 and best.score - choices[1].score < .12:
        return failed("competing_near_surfaces")
    evidence = "laser_verified" if best.votes >= 2 else "localized"
    return Estimate(best.surface, None, "near_depth", best.score, best.support,
                    "near_depth_fallback:" + evidence + ":" + baseline.reason)
