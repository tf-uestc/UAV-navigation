"""F2: calibrated three-view parallax for a static detector observation.

No sensor reads or camera motion commands. The caller supplies actual BGR
exposures and their independently estimated poses in the same ENU frame.
"""
from dataclasses import dataclass, replace

import cv2
import numpy as np

from .contracts import CameraModel, Estimate, TargetView
from ._ranging_geometry import box_pixels, reject


__all__ = ("estimate",)
_RGB = "rgb_parallax"
_COMBINED = "lidar+rgb_parallax"


class _Abstain(Exception):
    pass


def _require(condition, reason):
    if not condition:
        raise _Abstain(reason)


def _gray(cam, bgr):
    _require(isinstance(bgr, np.ndarray) and bgr.dtype == np.uint8 and
             bgr.shape == (cam.height, cam.width, 3), "unaligned_image")
    return cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)


def _layout(cam, others):
    _require(others is not None and len(others) == 2, "need_opposite_views")
    result = {}
    for pair in others:
        _require(isinstance(pair, (tuple, list)) and len(pair) == 2, "invalid_side_view")
        other, image = pair
        _require(isinstance(other, CameraModel) and (other.width, other.height) ==
                 (cam.width, cam.height), "unaligned_side_camera")
        delta = cam.optical_to_enu.T @ (other.origin - cam.origin)
        rotation = other.optical_to_enu.T @ cam.optical_to_enu
        _require(abs(delta[0]) >= .05 and np.linalg.norm(delta[1:]) <= .20 * abs(delta[0]),
                 "non_lateral_baseline")
        _require((np.trace(rotation) - 1.) * .5 >= np.cos(np.deg2rad(10.)),
                 "excessive_relative_rotation")
        result[int(np.sign(delta[0]))] = (other, _gray(other, image))
    _require(set(result) == {-1, 1}, "need_opposite_views")
    return result


def _sample_grid(cam, center, half):
    size = np.array([cam.width, cam.height])
    outer = half + np.maximum(.7 * half, 16. * size / 512.)
    lo = np.maximum(np.ceil(center - outer).astype(int), 0)
    hi = np.minimum(np.ceil(center + outer).astype(int), size)
    step = np.maximum(1, np.ceil((hi - lo) / 120.).astype(int))
    lo += (np.floor(center).astype(int) - lo) % step
    u, v = np.meshgrid(*(np.arange(x, y, s) for x, y, s in zip(lo, hi, step)))
    return np.column_stack((u.ravel(), v.ravel())).astype(float), u.shape


def _warp(uv, homography):
    h = np.column_stack((uv, np.ones(len(uv)))) @ homography.T
    with np.errstate(divide="ignore", invalid="ignore"):
        return h[:, :2] / h[:, 2:3]


def _in_image(uv, image, margin):
    return np.all((uv >= margin) & (uv < np.array(image.shape[::-1]) - margin), axis=1)


def _disparity(a, b, sign, fb, rows):
    # A left camera sees a rightward shift. Mirror both images for the matcher
    # only. Restore signed coordinates before triangulating with actual poses.
    if sign < 0:
        a, b = a[:, ::-1], b[:, ::-1]
    n = min(16 * max(1, int(np.ceil((fb / 1.10 + 4.) / 16.))), a.shape[1] // 32 * 16)
    _require(n >= 16, "image_too_small")
    start = max(0, int(np.floor(rows.min())) - 18)
    stop = min(a.shape[0], int(np.ceil(rows.max())) + 19)
    # Pad the matching search strip. Candidate endpoints are independently
    # checked inside the actual, unpadded exposures.
    inputs = [cv2.copyMakeBorder(img[start:stop], 0, 0, n, 0, cv2.BORDER_CONSTANT)
              for img in (a, b)]
    matcher = cv2.StereoSGBM_create(
        minDisparity=0, numDisparities=n, blockSize=5, P1=8*25, P2=32*25,
        disp12MaxDiff=1, preFilterCap=31, uniquenessRatio=10,
        speckleWindowSize=0, mode=cv2.STEREO_SGBM_MODE_SGBM_3WAY)
    disp = matcher.compute(*inputs)[:, n:].astype(np.float32) / 16.
    if sign < 0:
        disp = disp[:, ::-1]
    return disp, start, n


def _patches(image, uv):
    dx, dy = np.meshgrid(np.arange(-2, 3), np.arange(-2, 3))
    u = (uv[:, :1] + dx.ravel()).astype(np.float32)
    v = (uv[:, 1:] + dy.ravel()).astype(np.float32)
    values = cv2.remap(image, u, v, cv2.INTER_LINEAR).astype(np.float32)
    values -= values.mean(axis=1, keepdims=True)
    norm = np.linalg.norm(values, axis=1, keepdims=True)
    return values / np.maximum(norm, 1.), norm[:, 0] / 5.


def _track(a, b, uv, sign, fb, window):
    index = np.flatnonzero(_in_image(uv, a, window // 2 + 1))
    _require(len(index) >= 4, "insufficient_overlap")
    disp, start, limit = _disparity(a, b, sign, fb, uv[index, 1])
    x, y = np.rint(uv[index]).astype(int).T
    seed = disp[y - start, x]
    p = uv[index].astype(np.float32)
    q = p.copy()
    q[:, 0] -= sign * seed
    mask = (seed >= 1.5) & (seed < limit - 2.) & _in_image(q, b, window // 2 + 1)
    index, p, q, seed = index[mask], p[mask], q[mask], seed[mask]
    _require(len(index) >= 4, "no_valid_disparity")
    options = dict(winSize=(window, window), maxLevel=1, minEigThreshold=.00015,
                   flags=cv2.OPTFLOW_USE_INITIAL_FLOW,
                   criteria=(cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 25, .005))
    q, status, cost = cv2.calcOpticalFlowPyrLK(a, b, p, q, **options)
    d = sign * (p[:, 0] - q[:, 0])
    mask = ((status[:, 0] == 1) & (cost[:, 0] <= 30.) & (d >= 1.5)
            & (abs(d - seed) <= 1.35) & (abs(p[:, 1] - q[:, 1]) <= .6)
            & _in_image(q, b, window // 2 + 1))
    index, p, q, seed = index[mask], p[mask], q[mask], seed[mask]
    _require(len(index) >= 4, "failed_forward_flow")
    back = q.copy()
    back[:, 0] += sign * seed
    back, status, cost = cv2.calcOpticalFlowPyrLK(b, a, q, back, **options)
    fb_error = np.linalg.norm(back - p, axis=1)
    ref, sd0 = _patches(a, p)
    match, sd1 = _patches(b, q)
    ncc = np.sum(ref * match, axis=1)
    mask = ((status[:, 0] == 1) & (cost[:, 0] <= 30.) & (fb_error <= .45)
            & (np.minimum(sd0, sd1) >= 3.) & (ncc >= .78))
    # Repeated texture can produce a small round-trip error at the wrong peak.
    for shift in (-8., -4., 4., 8.):
        alternate = q + [shift, 0.]
        patch, _ = _patches(b, alternate)
        competing = np.sum(ref * patch, axis=1)
        mask &= ~(_in_image(alternate, b, 3) & (competing > .965) & (competing > ncc - .02))
    _require(np.count_nonzero(mask) >= 4, "ambiguous_or_occluded_tracks")
    return index[mask], q[mask], fb_error[mask]


@dataclass(frozen=True)
class _Pair:
    camera: CameraModel
    index: np.ndarray
    side_uv: np.ndarray
    slant: np.ndarray
    error: np.ndarray
    fb: float


def _pair(cam, gray, other, image, pixels, sign, window):
    size = (cam.width, cam.height)
    rotation = other.optical_to_enu.T @ cam.optical_to_enu
    translation = other.optical_to_enu.T @ (cam.origin - other.origin)
    ra, rb, pa, pb, *_ = cv2.stereoRectify(
        cam.K, None, other.K, None, size, rotation, translation,
        flags=cv2.CALIB_ZERO_DISPARITY, alpha=-1)
    fb = abs(pb[0, 3])
    _require(np.isfinite(fb) and fb > 0 and -sign * pb[0, 3] > 0., "invalid_rectification")
    ha = pa[:, :3] @ ra @ np.linalg.inv(cam.K)
    hb = pb[:, :3] @ rb @ np.linalg.inv(other.K)
    a, b = (cv2.warpPerspective(img, h, size) for img, h in ((gray, ha), (image, hb)))
    uv = _warp(pixels, ha)
    index, q, error = _track(a, b, uv, sign, fb, window)
    side_uv = _warp(q, np.linalg.inv(hb))
    homogeneous = cv2.triangulatePoints(pa, pb, uv[index].T.copy(), q.astype(float).T.copy()).T
    with np.errstate(invalid="ignore", divide="ignore"):
        rect = homogeneous[:, :3] / homogeneous[:, 3:4]
    xyz = (rect @ ra) @ cam.optical_to_enu.T + cam.origin
    rays = cam.rays(pixels[index])
    slant = np.sum((xyz - cam.origin) * rays, axis=1)
    cosine = np.sum(rays * other.rays(side_uv), axis=1)
    uv0, z0 = cam.project(xyz)
    uv1, z1 = other.project(xyz)
    mask = ((cosine < np.cos(np.deg2rad(.35))) & (cosine > np.cos(np.deg2rad(45.)))
            & (z0 > 0.) & (z1 > 0.) & (slant > 0.) & _in_image(side_uv, image, 3)
            & (np.linalg.norm(uv0 - pixels[index], axis=1) < .5)
            & (np.linalg.norm(uv1 - side_uv, axis=1) < .5))
    _require(np.count_nonzero(mask) >= 4, "poor_triangulation")
    return _Pair(other, index[mask], side_uv[mask], slant[mask], error[mask], fb)


def _reconstruct(cam, pixels, left, right):
    common, i, j = np.intersect1d(left.index, right.index, assume_unique=True, return_indices=True)
    _require(len(common) >= 4, "no_common_tracks")
    r1, r2 = left.slant[i], right.slant[j]
    # Combine inverse ranges on the *same* central ray. Larger fB has higher
    # leverage for a given pixel error. Both original views must still agree.
    a, b = left.fb**2, right.fb**2
    slant = (a + b) / (a / r1 + b / r2)
    xyz = cam.origin + cam.rays(pixels[common]) * slant[:, None]
    _, z = cam.project(xyz)
    equivalent = .5 * (left.fb + right.fb) / z
    discrepancy = abs(r1 - r2) / slant
    mask = (discrepancy < np.minimum(.15, .022 + .65 / equivalent))
    residual = np.maximum(left.error[i], right.error[j])
    for pair, index in ((left, i), (right, j)):
        uv, depth = pair.camera.project(xyz)
        reprojection = np.linalg.norm(uv - pair.side_uv[index], axis=1)
        mask &= (depth > 0.) & (reprojection < .70)
        residual = np.maximum(residual, reprojection)
    _require(np.count_nonzero(mask) >= 4, "inconsistent_side_depths")
    return common[mask], xyz[mask], equivalent[mask], residual[mask]


def _sectors(xy):
    axis = np.abs(xy).argmax(axis=1)
    return 2 * axis + (xy[np.arange(len(xy)), axis] > 0.)


def _continuation(xy, disparity, inside):
    """A planar surface has affine disparity in the original center image."""
    ring = np.flatnonzero(~inside)
    continued = np.zeros(len(xy), dtype=bool)
    basis = np.column_stack((xy, np.ones(len(xy))))
    threshold = .35 + .015 * disparity
    rng = np.random.default_rng(0)
    for _ in range(3):
        if len(ring) < 10:
            break
        sample = ring[np.linspace(0, len(ring)-1, min(500, len(ring)), dtype=int)]
        triples = rng.choice(sample, (96, 3))
        triples = triples[abs(np.linalg.det(basis[triples])) > .01]
        if not len(triples):
            break
        models = np.linalg.solve(basis[triples], disparity[triples, None])[:, :, 0]
        residual = abs(basis[sample] @ models.T - disparity[sample, None])
        plane = models[np.argmin(np.minimum(1., residual / threshold[sample, None]).sum(axis=0))]
        selected = abs(basis[ring] @ plane - disparity[ring]) < threshold[ring]
        inliers = ring[selected]
        if len(inliers) < max(8, .12 * len(ring)):
            break
        if len(np.unique(_sectors(xy[inliers]))) >= 2:
            plane = np.linalg.lstsq(basis[inliers], disparity[inliers], rcond=None)[0]
            continued |= abs(basis @ plane - disparity) < threshold
        ring = ring[~selected]
    return continued


def _color_cue(bgr, pixels, offsets):
    """Only a visibly distinct interior can qualify against a textureless exterior."""
    u, v = pixels.astype(int).T
    samples = cv2.cvtColor(bgr, cv2.COLOR_BGR2LAB)[v, u].astype(float)
    radius = np.max(abs(offsets), axis=1)
    center, ring = samples[radius <= .45], samples[radius >= 1.05]
    if min(len(center), len(ring)) < 6:
        return np.zeros(len(pixels))
    a, b = np.median(center, axis=0), np.median(ring, axis=0)
    difference = np.linalg.norm(a - b)
    scatter = sum(np.median(np.linalg.norm(values - ref, axis=1))
                  for values, ref in ((center, a), (ring, b)))
    if difference < max(28., 1.2 * scatter):
        return np.zeros(len(pixels))
    return np.clip((np.linalg.norm(samples - b, axis=1) -
                    np.linalg.norm(samples - a, axis=1)) / difference, -1., 1.)


def _components(index, shape, allowed, disparity, xy, minimum):
    # Weighted inverse-depth modes split touching layers. A one-cell closing
    # joins interrupted patches but never creates correspondences or support.
    code = np.rint(24. * np.log1p(disparity / 10.)).astype(int)
    weight = np.exp(-2. * np.sum(xy**2, axis=1))
    remaining = allowed.copy()
    for _ in range(12):
        if np.count_nonzero(remaining) < minimum:
            break
        votes = np.bincount(code[remaining], weights=weight[remaining])
        peak = np.argmax(np.convolve(votes, [1., 2., 1.], mode="full")) - 1
        rows = np.flatnonzero(remaining & (abs(code - peak) <= 1))
        remaining[rows] = False
        if len(rows) < minimum:
            continue
        mask = np.zeros(shape, dtype=np.uint8)
        mask.flat[index[rows]] = 1
        closed = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
        _, labels = cv2.connectedComponents(closed, connectivity=8)
        ownership = labels.ravel()[index[rows]]
        for label in np.flatnonzero(np.bincount(ownership) >= minimum):
            if label:
                yield rows[ownership == label]


def _foreground(bgr, pixels, shape, offsets, common, xyz, disparity, residual):
    xy = offsets[common]
    roi = np.all((offsets >= -1.) & (offsets < 1.), axis=1)
    inside = roi[common]
    size = int(roi.sum())
    minimum = max(5, int(np.ceil(.008 * size)))
    _require(np.count_nonzero(inside) >= minimum, "insufficient_in_box_tracks")
    color = _color_cue(bgr, pixels, offsets)[common]
    continued = _continuation(xy, disparity, inside)
    available = inside & ~continued & (disparity >= 2.25)
    _require(np.count_nonzero(available) >= minimum, "background_or_small_parallax")
    outside = ~inside
    side = _sectors(xy)
    counts = np.bincount(side[outside], minlength=4)
    candidates = []
    for group in _components(common, shape, available, disparity, xy, minimum):
        positions = xy[group]
        radius = np.linalg.norm(positions, axis=1)
        center = np.mean(positions, axis=0)
        minor = np.sqrt(max(0., np.linalg.eigvalsh(np.cov(positions.T, bias=True))[0]))
        if radius.min() > .60 or np.linalg.norm(center) > .70 or minor < .105:
            continue
        depth = np.median(disparity[group])
        tolerance = .40 + .022 * depth
        same = outside & (abs(disparity - depth) < tolerance)
        farther = outside & (disparity < depth - tolerance)
        same_count = np.bincount(side[same], minlength=4)
        far_count = np.bincount(side[farther], minlength=4)
        if np.count_nonzero((same_count >= 4) & (same_count >= .25 * counts)) >= 2:
            continue
        contrast = np.count_nonzero((far_count >= 3) & (far_count >= .45 * counts))
        agreement = np.median(color[group])
        coverage = len(group) / size
        if agreement < -.35:
            continue
        if contrast < 2 and not (agreement > .5 and coverage >= .12 and
                                 np.count_nonzero(outside) < .08 * np.count_nonzero(~roi)):
            continue
        spread = np.median(abs(disparity[group] - depth)) / tolerance
        error = np.median(residual[group])
        score = (.20 * np.exp(-2. * radius.min()**2) + .17 * np.exp(-2. * center @ center)
                 + .18 * min(1., coverage / .35) + .16 * min(1., minor / .33)
                 + .14 * np.exp(-error - spread) + .10 * contrast / 4. + .05 * agreement)
        if score < .50:
            continue
        cost = radius + .45 * abs(disparity[group] - depth) / tolerance + .25 * residual[group]
        chosen = group[np.argmin(cost)]
        candidates.append((float(score), float(depth), len(group), chosen))
    _require(candidates, "no_supported_foreground")
    candidates.sort(reverse=True)
    score, depth, support, index = candidates[0]
    for other_score, other_depth, _, _ in candidates[1:]:
        if abs(depth - other_depth) > .55 + .04 * depth and (
                score - other_score < .12 or other_depth > depth):
            raise _Abstain("ambiguous_foreground")
    return Estimate(tuple(map(float, xyz[index])), None, _RGB, min(.99, score), support)


def _stereo(view, bgr, others):
    cam = view.camera
    center, half = box_pixels(view)
    _require(half.min() >= 2., "box_too_small")
    gray = _gray(cam, bgr)
    layout = _layout(cam, others)
    pixels, shape = _sample_grid(cam, center, half)
    offsets = (pixels - center) / half
    window = 7 if half.min() < 12 else 11
    pairs = [_pair(cam, gray, *layout[sign], pixels, sign, window) for sign in (-1, 1)]
    return _foreground(bgr, pixels, shape, offsets, *_reconstruct(cam, pixels, *pairs))


def _combine(view, stereo, laser):
    if laser is None:
        return stereo
    if laser.surface_enu is None:
        if stereo.surface_enu is None:
            return reject("lidar:" + laser.reason + "|parallax:" + stereo.reason, source=_COMBINED)
        return replace(stereo, reason="parallax_fallback:" + laser.reason)
    uv, z = view.camera.project(laser.surface_enu)
    center, half = box_pixels(view)
    if (laser.source != "lidar" or z <= 0. or
            not np.all((uv >= center - half) & (uv < center + half))):
        return stereo
    reliable = laser.confidence >= .55 and laser.support >= 3
    if stereo.surface_enu is None:
        return laser if reliable else reject("weak_lidar|" + stereo.reason, source=_COMBINED)
    distance = stereo.range_m(view.camera)
    delta = laser.range_m(view.camera) - distance
    if abs(delta) <= .20 + .065 * distance:
        return laser if reliable else replace(stereo, reason="weak_lidar_agrees")
    if delta < 0. and reliable:
        return replace(laser, reason="nearer_lidar_conflict")
    if delta > 0. and not reliable and stereo.confidence >= .68:
        return replace(stereo, reason="nearer_parallax_conflict")
    return reject("lidar_parallax_conflict", source=_COMBINED)


def estimate(view: TargetView, bgr, others, laser=None) -> Estimate:
    """Use one independently posed BGR exposure on each side of the anchor.

    Without laser this runs pure RGB geometry, even when the view has scans.
    A supplied laser Estimate is compared only after independent triangulation.
    """
    try:
        stereo = _stereo(view, bgr, others)
    except _Abstain as exc:
        stereo = reject(str(exc), source=_RGB)
    except (cv2.error, np.linalg.LinAlgError):
        stereo = reject("degenerate_stereo_geometry", source=_RGB)
    return _combine(view, stereo, laser)
