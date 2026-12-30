"""Q3. Associate actual detector boxes using three stationary, calibrated exposures.

No I/O, object priors, depth or cloud inputs. Query metadata is checked for
equality only. The middle exposure is the coordinate system of the answer.
"""
from dataclasses import dataclass

import cv2
import numpy as np

from .contracts import CameraModel
from .parallax import _in_image, _patches, _warp


__all__ = ("select",)


class _Unverified(Exception):
    pass


def _need(condition, reason):
    if not condition:
        raise _Unverified(reason)


def _number(x):
    return round(float(x), 5)


def _tolist(x):
    return [_number(v) for v in x]


def _pixels(camera, rec, instructions):
    if any(not isinstance(rec[k], str) or not rec[k] or rec[k] != instructions[k]
           for k in ("query", "model", "prompt_sha256")):
        raise ValueError("different query or model instructions")
    box = rec["box"]
    if (box is None) != (rec["status"] != "ok"):
        raise ValueError("box status mismatch")
    if box is None:
        return None
    if (not isinstance(box, (list, tuple)) or len(box) != 4 or
            not all(type(v) in (float, int) for v in box) or
            not (0 <= box[0] < box[2] <= 1000 and 0 <= box[1] < box[3] <= 1000)):
        raise ValueError("invalid detection")
    return np.array(box) * np.array([camera.width, camera.height] * 2) / 1000. - .5


def _normalize(camera, box):
    return _tolist((box + .5) * 1000. / np.array([camera.width, camera.height] * 2))


def _gray(cam, bgr):
    if (not isinstance(bgr, np.ndarray) or bgr.dtype != np.uint8 or
            bgr.shape != (cam.height, cam.width, 3)):
        raise ValueError("unaligned raw image")
    # Use the same modest anti-alias filter before subpixel sampling in all views.
    return cv2.GaussianBlur(cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY), (3, 3), .6)


def _size(box):
    return box[2:] - box[:2]


def _inside(uv, box, tolerance=0.):
    return ((uv >= box[:2] - tolerance) & (uv <= box[2:] + tolerance)).all(axis=1)


def _clipped(camera, box):
    return bool((box[:2] < .5).any() or
                (box[2:] > np.array([camera.width, camera.height]) - 1.5).any())


def _iou(a, b):
    overlap = np.prod(np.maximum(0., np.minimum(a[2:], b[2:]) - np.maximum(a[:2], b[:2])))
    return overlap / (np.prod(_size(a)) + np.prod(_size(b)) - overlap)


def _transfer(box, h):
    x, y, u, v = box
    corners = _warp([[x, y], [x, v], [u, y], [u, v]], h)
    _need(np.isfinite(corners).all(), "invalid_corner_projection")
    return np.r_[corners.min(axis=0), corners.max(axis=0)]


@dataclass(frozen=True)
class _Side:
    cam: CameraModel
    gray: np.ndarray
    box: np.ndarray


def _layout(cam, others, instructions):
    sides = {}
    for other, bgr, receipt in others:
        sign = receipt["side"]
        if (type(sign) != int or sign not in (-1, 1) or sign in sides or
                not isinstance(other, CameraModel) or
                (other.width, other.height) != (cam.width, cam.height)):
            raise ValueError("need distinct left/right views")
        d = cam.optical_to_enu.T @ (other.origin - cam.origin)
        if (sign * d[0] <= 0 or np.linalg.norm(d[1:]) > .1 * abs(d[0]) or
                np.linalg.norm(other.optical_to_enu - cam.optical_to_enu) > .1):
            raise ValueError("unexpected lateral calibration")
        sides[sign] = _Side(other, _gray(other, bgr), _pixels(other, receipt, instructions))
    return sides


def _refine(a, b, p, seeds):
    """Subpixel forward and reverse optical flow with the independent seed retained."""
    p, seeds = np.ascontiguousarray(p, np.float32), np.ascontiguousarray(seeds, np.float32)
    options = dict(winSize=(9, 9), maxLevel=0, flags=cv2.OPTFLOW_USE_INITIAL_FLOW,
                   criteria=(cv2.TERM_CRITERIA_COUNT | cv2.TERM_CRITERIA_EPS, 24, .005))
    q, forward, err = cv2.calcOpticalFlowPyrLK(a, b, p, seeds.copy(), **options)
    back, reverse, cost = cv2.calcOpticalFlowPyrLK(b, a, q, p.copy(), **options)
    patch0, sd0 = _patches(a, p)
    patch1, sd1 = _patches(b, q)
    cycle = np.linalg.norm(back - p, axis=1)
    keep = ((forward[:, 0] == 1) & (reverse[:, 0] == 1) & (cycle <= .55) &
            (err[:, 0] <= 30.) & (cost[:, 0] <= 30.) &
            (np.linalg.norm(q - seeds, axis=1) <= 1.2) &
            _in_image(p, a, 5) & _in_image(q, b, 5) &
            (np.minimum(sd0, sd1) >= 3.) & (np.sum(patch0 * patch1, axis=1) >= .78))
    return q, keep, cycle


def _seeds(a, b, left, right):
    # Search only the detected counterpart on the rectified epipolar line.
    # Retain the zero/reversed alternatives to detect ambiguous textures.
    x0, x1 = max(3, int(np.ceil(right[0]))), min(b.shape[1] - 4, int(np.floor(right[2])))
    _need(x1 > x0, "no_epipolar_overlap")
    grid = [np.unique(np.rint(u + np.linspace(.08, .92, 13) * s)).astype(int)
            for u, s in zip(left[:2], _size(left))]
    pairs = []
    for y in grid[1]:
        if not max(5, right[1]) <= y <= min(a.shape[0] - 6, right[3]):
            continue
        strip = b[y-3:y+4, x0-3:x1+4]
        for x in grid[0]:
            if not 5 <= x < a.shape[1] - 5:
                continue
            patch = a[y-3:y+4, x-3:x+4]
            if patch.std() < 3.:
                continue
            cc = cv2.matchTemplate(strip, patch, cv2.TM_CCOEFF_NORMED)[0]
            best = int(np.argmax(cc))
            peak = float(cc[best])
            cc[max(0, best-2):best+3] = -1
            if peak >= .70 and cc.max() < peak - .035 and x > x0 + best:
                pairs.append([x, y, x0 + best, y])
    _need(len(pairs) >= 6, "no_unique_epipolar_matches")
    p, q = np.split(np.array(pairs, float), 2, axis=1)
    return p, q


def _pair(left, right, log):
    """Triangulate real left/right matches. Box disparity is a consistency check only."""
    l, r = left.cam, right.cam
    size = l.width, l.height
    rotation = r.optical_to_enu.T @ l.optical_to_enu
    translation = r.optical_to_enu.T @ (l.origin - r.origin)
    ra, rb, pa, pb, *_ = cv2.stereoRectify(
        l.K, None, r.K, None, size, rotation, translation,
        flags=cv2.CALIB_ZERO_DISPARITY, alpha=-1)
    _need(np.isfinite(pb).all() and pb[0, 3] < 0., "invalid_rectification")
    ha, hb = pa[:, :3] @ ra @ np.linalg.inv(l.K), pb[:, :3] @ rb @ np.linalg.inv(r.K)
    a, b = _transfer(left.box, ha), _transfer(right.box, hb)
    small = np.minimum(_size(a), _size(b))
    ratio = small / np.maximum(_size(a), _size(b))
    dx, dy = (a[:2] + a[2:] - b[:2] - b[2:]) / 2.
    log.update(size_ratio=_tolist(ratio), box_disparity_px=_number(dx),
               vertical_error_px=_number(abs(dy)))
    _need(min(small) >= 5 and min(ratio) >= .50, "incompatible_side_sizes")
    _need(abs(dy) <= 2. + .30 * small[1] and dx >= -1. - .20 * small[0],
          "incompatible_epipolar_geometry")
    ga = cv2.warpPerspective(left.gray, ha, size)
    gb = cv2.warpPerspective(right.gray, hb, size)
    p, seeds = _seeds(ga, gb, a, b)
    log["seeds"] = len(p)
    q, keep, cycle = _refine(ga, gb, p, seeds)
    disparity = p[:, 0] - q[:, 0]
    keep &= (_inside(q, b, .5) & (np.abs(p[:, 1] - q[:, 1]) <= .7) &
             (disparity > np.maximum(.6, 3. * cycle)))
    _need(keep.sum() >= 6, "unverified_parallax")
    med = np.median(disparity[keep])
    log["measured_disparity_px"] = _number(med)
    _need(abs(med - dx) <= 2. + .25 * small[0], "box_track_disagreement")
    coherent = keep & (np.abs(disparity - med) <= max(1.5, .12 * small[0]))
    _need(coherent.sum() >= max(6, .60 * keep.sum()), "incoherent_side_tracks")
    p, q = p[coherent], q[coherent].astype(float)
    raw = cv2.triangulatePoints(pa, pb, p.T.copy(), q.T.copy()).T
    with np.errstate(divide="ignore", invalid="ignore"):
        world = (raw[:, :3] / raw[:, 3:]) @ ra @ l.optical_to_enu.T + l.origin
    uv = [_warp(p, np.linalg.inv(ha)), _warp(q, np.linalg.inv(hb))]
    valid = np.isfinite(world).all(axis=1)
    for side, points in zip((left, right), uv):
        back, z = side.cam.project(world)
        valid &= (_inside(points, side.box, .5) & (z > 0) &
                  (np.linalg.norm(points - back, axis=1) <= .5))
    log.update(stereo_tracks=int(valid.sum()), cycle_px=_number(np.median(cycle[coherent])))
    _need(valid.sum() >= 6, "invalid_triangulation")
    return world[valid], [p[valid] for p in uv]


def _visible(camera, gray, sides, log):
    world, uv = _pair(*sides, log)
    prediction, z = camera.project(world)
    viewable = (z > 0) & _in_image(prediction, gray, 5)
    _need(viewable.sum() >= 6, "outside_central_exposure")
    positions = []
    visible = viewable.copy()
    for side, points in zip(sides, uv):
        # Run on the original exposures. A plausible projected point alone is
        # insufficient when another surface occludes it in the central view.
        found, good, _ = _refine(side.gray, gray, points[viewable], prediction[viewable])
        positions.append(found)
        visible[viewable] &= good
    visible[viewable] &= np.linalg.norm(positions[0] - positions[1], axis=1) <= .8
    actual = np.mean(positions, axis=0)[visible[viewable]]
    log.update(visible=int(visible.sum()), fraction=_number(visible.mean()))
    _need(len(actual) >= 6 and visible.mean() >= .45, "central_occlusion")
    projections = []
    stats = []
    for side, points in zip(sides, uv):
        rel = (points - side.box[:2]) / _size(side.box)
        core = ((rel >= .25) & (rel <= .75)).all(axis=1)
        coverage = np.ptp(rel[visible], axis=0)
        cells = np.clip((3 * rel[visible]).astype(int), 0, 2)
        n_cells = len(np.unique(cells, axis=0))
        core_good = int((core & visible).sum())
        stats.append(dict(core=int(core.sum()), core_visible=core_good, cells=n_cells,
                          span=_tolist(coverage)))
        log["distribution"] = stats
        _need(core_good >= max(2, .45 * core.sum()) and min(coverage) >= .35 and n_cells >= 4,
              "insufficient_interior_visibility")
        # Rotate all corners with the measured attitude; estimate the residual
        # lateral shift from matched pixels only, never from detector centers.
        h = camera.K @ camera.optical_to_enu.T @ side.cam.optical_to_enu @ np.linalg.inv(side.cam.K)
        shifts = actual - _warp(points[visible], h)
        shift = np.median(shifts, axis=0)
        residual = np.linalg.norm(shifts - shift, axis=1)
        stats[-1].update(shift_px=_tolist(shift), residual_px=_number(np.median(residual)))
        _need(np.median(residual) <= max(1., .06 * min(_size(side.box))),
              "nonrigid_projection")
        projections.append(_transfer(side.box, h) + np.tile(shift, 2))
    iou = _iou(*projections)
    log.update(projected_boxes=[_normalize(camera, b) for b in projections],
               projected_iou=_number(iou),
               central_error_px=_number(np.median(np.linalg.norm(actual-prediction[visible], axis=1))))
    _need(iou >= .42, "inconsistent_projections")
    return projections, actual


def _contrast(image, box):
    """Marginal Lab transport distances with a finite-sample noise allowance."""
    half = .5 * _size(box)
    center = box[:2] + half
    outer = half + np.maximum(.4 * half, 4.)
    x0, y0 = np.maximum(0, np.floor(center - outer)).astype(int)
    x1, y1 = np.ceil(center + outer).astype(int)
    patch = image[y0:y1, x0:x1]
    y, x = np.indices(patch.shape[:2])
    dx, dy = np.abs(x + x0 - center[0]), np.abs(y + y0 - center[1])
    inside = (dx < .8 * half[0]) & (dy < .8 * half[1])
    ring = (dx > half[0] + 1) | (dy > half[1] + 1)
    if min(inside.sum(), ring.sum()) < 16:
        return 0.
    lab = cv2.cvtColor(patch, cv2.COLOR_BGR2LAB)
    a, b = lab[inside], lab[ring]
    # Sparse joint colour histograms falsely separate two small samples of the
    # very same background. Cumulative marginals also respect intensity order.
    distance = []
    for i in range(3):
        fa, fb = [np.cumsum(np.bincount(values[:, i], minlength=256)) / len(values)
                  for values in (a, b)]
        distance.append(np.abs(fa - fb).sum())
    noise = np.linalg.norm(np.std(np.vstack((a, b)), axis=0)) * np.sqrt(1./len(a) + 1./len(b))
    return max(0., np.linalg.norm(distance) - 1.65 * noise)


def _rank(boxes, projections, tracks, log):
    # Q2 can already be exactly Q0 or Q1. Never count these as independent votes.
    scores = {}
    valid = {}
    for key in ("Q2", "Q1", "Q0"):
        box = boxes[key]
        if box is None:
            continue
        overlaps = [_iou(box, p) for p in projections]
        hit = _inside(tracks, box, .5).mean()
        score = .75 * np.mean(overlaps) + .25 * hit
        scores[key] = dict(iou=_tolist(overlaps), coverage=_number(hit), score=_number(score))
        if min(overlaps) >= .30 and hit >= .55:
            valid[key] = score
    log["candidates"] = scores
    if valid:
        winner = max(valid, key=valid.get)
        if winner == "Q2":
            return "Q2", "confirmed_central"
        if "Q2" in scores and valid[winner] < scores["Q2"]["score"] + .10:
            return "Q2", "ambiguous_central"
        return winner, "better_supported_central"
    return None, None


def select(camera, bgr, central, others):
    """Choose Q0/Q1/Q2 or a clearly marked, strictly verified reprojection.

    central maps Q0, Q1, Q2 to detector receipts. others contains
    (CameraModel, uint8 BGR, receipt with integer side=-1/+1). Missing side
    boxes preserve Q2, including abstention. Malformed inputs raise ValueError.
    """
    gray = _gray(camera, bgr)
    q2 = central["Q2"]
    boxes = {k: _pixels(camera, central[k], q2) for k in ("Q0", "Q1", "Q2")}
    sides = _layout(camera, others, q2)
    log = {"side_boxes": [None if s not in sides or sides[s].box is None else
                          _normalize(sides[s].cam, sides[s].box) for s in (-1, 1)]}
    key, box = "Q2", q2["box"]
    try:
        _need(len(sides) == 2 and all(s.box is not None for s in sides.values()),
              "missing_side_detection")
        ordered = sides[-1], sides[1]
        projected, tracks = _visible(camera, gray, ordered, log)
        choice, reason = _rank(boxes, projected, tracks, log)
        if choice:
            key, box = choice, central[choice]["box"]
        else:
            # Overturning a multi-vote central receipt with a new rectangle is
            # unsafe in a scene with two similarly named objects.
            _need(box is None or len(set(q2.get("support", ()))) == 1, "central_conflict")
            candidate = np.mean(projected, axis=0)
            _need(not any(_clipped(s.cam, s.box) for s in ordered) and
                  not any(_clipped(camera, p) for p in projected), "truncated_projection")
            _need(log["projected_iou"] >= .62 and log["fraction"] >= .65 and
                  len(tracks) >= 12 and all(v["cells"] >= 6 and v["core_visible"] >= 4
                                           for v in log["distribution"]), "weak_reprojection")
            contrast = _contrast(bgr, candidate)
            log["lab_contrast"] = _number(contrast)
            _need(contrast >= 10., "no_distinct_central_region")
            key, box = "bilateral_reprojection", _normalize(camera, candidate)
            reason = "visible_bilateral_detection"
    except _Unverified as exc:
        reason = str(exc)
    source = {"Q0": "detector.json", "Q1": "scale2.json", "Q2": "consensus.json"}
    return dict(box=box, status="ok" if box is not None else "no_consensus",
                source=key, selected=source.get(key, key) if box is not None else None,
                reason=reason, evidence=log)
