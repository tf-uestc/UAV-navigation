"""F6: a bounded additional measurement for an abstaining stereo/laser detector.

The caller supplies only raw sensor observations. Physical motion, its safety
and the independently selected viewing pose are deliberately out of scope.
"""
from itertools import product

import numpy as np

from .contracts import TargetView
from ._ranging_geometry import project, hit, reject
from .foreground import _design, _planes, estimate as foreground


def _prior(camera, box, xyz):
    uv, z = camera.project(np.asarray(xyz))
    ok = ((z > 0.) & (uv[..., 0] >= 0.) & (uv[..., 1] >= 0.) &
          (uv[..., 0] < camera.width) & (uv[..., 1] < camera.height))
    if box is None:
        return ok, np.zeros_like(uv)
    a, b = np.asarray(box).reshape(2, 2) * [camera.width / 1000., camera.height / 1000.]
    half = (b - a) * .5
    rel = (uv - (a+b)*.5) / np.maximum(half, 1.e-6)
    return ok & np.all(np.abs(uv - (a+b)*.5) <= half + np.maximum(.22*half, 3.), axis=-1), rel


def _front(points, width):
    """A direction contributes its closest hit once, regardless of scan row order."""
    u, v = np.floor(points.uv).astype(np.int64).T
    key = v * width + u
    order = np.lexsort((points.uv[:, 1], points.uv[:, 0], points.z, key))
    return points.take(order[np.r_[True, np.diff(key[order]) != 0]])


def _connected(points, cam):
    """Connected components with a direct angular and optical-depth check."""
    scale = np.array([cam.width, cam.height]) / 512.
    uv = points.uv / (10. * scale)
    cells = {}
    keys = [tuple(map(int, p)) for p in np.floor(uv)]
    for i, key in enumerate(keys):
        cells.setdefault(key, set()).add(i)
    for i, key in enumerate(keys):
        if i not in cells[key]:
            continue
        cells[key].remove(i)
        ids = [i]
        for left in ids:
            x, y = keys[left]
            for dx, dy in product((-1, 0, 1), repeat=2):
                bucket = cells.get((x+dx, y+dy))
                if not bucket:
                    continue
                for right in sorted(bucket):
                    if (np.linalg.norm(uv[left]-uv[right]) <= 1. and
                            np.linalg.norm(points.xy[left]-points.xy[right]) <= .38 and
                            abs(points.z[left]-points.z[right]) <=
                            .10 + .018*min(points.z[left],points.z[right])):
                        bucket.remove(right)
                        ids.append(right)
        if len(ids) >= 5:
            yield np.array(sorted(ids))


def recover(initial_camera, initial_box, current: TargetView, votes, *, evidence):
    """Return a real latest scan point only. There is no guessed fallback range."""
    cam = current.camera
    evidence.clear()
    if initial_box is not None:
        TargetView(initial_camera, tuple(initial_box), ())
    if (cam.stamp_ns <= initial_camera.stamp_ns or not current.scans or
            current.scans[-1].stamp_ns <= initial_camera.stamp_ns or
            np.linalg.norm(cam.origin - initial_camera.origin) < .25):
        return reject("invalid_reobservation")
    if type(votes) is not int or not 1 <= votes <= 6:
        return reject("no_detection_support")
    if initial_box is None and votes < 2:
        return reject("unsupported_new_target")
    # Never use an older completed surface as a substitute for a new measurement.
    latest = TargetView(cam, current.box, (current.scans[-1],))
    points, why = project(latest)
    if points is None:
        return reject(why)
    points = _front(points, cam.width)
    margin, rel = _prior(initial_camera, initial_box, points.xyz)
    candidates = margin & points.inside()
    if not candidates.any():
        return reject("disjoint_frusta")
    evidence.update(scan_ns=latest.scans[-1].stamp_ns, views=votes,
                    unique_pixels=len(points.z), shared=int(candidates.sum()))
    # First attempt the independently tested foreground method. Only the newest
    # physical hit may be accepted, with its own line of sight in the first view.
    fg = foreground(latest)
    evidence["foreground"] = fg.reason
    if fg.surface_enu is not None:
        same = candidates & np.all(points.xyz == np.asarray(fg.surface_enu), axis=1)
        if same.any():
            pos = int(np.flatnonzero(same)[0])
            evidence.update(selected_row=int(points.row[pos]), method="foreground")
            return fg
        return reject("foreground_not_in_both_views")
    if fg.reason in ("background_continuation", "ambiguous_foreground",
                     "incoherent_surface", "no_current_background"):
        return reject(fg.reason, fg.support)
    if votes < 2 or initial_box is None:
        return reject("weak_shared_geometry")
    # Require independent angular support in the two *measured* views. Neither
    # image is used to invent a distance from a class size or nominal altitude.
    c = np.flatnonzero(candidates)
    if len(c) < 5:
        return reject("sparse_shared_geometry", len(c))
    ring = points.take(~points.inside())
    if len(ring.z) < 6:
        return reject("missing_collar")
    planes = _planes(ring)
    # A sloping road can produce both "near" and "far" points in the
    # collar. Test continuation in inverse optical depth, not raw Z alone.
    same_plane = (np.abs(_design(points.take(c)) @ planes.T - 1.) <=
                  .024 + .09 / points.z[c, None]).any(axis=1)
    evidence["plane_continuation"] = int(same_plane.sum())
    if same_plane.mean() >= .25:
        return reject("shared_background_continuation")
    c = c[~same_plane]
    if len(c) < 5:
        return reject("insufficient_foreground")
    primary = np.linalg.norm(rel[c], axis=1)
    secondary = np.linalg.norm(points.xy[c], axis=1)
    weights = np.exp(-1.75 * (primary**2 + secondary**2))
    if not weights.sum() > 1.e-8:
        return reject("peripheral_reobservation")
    groups = []
    for j in _connected(points.take(c),cam):
        lo, med, hi = np.percentile(points.z[c[j]], [10, 50, 90])
        share = float(weights[j].sum() / weights.sum())
        if len(j) < 5 or share < .7 or hi-lo > .18 + .11*med:
            continue
        if np.min(primary[j]) > .82 or np.min(secondary[j]) > .60:
            continue
        # Reject edge strips, grazing lines, duplicated hits and a flat
        # surrounding background extending through the proposed rectangle.
        spread = np.linalg.eigvalsh(np.cov(points.xy[c[j]].T))
        if spread[0] < .0064:
            continue
        outer = np.flatnonzero(~points.inside())
        same = np.abs(points.z[outer]-med) < .09 + .027*med
        behind = points.z[outer] > med + .18 + .04*med
        if not len(outer) or np.count_nonzero(behind) < 3 or same.mean() >= .52:
            continue
        if np.sum(weights[points.z[c] < lo - .12 - .02*lo]) > .10*weights.sum():
            continue
        penalty = (.5*primary[j] + secondary[j] +
                   .3*np.abs(points.z[c[j]]-med)/(.12+.035*med))
        best = int(c[j[np.argmin(penalty)]])
        groups.append((best, len(j), share, med, sorted(map(int, points.row[c[j]]))))
    if len(groups) != 1:
        return reject("ambiguous_shared_geometry", len(c))
    best, count, share, med, rows = groups[0]
    evidence.update(selected_row=int(points.row[best]), method="shared_frustum",
                    supporting_rows=rows, mass=share, median_z_m=float(med))
    return hit(points.xyz[best], min(.85, share), count)
