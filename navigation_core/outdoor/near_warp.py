"""F16, independent original near rays checked by the two physical side exposures."""
from collections import Counter
from dataclasses import dataclass

import cv2
import numpy as np

from . import near_backup, near_pair, relief, single, visibility
from . import _near_warp_photo as photo
from ._ranging_geometry import FRESH_NS
from .contracts import Estimate, TargetView


__all__ = ("supplement",)


class _Stop(Exception):
    pass


def _require(test, reason):
    if not test:
        raise _Stop(reason)


def _area(uv):
    if len(uv) < 3:
        return 0.
    return float(cv2.contourArea(cv2.convexHull(uv.astype(np.float32))))


def _rgb_edges(mask, g, image, proof):
    """Count independent, directional colour steps at a measured near footprint.

    Lack of a range, an image boundary, or a globally textured region does not
    count. Compare the aligned colour jump with the fluctuations on both banks.
    """
    color = cv2.resize(image, (256, 256), interpolation=cv2.INTER_AREA)
    color = cv2.cvtColor(cv2.GaussianBlur(color, (3, 3), .85), cv2.COLOR_BGR2Lab).astype(float)
    directions = []
    for axis, along, across in ((1, g.x, g.y), (0, g.y, g.x)):
        for sign in (-1, 1):
            yy, xx = np.indices(mask.shape)
            pos = xx if axis else yy
            sector = abs(along) >= abs(across) if axis else abs(along) > abs(across)
            bank = (mask & g.inside & (along*sign > .22) & (abs(across) < .95)
                    & sector & (pos >= 4) & (pos < 252) & ~np.roll(mask, -sign, axis)
                    & np.roll(mask, sign, axis) & np.roll(mask, 2*sign, axis))
            v, u = np.nonzero(bank)
            def rgb(offset):
                return color[v+sign*offset*(1-axis), u+sign*offset*axis]
            l, r = rgb(-2), rgb(3)
            amplitude = np.linalg.norm(l-r, axis=1)
            near = np.linalg.norm(rgb(-1)-rgb(2), axis=1)
            back = np.maximum(np.linalg.norm(l-rgb(-4), axis=1),
                              np.linalg.norm(r-rgb(4), axis=1))
            strong = (amplitude >= 22.) & (near >= .68*amplitude) & (amplitude >= 1.8*back)
            positions = (v if axis else u)[strong]
            selected = np.unique(positions//3)
            edge = bool(len(selected) >= 5 and strong.sum() >= .45*len(v)
                        and np.ptp(across[bank][strong]) >= .32)
            directions.append(edge)
            proof.append(dict(axis=axis, sign=sign, available=len(v), strong=int(strong.sum()),
                              bins=selected.tolist(), edge=edge))
    return directions


def _native(packet, bgr, proof):
    # The common grid erases every non-finite or out-of-band range *before*
    # fitting planes, choosing neighbours, projecting occluders or counting.
    g = relief._native_grid(packet, proof)
    _require(g is not None, "small_window")
    near = g.z > 0.
    core = (abs(g.x) <= .70) & (abs(g.y) <= .70)
    labels = relief._components(g)
    counts = np.bincount(labels[core])
    order = [int(k) for k in np.argsort(-counts, kind="stable") if k and counts[k] >= 24]
    proof.update(near_inside=int((near & g.inside).sum()), core_counts=[int(counts[k]) for k in order])
    _require(order, "no_near_component")
    _require(len(order) == 1 or counts[order[1]] < .45*counts[order[0]], "competing_components")
    patch = labels == order[0]
    inside = patch & g.inside
    n = int(inside.sum())
    spill = int((patch & ~g.inside).sum())
    proof.update(area=n, spill=spill)
    _require(n >= 200 and spill <= .50*n, "unlocalized_surface")
    kernel = np.ones((3, 3), np.uint8)
    eroded = cv2.erode(inside.astype(np.uint8), kernel,
                       borderType=cv2.BORDER_CONSTANT, borderValue=0).astype(bool)
    median = cv2.medianBlur(g.source.astype(np.float32), 3)
    error = abs(g.source-median)
    clear = eroded & (error <= .010+.006*g.source)
    # Recompute connectivity after erosion. A thin bridge cannot make two
    # separate shapes share support and a foreground boundary.
    rebuilt = near_backup._connected(clear, g.z)
    sizes = np.bincount(rebuilt[core])
    ids = [int(k) for k in np.argsort(-sizes, kind="stable") if k and sizes[k] > 0]
    _require(ids and (len(ids) < 2 or sizes[ids[1]] < .45*sizes[ids[0]]), "broken_interior")
    inner = rebuilt == ids[0]
    _require(inner.sum() >= .5*n, "fragmented_surface")
    slant = g.source[inner]
    noise = float(np.median(error[inner]))
    spread = float(np.ptp(np.percentile(slant, [10, 90])))
    proof.update(noise=noise, spread=spread, retained=int(inner.sum()))
    _require(spread >= max(.012, .008*np.median(slant), 8.*noise)
             and np.median(abs(slant-np.median(slant))) >= .002 and noise <= .010,
             "flat_or_noisy_range")
    rim = g.source[inside & ~eroded]
    _require(len(rim) > 0 and np.mean((rim <= .315) | (rim >= 2.97)) < .50,
             "range_limit")
    z = g.z[inner]
    design = np.column_stack((g.x[inner], g.y[inner], np.ones(len(z))))
    coeff = np.linalg.lstsq(design, 1./z, rcond=None)[0]
    planarity = float(np.percentile(abs(1.-z*(design @ coeff)), 80))
    retained = patch & (cv2.dilate(inner.astype(np.uint8), kernel) != 0)
    banks = relief._cliffs(g, retained)
    color = _rgb_edges(retained, g, bgr, proof.setdefault("color", []))
    proof.update(banks=banks, planarity=planarity)
    # A low-relief display or wall needs measured depth steps. RGB can
    # corroborate curvature, never the empty space beyond a range cutoff.
    _require((banks[0] and banks[1]) or (banks[2] and banks[3]) or
             (planarity >= .035 and sum(a or b for a, b in zip(banks, color)) >= 3),
             "no_local_boundary")
    _require(single._registered(bgr, inner, proof), "misregistered_contour")
    return g, inner


def _beams(view, packet, g, inner, proof):
    rays = relief._latest(view, proof)
    if rays is None:
        return False
    _require(0 <= packet.camera.stamp_ns-rays.stamp <= FRESH_NS, "unsynchronised_laser")
    rays = near_pair._rays(rays)
    _require(rays.origin[2] < g.z[inner].min()-.04, "unsupported_beam_origin")
    positive, negative, seen, bypass, crossed = relief._votes(rays, packet.camera.K, g, inner)
    cells = relief._cells(positive, rays, g)
    opposed = relief._cells(negative, rays, g)
    cells[opposed >= 0] = -1
    proof.update(support=relief._record(positive, rays, cells),
                 opposed=relief._record(negative, rays, opposed),
                 visible=seen, bypass=bypass, crossings=crossed)
    _require(not crossed, "beam_passage")
    _require(len(negative) < 3 and (not len(negative) or len(positive) >= 5*len(negative)),
             "closer_beams")
    uv = np.column_stack(np.nonzero(cells >= 0))
    return len(uv) >= 5 and _area(uv) >= 2.


def _windows(g, inner):
    complete = cv2.erode(inner.astype(np.uint8), np.ones((5, 5), np.uint8),
                         borderType=cv2.BORDER_CONSTANT, borderValue=0)
    v, u = np.nonzero(complete)
    x, y = g.x[v, u], g.y[v, u]
    i = np.floor((x+1.)*6.).astype(int)
    j = np.floor((y+1.)*6.).astype(int)
    cell = i+12*j
    error = (x+1.-(i+.5)/6.)**2+(y+1.-(j+.5)/6.)**2
    order = np.lexsort((u, v, error, cell))
    occupied = np.zeros_like(inner)
    used = set()
    windows = []
    rows = np.arange(256*256).reshape(256, 256)
    for k in order:
        if cell[k] in used:
            continue
        inside = np.s_[v[k]-2:v[k]+3, u[k]-2:u[k]+3]
        if occupied[inside].any():
            continue
        occupied[inside] = True
        used.add(cell[k])
        windows.append(rows[inside].ravel())
    _require(len(windows) >= 8, "few_disjoint_windows")
    return np.asarray(windows)


@dataclass(frozen=True)
class _Warp:
    sign: int
    image: np.ndarray
    xy: np.ndarray
    depth: np.ndarray
    front: np.ndarray


def _project(packet, g, cam, image, sign):
    # Build visibility on ALL real near rays, not merely the accepted
    # component. An off-box foreground sample can still block a side view.
    v, u = np.nonzero(g.z > 0.)
    indices = v*256+u
    xyz = packet.camera.origin+packet.camera.rays(np.column_stack((u, v)))*g.source[v, u, None]
    uv, z = cam.project(xyz)
    xy = np.full((256*256, 2), np.nan)
    depth = np.zeros(256*256)
    xy[indices], depth[indices] = uv, z
    valid = (z > .01) & np.all(uv >= 0., axis=1) & np.all(uv < [cam.width-.5, cam.height-.5], axis=1)
    x, y = np.floor(uv[valid]+.5).astype(int).T
    front = np.full((cam.height, cam.width), np.inf)
    np.minimum.at(front, (y, x), z[valid])
    front = cv2.erode(front, np.ones((3, 3), np.uint8))
    return _Warp(sign, image, xy, depth, front)


def _one(template, ids, target):
    xy, z = target.xy[ids], target.depth[ids]
    if not (np.all(z > .01) and np.all(xy >= 2.) and np.all(xy <= 509.)):
        if np.all(z > .01) and (np.max(xy[:, 0]) < -2. or np.min(xy[:, 0]) > 513.):
            return dict(reason="outside"), None
        return dict(reason="truncated"), None
    x, y = np.floor(xy+.5).astype(int).T
    closer = target.front[y, x] < z-.025-.015*z
    if closer.any():
        return dict(reason="occluded" if closer.all() else "partly_hidden"), None
    if len(set((512*y+x).tolist())) != 25 or np.min(np.diff(xy[:, 0].reshape(5, 5), axis=1)) < .40:
        return dict(reason="folded_patch"), None
    # Even the integer samples read by bilinear interpolation belong to at
    # most one vote on each physical side.
    a, b = np.floor(xy).astype(int).T
    pixels = set((512*b[:, None]+a[:, None]+[0, 1, 512, 513]).ravel().tolist())
    result = photo.verify(template.image, target.image, template.xy[ids], xy, target.sign)
    result.update(centre=xy[12].tolist(), z=float(z[12]))
    return result, pixels


def _photo(view, bgr, others, packet, g, windows, strong, proof):
    try:
        gray, sides = visibility._rig(view.camera, bgr, others)
    except visibility._Stop as e:
        raise _Stop(str(e)) from e
    _require(sides[0][0].stamp_ns != sides[1][0].stamp_ns, "repeated_exposure")
    template = _project(packet, g, view.camera, gray, 0)
    confirmed = np.zeros((2, len(windows)), bool)
    missing = np.zeros_like(confirmed)
    proof["sides"] = []
    for side, (camera, image) in enumerate(sides):
        _require(camera.name == view.camera.name and camera.stamp_ns > packet.camera.stamp_ns,
                 "wrong_side_source")
        baseline = (camera.origin-view.camera.origin) @ view.camera.optical_to_enu
        _require(abs(abs(baseline[0])-.64) <= .015, "wrong_baseline")
        target = _project(packet, g, camera, image, 1 if side == 0 else -1)
        used, reasons, chosen = set(), Counter(), []
        for j, ids in enumerate(windows):
            result, pixels = _one(template, ids, target)
            if result["reason"] == "confirmed":
                if used.intersection(pixels):
                    result = dict(reason="reused_side_pixel")
                else:
                    used.update(pixels)
                    confirmed[side, j] = True
                    chosen.append(dict(index=j, **result))
            if result["reason"] in ("occluded", "outside"):
                missing[side, j] = True
            reasons[result["reason"]] += 1
        proof["sides"].append(dict(stamp_ns=camera.stamp_ns, baseline=baseline.tolist(),
                                   counts=dict(reasons), confirmed=chosen,
                                   occluded_or_outside=np.flatnonzero(missing[side]).tolist()))
    per_side = confirmed.sum(axis=1)
    common = confirmed.all(axis=0)
    joint = windows[common, 12]
    y, x = np.divmod(joint, 256)
    area = _area(np.column_stack((x, y)))
    # Disjoint successes around a missing central strip provide no mutual
    # check. An isolated one-sided patch with an in-frame but failed partner
    # is never support, even when other patches have passed on both sides.
    one_sided = confirmed & missing[::-1]
    eligible = common | one_sided.any(axis=0)
    accepted = np.flatnonzero(eligible)
    certified = confirmed[:, accepted].sum(axis=1)
    bilateral = len(joint) >= 3 and area >= 12. and len(accepted) >= 10 and min(certified) >= 4
    proof.update(qualified=len(accepted), per_side=per_side.tolist(), joint=joint.tolist(),
                 certified=certified.tolist(), joint_area=area)
    if not bilateral:
        # No sparse mixture of incompatible one-sided votes. A whole wing
        # and the current laser must both be independently sufficient.
        side = int(np.argmax(one_sided.sum(axis=1)))
        accepted = np.flatnonzero(one_sided[side])
        _require(strong and len(accepted) >= 8, "weak_independent_support")
    support = windows[accepted, 12]
    v, u = np.divmod(support, 256)
    xy = np.column_stack((g.x[v, u], g.y[v, u]))
    proof.update(support=support.tolist(), count=len(support))
    _require(min(np.ptp(xy, axis=0)) >= .4 and _area(xy) >= .12 and
             (np.max(abs(xy), axis=1) <= .65).sum() >= 3, "narrow_support")
    for mask in confirmed:
        section = windows[accepted[mask[accepted]], 12]
        if len(section) >= 4:
            y, x = np.divmod(section, 256)
            _require(_area(np.column_stack((x, y))) >= 12., "collinear_support")
    proof["basis"] = "two_sides" if bilateral else "laser_and_side"
    return support, xy, common[accepted] if bilateral else np.ones(len(support), bool)


def _select(view, packet, g, support, xy, electable, proof):
    slant = g.source.flat[support]
    radial = np.linalg.norm(xy, axis=1)
    order = np.argsort(slant, kind="stable")
    mass = np.cumsum(np.exp(-radial[order]**2))
    median = slant[order[np.searchsorted(mass, mass[-1]*.5)]]
    score = abs(slant-median)/(.035+.025*median)+.65*radial
    ranking = np.argsort(score, kind="stable")
    # Only a point measured on both wings can be the endpoint of the
    # bilateral path. The laser-and-side route has its own certified support.
    candidates = [int(support[k]) for k in ranking if electable[k] and max(abs(xy[k])) <= .85][:7]
    checks, good = [], []
    for pixel in candidates:
        uv = [pixel % 256, pixel//256]
        p = packet.camera.origin+packet.camera.rays(uv)*float(g.source.flat[pixel])
        note = dict(pixel=uv)
        note["blocked"] = single._occluded(view, p, note)
        checks.append(note)
        if not note["blocked"]:
            good.append((pixel, p))
    proof.update(median=float(median), shortlist=checks)
    _require(len(good) >= max(3., .6*len(candidates)), "covered_surface")
    _require(_area(np.array([[j % 256, j//256] for j, _ in good])) >= 12., "thin_sliver")
    pixel, point = good[0]
    uv = [pixel % 256, pixel//256]
    proof.update(native_pixel=uv, slant_m=float(g.source.flat[pixel]), origin=packet.camera.origin.tolist(),
                 direction=packet.camera.rays(uv).tolist(), endpoint=point.tolist())
    return Estimate(point, None, "near_depth", min(.90, .60+len(support)*.01), len(support),
                    "verified_surface_warp")


def supplement(baseline: Estimate, view: TargetView, bgr, others, depth_view=None, *, evidence=None):
    """Return the unchanged baseline on failure. Only a verified native ray can fill a miss."""
    proof = evidence if evidence is not None else {}
    proof.clear()
    if baseline.surface_enu is not None or view is None:
        proof.update(decision="preserved" if baseline.surface_enu is not None else "no_box")
        return baseline
    try:
        _require(near_backup._aligned(view, depth_view) and depth_view.depth_m is not None,
                 "unaligned_native")
        _require(isinstance(bgr, np.ndarray) and bgr.dtype == np.uint8 and bgr.shape == (512, 512, 3),
                 "invalid_rgb")
        proof.update(depth_ns=depth_view.camera.stamp_ns, central_ns=view.camera.stamp_ns)
        g, inner = _native(depth_view, bgr, proof)
        strong = _beams(view, depth_view, g, inner, proof.setdefault("laser", {}))
        windows = _windows(g, inner)
        proof.update(windows=windows[:, 12].tolist(), strong_laser=strong)
        support, xy, electable = _photo(view, bgr, others, depth_view, g, windows, strong, proof)
        result = _select(view, depth_view, g, support, xy, electable, proof)
    except _Stop as exc:
        proof.update(decision=str(exc))
        return baseline
    proof.update(decision="accepted")
    return result
