"""F5. Verify current laser surfaces by projecting them into two real side exposures.

One pass, no I/O, no learned priors, no image or detector-center preference.
F5R may reselect a representative measured sample within the very same surface.
"""
from dataclasses import dataclass
import math

import cv2
import numpy as np

from . import dense, foreground, parallax
from .contracts import CameraModel, Estimate, TargetView
from ._ranging_geometry import FRESH_NS, Returns, reject


__all__ = ("complete", "estimate")
_GRID = 12


class _Stop(Exception):
    pass


def _need(condition, reason):
    if not condition:
        raise _Stop(reason)


def _count(arr):
    return int(np.count_nonzero(arr))


def _unique(arr):
    return len(np.unique(arr))


def _number(x):
    return round(float(x), 6)


def _gray(cam, image):
    _need(isinstance(image, np.ndarray) and image.dtype == np.uint8 and
          image.shape == (cam.height, cam.width, 3), "invalid_rgb")
    return cv2.GaussianBlur(cv2.cvtColor(image, cv2.COLOR_BGR2GRAY), (3, 3), .6)


def _rig(cam, bgr, others):
    _need(isinstance(others, (tuple, list)) and len(others) == 2, "need_two_views")
    gray = _gray(cam, bgr)
    sides = {}
    for packet in others:
        _need(isinstance(packet, (tuple, list)) and len(packet) == 2, "invalid_side")
        side, image = packet
        _need(isinstance(side, CameraModel) and side.stamp_ns > cam.stamp_ns and
              (side.width, side.height) == (cam.width, cam.height), "invalid_side_camera")
        delta = cam.optical_to_enu.T @ (side.origin-cam.origin)
        _need(.05 <= abs(delta[0]) <= 1.5 and np.linalg.norm(delta[1:]) <= .001 and
              np.linalg.norm(cam.optical_to_enu-side.optical_to_enu) <= .0006 and
              np.allclose(cam.K, side.K, atol=1.e-4, rtol=0.), "unrectified_rig")
        sign = int(np.sign(delta[0]))
        other = _gray(side, image)
        _need(other.std() > 2. and not np.array_equal(gray, other), "uninformative_view")
        sides[sign] = side, other
    _need(set(sides) == {-1, 1} and not np.array_equal(sides[-1][1], sides[1][1]),
          "need_opposite_views")
    return gray, (sides[-1], sides[1])


@dataclass(frozen=True)
class _Projection:
    uv: np.ndarray
    z: np.ndarray
    winner: np.ndarray


def _buffer(cam, xyz):
    """Z buffer the complete latest sweep, including rays outside the detection."""
    uv, z = cam.project(xyz)
    valid = (np.isfinite(z) & (z > 0.) & np.all(uv >= 0., axis=1) &
             np.all(uv < [cam.width, cam.height], axis=1))
    ids = np.flatnonzero(valid)
    u, v = np.floor(uv[ids]).astype(int).T
    pixel = v * cam.width + u
    order = np.lexsort((uv[ids, 1], uv[ids, 0], z[ids], pixel))
    first = order[np.unique(pixel[order], return_index=True)[1]]
    winner = np.full((cam.height, cam.width), -1, dtype=int)
    winner[v[first], u[first]] = ids[first]
    return _Projection(uv, z, winner)


def _points(view, xyz, primary, age):
    cam = view.camera
    lo, hi = np.array(view.box).reshape(2, 2)*[cam.width/1000., cam.height/1000.]
    extent = hi-lo
    _need(min(extent) >= 5., "small_detection")
    border = np.maximum(.65*extent, 16.)
    ids = primary.winner[primary.winner >= 0]
    uv = primary.uv[ids]
    ids = ids[np.all((uv >= lo-border) & (uv < hi+border), axis=1)]
    uv = primary.uv[ids]
    relative = 2.*(uv-lo)/extent - 1.
    return Returns(xyz[ids], uv, relative, primary.z[ids], np.full(len(ids), age), ids)


def _graph(cam, origin, p):
    """Delaunay neighbours in the image, split by measured laser-ray inclination."""
    pixel = np.floor(p.uv).astype(int)
    lookup = np.full((cam.height, cam.width), -1, dtype=int)
    lookup[pixel[:, 1], pixel[:, 0]] = np.arange(len(pixel))
    mesh = cv2.Subdiv2D((0, 0, cam.width, cam.height))
    mesh.insert(pixel.astype(np.float32))
    triangles = np.rint(np.asarray(mesh.getTriangleList()).reshape(-1, 3, 2)).astype(int)
    _need(len(triangles), "no_surface_graph")
    u, v = triangles.transpose(2, 0, 1)
    faces = lookup[v, u]
    edges = np.vstack((faces[:, [0, 1]], faces[:, [1, 2]], faces[:, [2, 0]]))
    edges = np.unique(np.sort(edges, axis=1), axis=0)
    edges = edges[edges[:, 0] >= 0]
    rays = p.xyz.astype(float)-origin
    distance = np.linalg.norm(rays, axis=1)
    _need(np.all(distance > .01), "invalid_scan_origin")
    direction = rays / distance[:, None]
    i, j = edges.T
    cosine = np.sum(direction[i]*direction[j], axis=1).clip(-1., 1.)
    sine = np.sqrt(np.maximum(0., 1.-cosine*cosine))
    far = np.maximum(distance[i], distance[j])
    near = np.minimum(distance[i], distance[j])
    angle = np.arctan2(near*sine, np.maximum(0., far-near*cosine-.015))
    # Long Delaunay edges across missing beams are never evidence of continuity.
    connect = ((cosine >= math.cos(.047)) & (angle >= math.radians(22.)) &
               (far-near <= .055+.055*near))
    local = cosine >= math.cos(.095)
    return edges[local], connect[local]


def _groups(n, eligible, edges, connect):
    links = [[] for _ in range(n)]
    for i, j in edges[connect & eligible[edges].all(axis=1)]:
        links[i].append(j)
        links[j].append(i)
    visited = np.zeros(n, bool)
    for seed in np.flatnonzero(eligible):
        if visited[seed]:
            continue
        visited[seed] = True
        ids = [seed]
        for i in ids:
            for j in links[i]:
                if not visited[j]:
                    visited[j] = True
                    ids.append(j)
        if len(ids) >= 8:
            yield np.array(ids, dtype=int)


def _cells(xy, size=_GRID):
    bins = np.floor((xy+1.) * (.5*size)).astype(int).clip(0, size-1)
    return bins[:, 1]*size + bins[:, 0]


def _footprint(cells):
    bins = np.unique(cells)
    if len(bins) < 3:
        return 0., 0.
    uv = np.column_stack((bins % _GRID, bins // _GRID)).astype(np.float32)
    area = cv2.contourArea(cv2.convexHull(uv)) / (_GRID*_GRID)
    return area, min(np.ptp(uv, axis=0))/_GRID


def _contrast(p, ids, planes, edges, connect, cells, record):
    """Locate a measured foreground break. Missing rays provide no contrast."""
    here = np.zeros(len(p.z), bool)
    here[ids] = True
    cross = here[edges[:, 0]] ^ here[edges[:, 1]]
    i, j = edges[cross].T
    own, exterior = np.where(here[i], i, j), np.where(here[i], j, i)
    gap = p.z[exterior] - p.z[own]
    farther = gap > .09 + .04*p.z[own]
    close = gap < -.09 - .04*p.z[own]
    far_cells = _unique(cells[own[farther]])
    occupied = _unique(cells[ids])
    spill = _unique(cells[own[connect[cross]]])
    behind = False
    if len(planes):
        rel = foreground._design(p.take(ids)) @ planes.T
        behind = bool(np.any(np.mean((rel > 0.) & (rel < .94), axis=0) >= .65))
    record.update(far_cells=far_cells, closer_cells=_unique(cells[own[close]]),
                  continuing_cells=spill, ring_behind=behind)
    if spill >= max(4, .35*occupied) and spill > far_cells:
        return False
    if far_cells >= 3 or (behind and far_cells >= 1):
        return True
    # An independently measured exterior plane is also informative when the
    # true depth step leaves a gap in the sparse laser's angular sampling.
    return behind and occupied >= 12 and spill <= .1*occupied


def _sum5(data):
    """Sum each 5x5 window of a batch of height-5 strips."""
    cols = data.sum(axis=1, dtype=np.float64)
    return cv2.boxFilter(cols, -1, (5, 1), normalize=False)[:, 2:-2]


def _competitor(image, first, p, q, seed):
    """Maximum ZNCC on the entire positive-disparity line, outside the LK peak.

    With fixed y, a mean-centred patch at fractional x is a linear combination
    of adjacent centred patches A, B. Check both endpoints and the only possible
    interior maximum of dot(template, patch) / norm(patch) in each interval.
    Batching keeps temporary memory independent of the number of laser returns.
    """
    width = image.shape[1]
    x = np.arange(2, width-3, dtype=float)[None, :]
    best = np.full(len(q), -1.)
    for start in range(0, len(q), 64):
        batch = slice(start, start+64)
        origin, peak = p[batch, :1], q[batch, :1]
        positive = seed[batch, :1] > origin
        # Clip each integer interval [x,x+1] to the admissible x extent.
        lo = np.maximum(0., np.where(positive, origin, 2.)-x)
        hi = np.minimum(1., np.where(positive, width-3., origin)-x)
        lo = np.where(x >= peak, np.maximum(lo, peak+3.-x), lo)
        hi = np.where(x < peak, np.minimum(hi, peak-3.-x), hi)
        valid = lo <= hi
        # Vertical interpolation is shared across this ray's full search.
        y = q[batch, 1]
        row = np.floor(y).astype(int)
        rows = row[:, None]+np.arange(-2, 3)
        strip = image[rows].astype(np.float32)
        strip += (y-row.astype(np.float32))[:, None, None]*(image[rows+1]-strip)
        strip -= 128.
        template = first[batch].reshape(-1, 5, 5)
        dot = sum(np.einsum("nyx,ny->nx", strip[:, :, i:i+width-4], template[:, :, i])
                  for i in range(5))
        sums = _sum5(strip)
        norm2 = np.maximum(0., _sum5(strip*strip) - sums*sums/25.)
        ab = _sum5(strip[:, :, 1:]*strip[:, :, :-1]) - sums[:, 1:]*sums[:, :-1]/25.
        aa, bb, da, db = norm2[:, :-1], norm2[:, 1:], dot[:, :-1], dot[:, 1:]
        rise, fall = db*aa-da*ab, da*bb-db*ab
        interior = (rise > 0.) & (fall > 0.)
        optimum = np.divide(rise, rise+fall, out=np.zeros_like(rise), where=interior)
        for t, use in ((lo, valid), (hi, valid),
                       (optimum, valid & interior & (optimum > lo) & (optimum < hi))):
            u = 1.-t
            power = u*u*aa + 2.*u*t*ab + t*t*bb
            score = (u*da+t*db)/np.sqrt(np.maximum(power, 1.))
            best[batch] = np.maximum(best[batch], np.where(use, score, -1.).max(axis=1))
    return best.clip(-1., 1.)


def _match(a, b, p, seed):
    """Subpixel bidirectional tracking initialized by actual projected 3-D rays."""
    p = np.ascontiguousarray(p, dtype=np.float32)
    seed = np.ascontiguousarray(seed, dtype=np.float32)
    opts = dict(winSize=(9, 9), maxLevel=0, flags=cv2.OPTFLOW_USE_INITIAL_FLOW,
                criteria=(cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 25, .005))
    q, ok, error = cv2.calcOpticalFlowPyrLK(a, b, p, seed.copy(), **opts)
    back, valid, cost = cv2.calcOpticalFlowPyrLK(b, a, q, p.copy(), **opts)
    cycle = np.linalg.norm(p-back, axis=1)
    disparity = np.abs(seed[:, 0]-p[:, 0])
    first, sd0 = parallax._patches(a, p)
    match, sd1 = parallax._patches(b, q)
    ncc = np.sum(first*match, axis=1)
    good = ((ok[:, 0] == 1) & (valid[:, 0] == 1) & (error[:, 0] <= 30.) & (cost[:, 0] <= 30.) &
            (cycle <= .55) & (disparity > np.maximum(.75, 3.*cycle)) &
            (np.abs(q[:, 1]-seed[:, 1]) <= .7) &
            (np.linalg.norm(q-seed, axis=1) <= np.minimum(1.5, .45+.15*disparity)) &
            (np.minimum(sd0, sd1) >= 3.) & (ncc >= .75) & parallax._in_image(q, b, 4))
    # A repeated texture can cycle perfectly at the wrong disparity, even
    # when its repeat interval is long or fractional.
    use = np.flatnonzero(good)
    rival = np.full(len(p), -1.)
    rival[use] = _competitor(b, first[use], p[use], q[use], seed[use])
    ambiguous = good & (rival >= ncc-.035)
    return good & ~ambiguous, q, ncc, cycle, rival, _count(ambiguous)


@dataclass(frozen=True)
class _Side:
    good: np.ndarray
    blocked: np.ndarray
    visible: np.ndarray
    occ_row: np.ndarray
    ncc: np.ndarray
    cycle: np.ndarray
    rival: np.ndarray


def _side(gray, image, projection, p, ids, record):
    rows, uv = p.row[ids], p.uv[ids]
    predicted, z = projection.uv[rows], projection.z[rows]
    valid = (parallax._in_image(uv, gray, 5) & parallax._in_image(predicted, image, 5) & (z > 0.))
    u, v = np.floor(predicted[valid]).astype(int).T
    nearest = np.full(len(rows), -1, dtype=int)
    nearest[valid] = projection.winner[v, u]
    blocked = valid & (nearest >= 0) & (projection.z[nearest] < z-.08-.04*z)
    # One measured occluder can verify at most one hidden endpoint.
    occupied = np.flatnonzero(blocked)
    first = np.unique(nearest[occupied], return_index=True)[1]
    blocked[:] = False
    blocked[occupied[first]] = True
    exposed = valid & (nearest == rows)
    visible = np.flatnonzero(exposed)
    good = np.zeros(len(rows), bool)
    ncc, cycle = np.zeros(len(rows)), np.zeros(len(rows))
    rival, ambiguous = np.full(len(rows), -1.), 0
    if len(visible):
        accepted, q, score, error, alternate, ambiguous = _match(
            gray, image, uv[visible], predicted[visible])
        ncc[visible], cycle[visible], rival[visible] = score, error, alternate
        passed = np.flatnonzero(accepted)
        # A repeated textured endpoint in the side image also gets only one vote.
        x, y = np.floor(q[passed]).astype(int).T
        pixel = y*image.shape[1] + x
        order = np.lexsort((error[passed], -score[passed], pixel))
        chosen = order[np.unique(pixel[order], return_index=True)[1]]
        good[visible[passed[chosen]]] = True
    record.update(in_frame=_count(valid), matched=_count(good), occluded=_count(blocked),
                  ambiguous=ambiguous,
                  visible=len(visible), unverified=len(visible)-_count(good))
    return _Side(good, blocked, exposed, nearest, ncc, cycle, rival)


def _representatives(p, ids, texture):
    # Bound the tracking cost on very large objects. Pick by observed local
    # texture within each small footprint, independently of any side matches.
    fine = _cells(p.xy[ids], 4*_GRID)
    x, y = np.floor(p.uv[ids]).astype(int).T
    order = np.lexsort((x, y, -texture[y, x], fine))
    return ids[order[np.unique(fine[order], return_index=True)[1]]]


def _median(ranges, cells):
    # Each occupied detector cell contributes equally, regardless of density.
    order = np.argsort(cells, kind="stable")
    splits = np.flatnonzero(np.diff(cells[order])) + 1
    return float(np.median([np.median(block) for block in np.split(ranges[order], splits)]))


@dataclass(frozen=True)
class _Candidate:
    score: float
    surface: tuple
    support: int
    median: float
    detail: dict


def _evaluate(cam, p, ids, cells, gray, texture, views, record, refine, full_median):
    tracks = _representatives(p, ids, texture)
    bins = cells[tracks]
    record.update(left={}, right={}, tested=len(tracks))
    left, right = [_side(gray, image, proj, p, tracks, record[name])
                   for (image, proj), name in zip(views, ("left", "right"))]
    common = left.good & right.good
    dual = _unique(bins[common])
    left_only = left.good & right.blocked
    right_only = right.good & left.blocked
    opportunity = left.visible & right.visible
    # Isolated accidental peaks become likely when thousands of rays are
    # tested. Count both independent spatial cells and the fraction of
    # eligible trials, including every unsuccessful visible trial.
    # A few unique edge pixels cannot overrule a mostly ambiguous texture.
    left_ok = _count(left.good) >= max(4, .08*_count(left.visible), record["left"]["ambiguous"]+1)
    right_ok = _count(right.good) >= max(4, .08*_count(right.visible), record["right"]["ambiguous"]+1)
    paired = left_ok and right_ok and _count(common) >= max(3, .03*_count(opportunity))
    record.update(dual_cells=dual, left_cells=_unique(bins[left.good]),
                  right_cells=_unique(bins[right.good]),
                  dual_trials=_count(opportunity), dual_passed=_count(common),
                  left_only_cells=_unique(bins[left_only]), right_only_cells=_unique(bins[right_only]))
    # Never treat truncation, blank pixels, or a failed match as occlusion.
    if refine:
        _need(paired and dual >= 8, "insufficient_refinement_tracks")
        use = common
    elif paired and dual >= 3 and min(record["left_cells"], record["right_cells"]) >= 4:
        use = common
    else:
        use = left_only if record["left_only_cells"] > record["right_only_cells"] else right_only
        _need(left_ok if use is left_only else right_ok, "weak_side_support")
        _need(_unique(bins[use]) >= 8, "insufficient_visible_matches")
    area, span = _footprint(bins[use])
    record.update(supported_area=_number(area), supported_span=_number(span))
    strong = refine or use is not common
    _need(area >= (.05 if strong else .012) and span >= (.25 if strong else .16),
          "concentrated_matches")
    supported = tracks[use]
    verified = np.linalg.norm(p.xyz[supported]-cam.origin, axis=1)
    median = _median(verified, bins[use])
    record.update(area_median_m=_number(full_median), verified_median_m=_number(median))
    _need(abs(full_median-median) <= .12+.055*full_median, "partial_surface_disagreement")
    # The estimate must be a measured latest return with independently verified
    # visibility. Do not interpolate points on a ray or between layers.
    order = np.lexsort((p.uv[supported, 0], p.uv[supported, 1], abs(verified-full_median)))
    selected = int(order[0])
    _need(abs(verified[selected]-full_median) <= .075+.035*full_median, "gap_at_median")
    at = np.flatnonzero(use)[selected]
    row = int(p.row[supported[selected]])
    votes = _unique(bins[use])
    score = (.28 + .22*min(1., votes/16.) + .15*min(1., area/.20)
             + .12*min(1., dual/8.) + .12*min(1., record["occupied_cells"]/36.))
    unique = np.unique(bins[use][order], return_index=True)[1]
    witness = supported[order[unique]]
    record.update(row=row, confirmed_cells=votes, quality=_number(score),
                  support_rows=p.row[witness].tolist())
    for result, name in ((left, "left"), (right, "right")):
        if result.good[at]:
            record[name].update(selected="matched", ncc=_number(result.ncc[at]),
                                rival_ncc=_number(result.rival[at]),
                                cycle_px=_number(result.cycle[at]))
        else:
            record[name].update(selected="occluded", occluder_row=int(result.occ_row[at]))
    return _Candidate(float(score), tuple(map(float, p.xyz[supported[selected]])), votes,
                      full_median, record)


def _select(view, bgr, others, base, proof):
    _need(isinstance(view, TargetView) and isinstance(view.camera, CameraModel), "invalid_view")
    _need(view.scans, "no_scan")
    cam, scan = view.camera, view.scans[-1]
    age = cam.stamp_ns-scan.stamp_ns
    proof.update(scan_ns=scan.stamp_ns, age_ns=age, input_points=len(scan.points_enu))
    _need(0 <= age <= FRESH_NS, "stale_scan")
    _need(len(scan.points_enu) >= 8, "sparse_scan")
    gray, sides = _rig(cam, bgr, others)
    proof["side_ns"] = [other.stamp_ns for other, _ in sides]
    primary = _buffer(cam, scan.points_enu)
    views = [(image, _buffer(other, scan.points_enu)) for other, image in sides]
    p = _points(view, scan.points_enu, primary, age)
    inside = p.inside()
    proof.update(primary_pixels=_count(primary.winner >= 0), in_box_pixels=_count(inside),
                 exterior_pixels=_count(~inside))
    _need(_count(inside) >= 8, "sparse_detection")
    planes = foreground._planes(p.take(~inside))
    residual = abs(foreground._design(p) @ planes.T - 1.)
    on_plane = (residual <= .018 + .07/p.z[:, None]).any(axis=1)
    eligible = inside & ~on_plane
    proof.update(outer_planes=len(planes), removed_plane_pixels=_count(inside & on_plane))
    _need(_count(eligible) >= 8, "background_continuation")
    edges, connect = _graph(cam, scan.origin, p)
    cells = _cells(p.xy)
    texture = cv2.cornerMinEigenVal(gray, 5)
    refine = base.surface_enu is not None
    baseline = np.all(p.xyz == base.surface_enu, axis=1) if refine else None
    if refine:
        _need(np.any(eligible & baseline), "baseline_not_current_foreground")
    choices = []
    measured = []
    for ids in _groups(len(p.z), eligible, edges, connect):
        count = _unique(cells[ids])
        area, span = _footprint(cells[ids])
        if count < 6 or area < .035 or span < .24:
            continue
        record = dict(pixels=len(ids), occupied_cells=count, area=_number(area), span=_number(span))
        proof["components"].append(record)
        if not _contrast(p, ids, planes, edges, connect, cells, record):
            record["reason"] = "no_foreground_break"
            continue
        # A nearer laser component with weak texture still obstructs a more
        # distant component. Its failed image matching cannot clear the view.
        distance = _median(np.linalg.norm(p.xyz[ids]-cam.origin, axis=1), cells[ids])
        record["area_median_m"] = _number(distance)
        measured.append((distance, record))
        same = bool(refine and np.any(baseline[ids]))
        record["contains_baseline"] = same
        if same:
            record["baseline_row"] = int(p.row[ids][baseline[ids]][0])
        try:
            item = _evaluate(cam, p, ids, cells, gray, texture, views, record, same, distance)
        except _Stop as exc:
            record["reason"] = str(exc)
            continue
        record["reason"] = "verified"
        choices.append(item)
    _need(choices, "no_verified_component")
    choices.sort(key=lambda x: -x.score)
    winner = choices[0]
    for competitor in choices[1:]:
        if winner.score-competitor.score < .12 or competitor.median < winner.median:
            raise _Stop("competing_visible_surfaces")
    for distance, detail in measured:
        if (detail is not winner.detail and distance < winner.median-.12-.055*winner.median
                and detail["occupied_cells"] >= .25*winner.detail["occupied_cells"]):
            raise _Stop("nearer_measured_component")
    if refine:
        _need(winner.detail["contains_baseline"], "different_component")
        old, new = base.range_m(cam), math.dist(winner.surface, cam.origin)
        _need(abs(old-winner.median) > abs(new-winner.median)+.06, "baseline_representative")
    proof.update(selected_row=winner.detail["row"])
    return Estimate(winner.surface, None, "lidar", winner.score, winner.support,
                    "visibility_same_surface" if refine else "visibility_verified_lidar")


def complete(view, bgr, others, base: Estimate, *, refine=False, evidence=None) -> Estimate:
    """F5 preserves every F4 output. F5R also checks existing same-scan laser hits."""
    proof = dict(kind="F5R" if refine else "F5", components=[])
    result = base
    if base.surface_enu is not None and (not refine or base.source != "lidar" or base.center_enu is not None):
        proof["decision"] = "preserved"
    else:
        try:
            result = _select(view, bgr, others, base, proof)
            proof["decision"] = result.reason
        except (_Stop, cv2.error, ValueError, TypeError, IndexError, np.linalg.LinAlgError) as exc:
            reason = str(exc) if isinstance(exc, _Stop) else "invalid_visibility_input"
            proof["decision"] = reason
            if base.surface_enu is None:
                result = reject("F4:" + base.reason + "|visibility:" + reason, source="lidar+rgb_visibility")
    if evidence is not None:
        evidence.clear()
        evidence.update(proof)
    return result


def estimate(view, bgr, others, *, refine=False, evidence=None) -> Estimate:
    """Run the unchanged F4 once, then perform one independent visibility test."""
    try:
        _need(isinstance(view, TargetView) and isinstance(view.camera, CameraModel), "invalid_view")
        base = dense.estimate(view, bgr, others)
    except (_Stop, AttributeError, cv2.error, ValueError, TypeError, IndexError, np.linalg.LinAlgError):
        if evidence is not None:
            evidence.clear()
            evidence.update(kind="F5R" if refine else "F5", components=[], decision="invalid_f4_input")
        return reject("invalid_f4_input", source="lidar+rgb_visibility")
    return complete(view, bgr, others, base, refine=refine, evidence=evidence)
