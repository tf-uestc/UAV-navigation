"""F12L / F12. Separate surfaces at the scanner and test visibility at the eye."""
from dataclasses import dataclass, replace

import cv2
import numpy as np

from . import _beam_color, _beam_graph as bg, foreground, frustum, near_backup, near_pair, relief, single
from ._beam_graph import Reject, require
from ._ranging_geometry import box_pixels, reject
from .contracts import Estimate, TargetView


__all__ = ("laser", "supplement", "estimate")
_BLOCK = ("occluded_surface", "competing_surfaces", "invalid_view", "invalid_geometry")


@dataclass(frozen=True)
class _Face:
    ids: np.ndarray
    reps: np.ndarray
    candidates: np.ndarray
    score: float
    mass: float
    median: float
    blocked: bool
    record: dict


def _representatives(view, graph, ids, cells, record):
    p = graph.p
    slant = np.linalg.norm(p.xyz[ids]-view.camera.origin, axis=1)
    order = np.lexsort((p.uv[ids, 1], p.uv[ids, 0], slant, cells[ids]))
    _, begin, count = np.unique(cells[ids][order], return_index=True, return_counts=True)
    index = order[begin+(count-1)//2]
    reps = ids[index]
    require(len(reps) >= 3, "few_cells")
    radius = np.linalg.norm(p.xy[reps], axis=1)
    weight = np.exp(-1.4*radius**2)
    distance = slant[index]
    sort = np.argsort(distance, kind="stable")
    cumulative = np.cumsum(weight[sort])
    m = float(distance[sort[np.searchsorted(cumulative, .5*cumulative[-1])]])
    residual = abs(distance-m)/(.10+.09*m)
    eligible = np.flatnonzero((np.max(abs(p.xy[reps]), axis=1) <= .88) & (residual <= 1.))
    costs = residual+.35*radius
    rank = eligible[np.lexsort((p.uv[reps[eligible], 1], p.uv[reps[eligible], 0], costs[eligible]))]
    front = reps[rank[:11]]
    record.update(rows=p.row[reps].tolist(), cells=cells[reps].tolist(), median_m=m,
                  weights=weight.tolist(), shortlist=p.row[front].tolist())
    return reps, front, m, float(weight.sum())


def _banks(graph, contact, owner, member, cells, record):
    """Assign two-ended boundary votes. Detect alternating layers at the laser, not the eye."""
    front, back, claimant = contact
    valid = member[front] & ~member[back]
    f, b = front[valid], back[valid]
    # A rear ray with genuine front neighbours on opposite sides in the
    # scanner tangent plane is evidence of a local hole. A physically
    # separate bank can overlap optically without such an alternation.
    pierced = []
    if len(b):
        vec = graph.xy[f]-graph.xy[b]
        angle = np.arctan2(vec[:, 1], vec[:, 0])
        order = np.lexsort((angle, b))
        rows, start, count = np.unique(b[order], return_index=True, return_counts=True)
        for j in np.flatnonzero(count >= 2):
            theta = angle[order[start[j]:start[j]+count[j]]]
            if np.diff(np.r_[theta, theta[0]+2.*np.pi]).max() <= np.pi+.38:
                pierced.append(int(rows[j]))
    record.update(pierced=graph.p.row[pierced].tolist(), jump_count=len(b))
    require(len(pierced) < max(3., .16*(member.sum()+len(pierced))), "interleaved_beams")
    valid &= (claimant == owner) & ~np.isin(back, pierced)
    f, b = front[valid], back[valid]
    dist = np.linalg.norm(graph.xy[f]-graph.xy[b], axis=1)
    used, outside, pairs = set(), set(), []
    for j in np.argsort(dist, kind="stable"):
        cell = cells[f[j]]
        if cell not in used and b[j] not in outside:
            used.add(cell)
            outside.add(b[j])
            pairs.append((f[j], b[j]))
    a, b = np.asarray(pairs, int).reshape(-1, 2).T
    record.update(boundary_rows=np.column_stack((graph.p.row[a], graph.p.row[b])).tolist())
    return a, b


def _evaluate(view, graph, contact, group, ids, cells, regions, clipped, record):
    p = graph.p
    xy = p.xy[ids]
    span = np.ptp(xy, axis=0)
    area = cv2.contourArea(cv2.convexHull(xy.astype(np.float32)))/4.
    record.update(size=len(ids), area=area)
    require(area >= .003 and min(span) >= .065 and np.abs(xy).max(axis=1).min() <= .72,
            "thin_or_peripheral")
    reps, shortlist, median, mass = _representatives(view, graph, ids, cells, record)
    member = np.zeros(len(p.row), bool)
    member[ids] = True
    a, b = _banks(graph, contact, group, member, cells, record)
    i, j = graph.edges.T
    across = member[i] ^ member[j]
    inner, outer = np.where(member[i], i, j), np.where(member[i], j, i)
    leaks = (across & graph.link & ~p.inside()[outer] & ~clipped[foreground._side(p.xy[outer])])
    spill = len(np.unique(cells[inner[leaks]]))
    # Erode the measured component by one *observed* angular boundary.
    # Missing neighbours have no sign and cannot vote for or against it.
    rim = inner[across & graph.jumps]
    degree = np.bincount(graph.edges[graph.link & member[i] & member[j]].ravel(), minlength=len(p.row))
    internal = ids[(degree[ids] >= 2) & ~np.isin(ids, rim)]
    record.update(leak=spill, interior=len(internal))
    require(spill < max(3., .28*len(reps)) or len(a) > 1.5*spill, "surface_continues")
    extent = float(np.linalg.norm(np.ptp(p.xy[a], axis=0))) if len(a) else 0.
    distinct = len(np.unique(foreground._side(p.xy[a]))) if len(a) else 0
    outline = len(a) >= 2 and extent >= .22 and distinct >= 2
    color = record["color"] = {}
    marked = bool(regions and regions.assess(p.uv[reps], p.uv[b], color))
    dense = len(reps) >= 7 and area >= .032 and min(span) >= .22
    past = []
    if not dense or len(internal) < 3:
        past = bg.history(view, graph, reps, record)
    record.update(outline=outline, sectors=distinct, marked=marked, prior=past)
    require(outline or (len(a) >= 2 and marked), "unmeasured_outline")
    if not dense:
        require(marked or (len(past) >= 2 and outline), "weak_sparse_front")
    elif len(internal) < 3:
        require(marked and len(past) >= 2, "no_interior")
    # Rival sheets remain rivals even when one of them is in shadow. Do not
    # rescue a different layer after checking the winner's actual visibility.
    core = graph.visible & p.inside(.58)
    z = float(np.percentile(p.z[reps], 10.))
    nearer = core & ~member & (p.z < z-.08-.075*z)
    blocked = bool(nearer.sum() >= max(3., .25*core.sum()))
    record.update(nearer=p.row[nearer].tolist(), blocked=blocked)
    score = (.27*min(1., mass/9.)+.20*min(1., area/.24)+.17*min(1., len(a)/6.)
             +.15*min(1., len(internal)/8.)+.10*min(1., distinct/3.)+.08*marked+.03*min(1., len(past)/3.))
    record["score"] = float(score)
    return _Face(ids, reps, shortlist, float(score), mass, median, blocked, record)


def _rival(graph, best, cells, proof):
    """A coherent rival can consist of several individually thin stripes.

    Only unclaimed, non-exterior first returns can form such a rival. A
    few localized occluders never acquire the support of an entire layer.
    """
    p = graph.p
    low, high = np.percentile(p.z[best.ids], [5., 95.])
    other = (graph.eligible & p.inside(.88)
             & ((p.z < low-.07-.08*low) | (p.z > high+.07+.08*high)))
    other[best.ids] = False
    indices = np.flatnonzero(other)
    threshold = max(3., .20*len(best.reps))
    if len(indices) < threshold:
        return
    indices = indices[np.argsort(p.z[indices], kind="stable")]
    z = p.z[indices]
    width = .07+.055*z
    start, end = np.searchsorted(z, z-width), np.searchsorted(z, z+width, side="right")
    checked = set()
    for i in np.argsort(start-end, kind="stable"):
        lo, hi = start[i], end[i]
        if hi-lo < threshold:
            break
        if (lo, hi) in checked:
            continue
        checked.add((lo, hi))
        group = indices[lo:hi]
        support = np.unique(cells[group])
        if len(support) >= threshold and max(np.ptp(p.xy[group], axis=0)) >= .40:
            proof.update(rival_band=p.row[group].tolist(), rival_cells=support.tolist())
            raise Reject("competing_surfaces")


def _visible(view, graph, best, proof):
    p, ids = graph.p, best.candidates
    proof.update(shortlist=p.row[ids].tolist(), median_m=best.median,
                 membership=p.row[best.ids].tolist(), visibility=[])
    require(len(ids) >= 3, "sparse_representatives")
    good = []
    for j in ids:
        rec = dict(row=int(p.row[j]))
        proof["visibility"].append(rec)
        rec["covered"] = single._occluded(view, p.xyz[j], rec)
        if not rec["covered"]:
            good.append(j)
    require(len(good) >= max(3., .60*len(ids)), "occluded_surface")
    extent = np.ptp(p.xy[good], axis=0)
    area = cv2.contourArea(cv2.convexHull(p.uv[good].astype(np.float32)))
    require(min(extent) >= .065 and area >= 1., "thin_visible_sliver")
    j = good[0]
    row = int(p.row[j])
    proof.update(decision="accepted", modality="beam_laser", visible_rows=p.row[good].tolist(),
                 selected_rank=int(np.flatnonzero(ids == j)[0]))
    value = Estimate(tuple(p.xyz[j]), None, "lidar", min(.98, best.score), len(best.reps), "beam_laser")
    return single._raw(value, view, row, proof)


def _select(view, bgr, proof):
    graph, groups = bg.build(view, proof)
    contact = bg.associations(graph, groups)
    bg.alternating(graph, contact, proof)
    cells = frustum._cells(graph.p.xy)
    center, half = box_pixels(view)
    clipped = np.column_stack((center-half <= 3.,
                               center+half >= np.array([view.camera.width, view.camera.height])-3.)).ravel()
    color = _beam_color.regions(view, bgr)
    proof.update(color_available=color is not None, faces=[])
    choices = []
    for k, ids in enumerate(groups):
        record = {"index": k}
        proof["faces"].append(record)
        try:
            item = _evaluate(view, graph, contact, k, ids, cells, color, clipped, record)
        except Reject as exc:
            record["decision"] = str(exc)
        else:
            record["decision"] = "eligible"
            choices.append(item)
    if not choices:
        if any(r["decision"] == "interleaved_beams" for r in proof["faces"]):
            raise Reject("interleaved_beams")
        raise Reject("no_supported_front")
    choices.sort(key=lambda c: -c.score)
    best = choices[0]
    proof["winner"] = best.record["index"]
    for other in choices[1:]:
        # Colour cannot override a comparable geometric competitor.
        require(best.score-other.score >= .17 and other.mass < .42*best.mass
                and not (other.median < best.median-.10-.05*best.median
                         and other.mass >= .20*best.mass), "competing_surfaces")
    require(not best.blocked, "closer_surface")
    _rival(graph, best, cells, proof)
    return _visible(view, graph, best, proof)


def laser(view: TargetView, bgr=None, *, evidence=None) -> Estimate:
    """F12L. No field from any depth sensor is read."""
    proof = {} if evidence is None else evidence
    proof.clear()
    try:
        require(isinstance(view, TargetView), "invalid_view")
        central = TargetView(view.camera, view.box, view.scans[-5:])
        proof.update(stamp_ns=central.camera.stamp_ns,
                     scan_stamps=[s.stamp_ns for s in central.scans])
        return _select(central, bgr, proof)
    except Reject as exc:
        reason = str(exc)
    except single._Occluded:
        reason = "occluded_surface"
    except (ValueError, np.linalg.LinAlgError, cv2.error):
        reason = "invalid_geometry"
    blocked = reason in _BLOCK
    proof.update(decision=reason, modality="abstain", depth_blocked=blocked)
    return reject("beam:"+reason)


def _colored_native(baseline, view, packet, bgr, proof):
    """Require both measured non-planarity and an independently registered colour contour.

    This path is reached only *after* absence of contradictory current laser
    beams and agreement of F4N and F9 on an actual eroded native pixel.
    The missing background never supplies a positive observation.
    """
    require(len(proof["core_cells"]) >= 9 and proof["planarity"] >= .035, "weak_native_shape")
    regions = _beam_color.regions(view, bgr)
    require(regions is not None, "no_color_confirmation")
    g = relief._native_grid(packet, {})
    inner = near_pair._surface(g, {})
    require(inner is not None and (inner & g.core).sum() >= .35*g.core.sum(), "weak_native_core")
    candidate = near_backup.supplement(baseline, replace(view, scans=()), packet)
    require(candidate.surface_enu is not None, "missing_native_endpoint")
    uv, _ = packet.camera.project(candidate.surface_enu)
    u, v = np.rint(uv).astype(int)
    require(inner[v, u] and g.core[v, u], "different_native_surface")
    # Use the true 2:1 centres required by near_backup._aligned. No resized
    # depth, synthetic slants or farther pixels enter the measurement.
    kernel = np.ones((3, 3), np.uint8)
    patch = (cv2.dilate(inner.astype(np.uint8), kernel) > 0) & (g.z > 0.) & g.inside
    y, x = np.indices(patch.shape)
    rgb = np.stack([2*x+.5, 2*y+.5], axis=-1)
    mask = regions.sample(rgb.reshape(-1, 2)).reshape(patch.shape)
    label = int(mask[v, u])
    require(label > 0, "unobserved_color")
    same = mask == label
    iou = float((same & patch).sum()/(same | patch).sum())
    detail = proof["native_color"] = dict(iou=iou)
    require(iou >= .70, "misaligned_native_region")
    # Compare actual directed contour samples, independently of the total
    # overlap. An interior cut-out or a single matching edge is insufficient.
    border = patch & (cv2.erode(patch.astype(np.uint8), kernel) == 0)
    clamped = (g.source[border] <= .315) | (g.source[border] >= 2.97)
    contours = cv2.findContours(patch.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]
    filled = np.zeros_like(patch, np.uint8)
    cv2.drawContours(filled, contours, -1, 1, -1)
    holes = float(np.count_nonzero((filled > 0) & ~patch)/max(1, filled.sum()))
    detail.update(holes=holes, clipped=float(clamped.mean()))
    require(holes <= .02 and clamped.mean() < .10, "truncated_native_region")
    sides = []
    for axis in (0, 1):
        for step in (-1, 1):
            rim = patch & ~np.roll(patch, step, axis)
            rim[[0, -1], :] = False
            rim[:, [0, -1]] = False
            aligned = np.roll(same, -step, axis) & ~np.roll(same, 2*step, axis)
            sides.append(float(np.mean(aligned[rim])) if rim.sum() >= 5 else 0.)
    detail["sides"] = sides
    require(min(sides) >= .60 and np.mean(sides) >= .80, "one_sided_native_contour")
    outside = (cv2.dilate(patch.astype(np.uint8), kernel, iterations=2) > 0) & ~patch
    require(regions.assess(rgb[inner], rgb[outside], detail), "no_distinct_native_color")
    require(detail["repeated"] <= .20*detail["coherent"], "repeated_native_color")
    require(single._registered(bgr, inner, proof) and isinstance(proof.get("registration"), dict)
            and proof["registration"]["aligned"] >= .65, "unconfirmed_color_contour")
    point = np.asarray(candidate.surface_enu)
    require(not single._occluded(view, point, proof), "nearer_obstruction")
    pixel = [int(u), int(v)]
    distance = float(g.source[v, u])
    direction = packet.camera.rays(pixel)
    require(.30 <= distance <= 3. and np.array_equal(point, packet.camera.origin+direction*distance),
            "invalid_native_endpoint")
    proof.update(near="accepted", modality="native_color_"+proof["coverage"], native_pixel=pixel,
                 endpoint_enu=point.tolist(), slant_m=distance, camera_origin=packet.camera.origin.tolist(),
                 direction_enu=direction.tolist())
    return replace(candidate, reason="beam_native_color_"+proof["coverage"])


def supplement(baseline, view, depth_view=None, *, bgr=None, evidence=None):
    """Keep any F12L success. Evaluate overlap with the native surface independently."""
    proof = {} if evidence is None else evidence
    proof.clear()
    if baseline.surface_enu is not None:
        proof.update(modality="preserved", near="preserved")
        return baseline
    if baseline.reason.split(":")[-1] in _BLOCK:
        proof.update(modality="abstain", near="laser_conflict")
        return baseline
    # Background alternation in a different part of the cone must not
    # prohibit a verified near return. The F11 supplement checks true
    # segment crossings and the visibility of every accepted endpoint.
    first = single.supplement(baseline, view, depth_view, bgr=bgr, evidence=proof)
    if first.surface_enu is not None or proof.get("near") != "weak_native_boundary":
        return first
    proof["native_prior"] = proof["near"]
    try:
        return _colored_native(baseline, view, depth_view, bgr, proof)
    except Reject as exc:
        proof.update(modality="abstain", near=str(exc))
    except (ValueError, cv2.error, np.linalg.LinAlgError):
        proof.update(modality="abstain", near="invalid_native_geometry")
    return baseline


def estimate(view: TargetView, bgr=None, depth_view=None, *, evidence=None) -> Estimate:
    proof = {} if evidence is None else evidence
    proof.clear()
    proof.update(laser={}, near={})
    bare = laser(view, bgr, evidence=proof["laser"])
    return supplement(bare, view, depth_view, bgr=bgr, evidence=proof["near"])
