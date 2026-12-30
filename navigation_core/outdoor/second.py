"""F8. Choose a measured station, never construct a range from a prior or a box."""
from dataclasses import dataclass
import math
from typing import Optional, Tuple

import cv2
import numpy as np

from . import foreground, visibility
from ._ranging_geometry import FRESH_NS, Returns
from .contracts import CameraModel, Cloud, Estimate


@dataclass(frozen=True)
class Vote:
    box: Optional[tuple]  # global Q2 coordinates
    digest: str
    bill: int
    full: bool
    cut: bool


@dataclass(frozen=True)
class Station:
    camera: CameraModel
    scans: Tuple[Cloud, ...]
    box: Optional[tuple]
    value: Estimate
    votes: Tuple[Vote, ...]
    color: np.ndarray
    sides: tuple


def _iou(a, b):
    if a is None or b is None:
        return 0.
    p, q = np.array(a).reshape(2, 2)
    r, s = np.array(b).reshape(2, 2)
    intersection = np.prod(np.maximum(0., np.minimum(s, q)-np.maximum(p, r)))
    return float(intersection/(np.prod(q-p)+np.prod(s-r)-intersection))


def _semantic(station, prior=()):
    accepted, rivals, weak = [], [], []
    digests, bills = {v.digest for v in prior}, {v.bill for v in prior}
    for vote in station.votes:
        if vote.digest in digests or vote.bill in bills:
            continue
        digests.add(vote.digest)
        bills.add(vote.bill)
        if vote.box is None:
            continue
        overlap = _iou(vote.box, station.box)
        if overlap >= .35:
            (weak if vote.cut else accepted).append(vote)
        elif not vote.cut and overlap < .15:
            rivals.append(vote)
    competing = max((sum(_iou(v.box, x.box) >= .35 for x in rivals) for v in rivals), default=0)
    return dict(votes=len(accepted), full=sum(v.full for v in accepted), rival=competing,
                ledgers=[v.bill for v in accepted], clipped=[v.bill for v in weak])


def _projection(station, point):
    camera = station.camera
    uv, z = camera.project(point)
    if not (z > 0. and np.all(uv >= 0.) and np.all(uv < [camera.width, camera.height])):
        return None
    result = dict(uv=uv.tolist(), z=float(z), offset=None, size=None)
    if station.box is not None:
        lo, hi = np.asarray(station.box).reshape(2, 2)*[camera.width/1000., camera.height/1000.]
        half = (hi-lo)*.5
        result.update(offset=float(np.max(abs((uv-lo)/half-1.))), size=(hi-lo).tolist(),
                      extent_m=float(2.*np.sqrt(np.prod(half))*z/camera.K[0, 0]))
    return result


def _one_scan(station, scan, projection):
    cam = station.camera
    points = scan.points_enu
    p = visibility._buffer(cam, points)
    rows = p.winner[p.winner >= 0]
    uv = np.asarray(projection["uv"])
    step = min(projection["size"]) if projection["size"] is not None else 50.
    radius = min(16., max(5., .18*step))
    ids = rows[np.linalg.norm(p.uv[rows]-uv, axis=1) <= radius]
    # A physical direction contributes at most one vote per two-pixel cell.
    if len(ids):
        x, y = (p.uv[ids]*.5).astype(int).T
        cell = y*cam.width+x
        order = np.lexsort((p.uv[ids, 1], p.uv[ids, 0], p.z[ids], cell))
        ids = ids[order[np.r_[True, np.diff(cell[order]) != 0]]]
    target = projection["z"]
    d = p.z[ids]
    band = .07+.025*target
    good = abs(d-target) <= band
    nearer = d < target-.12-.04*target
    centered = np.linalg.norm(p.uv[ids]-uv, axis=1) <= 3.
    supported = (good.sum() >= max(3, .5*len(d)) and
                 np.linalg.norm(np.ptp(p.uv[ids[good]], axis=0)) >= 2.)
    opposing = 0
    other_z = None
    for sign in (-1, 1):
        layer = (d-target)*sign > 2.*band
        if layer.sum() >= max(3, .6*len(d)):
            median = float(np.median(d[layer]))
            close = layer & (abs(d-median) <= .07+.025*median)
            if close.sum() >= max(3, .60*len(d)):
                opposing, other_z = sign, median
    # An actual exterior plane at the candidate invalidates a smooth road
    # or wall. A lack of outer returns is not a foreground observation.
    if station.box is None:
        lo, hi = uv-2.*radius, uv+2.*radius
    else:
        lo, hi = np.array(station.box).reshape(2, 2)*[cam.width/1000., cam.height/1000.]
    relative = 2.*(p.uv[rows]-lo)/(hi-lo)-1.
    radial = np.max(abs(relative), axis=1)
    index = (radial > 1.) & (radial < 1.7)
    outer = rows[index]
    ring = Returns(points[outer], p.uv[outer], relative[index], p.z[outer],
                   np.full(len(outer), cam.stamp_ns-scan.stamp_ns), outer)
    planes = foreground._planes(ring)
    candidate = np.r_[2.*(uv-lo)/(hi-lo)-1., 1.]*target
    continuation = bool(np.any(abs(planes@candidate-1.) <= .018+.07/target))
    return dict(stamp_ns=scan.stamp_ns, directions=len(ids), supported=bool(supported),
                blocked=bool((nearer & centered).any() or nearer.sum() >= 3), plane=continuation,
                opposite=opposing, other_z=other_z, radius_px=radius,
                matches=ids[good].tolist(), closer=ids[nearer].tolist())


def _local(station, projection):
    result = dict(scans=[], supported=False, blocked=False, plane=False, conflict=False, directions=0)
    if projection is None:
        return result
    stamps = [s.stamp_ns for s in station.scans]
    if any(a >= b for a, b in zip(stamps, stamps[1:])) or (stamps and stamps[-1] > station.camera.stamp_ns):
        raise ValueError("unordered or future scan")
    for scan in reversed(station.scans):
        if station.camera.stamp_ns-scan.stamp_ns > FRESH_NS:
            break
        result["scans"].append(_one_scan(station, scan, projection))
        if len(result["scans"]) == 2:
            break
    if result["scans"]:
        latest = result["scans"][0]
        for key in ("supported", "blocked", "plane", "directions"):
            result[key] = latest[key]
        if len(result["scans"]) > 1:
            older = result["scans"][1]
            if latest["opposite"] and latest["opposite"] == older["opposite"]:
                result["conflict"] = (abs(latest["other_z"]-older["other_z"]) <= .10+.04*latest["other_z"])
    return result


def _laser(station, local):
    value = station.value
    if value.source != "lidar" or not station.scans or not local["scans"]:
        return None
    xyz = station.scans[-1].points_enu
    hits = np.flatnonzero((xyz == np.array(value.surface_enu)).all(axis=1))
    return int(hits[0]) if len(hits) else None


def _reliable(station, local):
    v = station.value
    return bool(_laser(station, local) is not None and
                ((v.support >= 3 and v.confidence >= .55) or local["supported"]))


def trigger(first: Station):
    """Only the initial station can request the second. The caller separately enforces asks06."""
    votes = _semantic(first)
    value = first.value
    reasons = []
    proof = dict(semantic=votes, reasons=reasons)
    if value.surface_enu is None:
        reasons.append("missing_surface" if first.box else "no_first_box")
        return proof
    loc = _projection(first, value.surface_enu)
    local = _local(first, loc)
    protected = _reliable(first, local)
    proof.update(projection=loc, local=local, protected=protected)
    if protected:
        return proof
    if votes["votes"] < 2:
        reasons.append("weak_vote")
    if votes["rival"] >= 2:
        reasons.append("divided_vote")
    if (value.source in ("rgb_parallax", "rgb_sgbm") and not local["supported"]
            and (value.confidence < .60 or value.support < 12)):
        reasons.append("weak_vision")
    if local["conflict"]:
        reasons.append("two_scan_conflict")
    return proof


def _dual(station, projection):
    """Recheck the proposed optical depth on a local patch in both actual side images."""
    try:
        cam = station.camera
        gray, sides = visibility._rig(cam, station.color, station.sides)
        offsets = np.array([(x, y) for x in (-3., 0., 3.) for y in (-3., 0., 3.)])
        uv = np.asarray(projection["uv"])+offsets
        z = projection["z"]
        rays = cam.rays(uv)
        xyz = cam.origin+rays*(z/(rays@cam.optical_to_enu[:, 2]))[:, None]
        active = np.all((uv >= 6) & (uv < [cam.width-6, cam.height-6]), axis=1)
        for other, image in sides:
            delta = cam.optical_to_enu.T @ (other.origin-cam.origin)
            if abs(abs(delta[0])-.64) >= .015:
                return False
            predicted, depth = other.project(xyz)
            valid = active & (depth > 0.) & np.all((predicted >= 6) & (predicted < [cam.width-6, cam.height-6]), axis=1)
            if station.scans and cam.stamp_ns-station.scans[-1].stamp_ns <= FRESH_NS:
                buffer = visibility._buffer(other, station.scans[-1].points_enu)
                x, y = predicted[valid].astype(int).T
                near = buffer.winner[y, x]
                covered = np.flatnonzero(valid)[near >= 0]
                valid[covered] &= buffer.z[near[near >= 0]] >= depth[covered]-.08-.04*depth[covered]
            if valid.sum() < 3:
                return False
            a, b = uv[valid], predicted[valid]
            good, q, _, _, _, _ = visibility._match(gray, image, a, b)
            agreement = np.minimum(1., .30+.04*abs(a[:, 0]-b[:, 0]))
            active[:] = False
            active[valid] = good & (np.linalg.norm(q-b, axis=1) <= agreement)
        return bool(active.sum() >= 3 and np.linalg.matrix_rank(offsets[active]-offsets[active].mean(axis=0)) == 2)
    except (visibility._Stop, cv2.error, ValueError, np.linalg.LinAlgError):
        return False


def select(first: Station, second: Optional[Station], *, verify=False):
    """Return (switch, reason, evidence). A switch copies the whole second station measurement."""
    gate = trigger(first)
    old = first.value.surface_enu
    proof = dict(origin=gate, no_first_box=first.box is None)

    def keep(why):
        return False, why, proof

    if old is not None and (not verify or not gate["reasons"]):
        return keep("protected_initial")
    if second is None or second.box is None or second.value.surface_enu is None:
        return keep("no_second_measurement")
    if second.camera.stamp_ns <= first.camera.stamp_ns or math.dist(first.camera.origin, second.camera.origin) < .25:
        return keep("invalid_station")
    votes = _semantic(second, first.votes)
    proof["semantic"] = votes
    if votes["votes"] < 2 or votes["rival"] >= 2:
        return keep("weak_second_semantics")
    point = np.asarray(second.value.surface_enu)
    a, b = _projection(first, point), _projection(second, point)
    proof.update(first_projection=a, second_projection=b)
    if a is None or b is None or b["offset"] > 1.:
        return keep("outside_camera_or_box")
    if first.box is not None:
        if a["offset"] > (.95 if old is None else .65):
            return keep("outside_primary_support")
        ratio = a["extent_m"]/b["extent_m"]
        if not .30 <= ratio <= 1./.30:
            return keep("incompatible_angular_size")
    ra, rb = point-first.camera.origin, point-second.camera.origin
    sine = float(np.linalg.norm(np.cross(ra, rb))/(np.linalg.norm(ra)*np.linalg.norm(rb)))
    proof["sine"] = sine
    if sine < (.025 if old is None else .045):
        return keep("insufficient_parallax")
    prior, own = _local(first, a), _local(second, b)
    proof.update(prior=prior, current=own, selected_row=_laser(second, own))
    if (first.scans and not prior["scans"]) or (second.scans and not own["scans"]):
        return keep("stale_scan")
    if any(check["blocked"] or check["plane"] or check["conflict"] for check in (prior, own)):
        return keep("obstruction_or_continuation")
    laser = _reliable(second, own)
    proof["second_laser"] = laser
    if second.value.source == "lidar":
        if not laser:
            return keep("unsupported_second_laser")
    elif second.value.source in ("rgb_sgbm", "rgb_parallax", "near_depth"):
        if second.value.confidence < .45 or second.value.support < 5:
            return keep("weak_second_surface")
        proof["second_dual"] = _dual(second, b)
        if not (own["supported"] or proof["second_dual"]):
            return keep("no_second_crosscheck")
    else:
        return keep("unknown_modality")
    if first.box is None:
        if old is not None or votes["votes"] < 3 or not 0 < votes["full"] < votes["votes"]:
            return keep("no_first_box_weak_semantics")
        proof["first_dual"] = _dual(first, a)
        if not (prior["supported"] and proof["first_dual"]):
            return keep("no_first_box_unverified")
        return True, "no_first_box_crosschecked", proof
    if old is None:
        return True, "recovered", proof
    if not (laser and votes["full"] and gate["projection"] is not None):
        return keep("insufficient_upgrade")
    reverse = _projection(second, old)
    proof["reverse"] = reverse
    displaced = bool(reverse and reverse["offset"] > 1.4)
    if prior["supported"] and gate["local"]["supported"]:
        return keep("both_measurements_supported")
    if abs(gate["projection"]["z"]-a["z"]) <= .06+.018*a["z"]:
        return keep("same_depth_or_lateral_neighbour")
    if prior["supported"] and not gate["local"]["supported"] and (displaced or gate["local"]["conflict"]):
        return True, "measured_correction", proof
    if (first.value.source in ("rgb_sgbm", "rgb_parallax") and displaced
            and not prior["directions"] and not gate["local"]["directions"]):
        proof["first_dual"] = _dual(first, a)
        if proof["first_dual"]:
            return True, "bilateral_correction", proof
    return keep("no_independent_gain")
