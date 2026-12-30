"""Two-position semantic disambiguation with unmodified detector proposals.

No cohort, object ID, target class, reference, route or absolute position
prior enters this module. Only the initial station can request another view.
"""
from dataclasses import asdict, dataclass
import math

import numpy as np

from . import dense, second
from .contracts import TargetView


@dataclass(frozen=True)
class Proposal:
    box: tuple
    slot: int
    votes: tuple
    full_count: int
    families: int
    central: bool

    @property
    def strong(self):
        return len(self.votes) >= 3 and self.families >= 2


def _valid_box(box):
    return (len(box) == 4 and all(math.isfinite(x) for x in box) and
            0 <= box[0] < box[2] <= 1000 and 0 <= box[1] < box[3] <= 1000)


def candidates(station):
    """A complete original box is an observation. A cut edge is not a vote."""
    rows = station.votes
    if (len(rows) != 6 or len(set(v.bill for v in rows)) != 6 or
            len(set(v.digest for v in rows)) != 6 or
            any(v.full != (j < 2) or (v.box is not None and not _valid_box(v.box))
                for j, v in enumerate(rows))):
        raise ValueError("unverified six-view record")
    complete = {k: v for k, v in enumerate(rows) if v.box and not v.cut}
    if station.box and not any(v.box == station.box for v in complete.values()):
        raise ValueError("unobserved primary selection")
    ranked = []
    for k, v in complete.items():
        support = tuple(j for j, b in complete.items() if second._iou(v.box, b.box) >= .35)
        full = sum(j < 2 for j in support)
        families = len({0 if j < 2 else j for j in support})
        p = Proposal(v.box, k, support, full, families, v.box == station.box)
        affinity = sum(second._iou(v.box, complete[j].box) for j in support)
        ranked.append(((p.central, len(support), families, affinity, int(v.full), -k), p))
    keep = []
    for _, p in sorted(ranked, key=lambda v: v[0], reverse=True):
        # No transitive grouping. Never average bounding box coordinates.
        if all(second._iou(p.box, other.box) < .35 for other in keep):
            keep.append(p)
    return tuple(keep)


def eligible(first):
    rows = candidates(first)
    if first.value.surface_enu is None:
        return "missing"
    if not rows or not rows[0].central:
        raise ValueError("measurement without a real primary box")
    if rows[0].strong:
        return ""
    if len(rows) == 1 and len(rows[0].votes) >= 2:
        return ""
    return "weak_or_competing"


def _project(cam, point, box):
    uv, z = cam.project(point)
    if not (z > 0 and np.all(uv >= 0.) and np.all(uv < [cam.width, cam.height])):
        return None
    lo, hi = np.array(box).reshape(2, 2)*[cam.width/1000., cam.height/1000.]
    half = (hi-lo)*.5
    offset = float(np.max(np.abs((uv-lo)/half-1.)))
    extent = float(2.*np.sqrt(np.prod(half))*z/cam.K[0, 0])
    return offset, extent


def _baseline_angle(a, b, point):
    u, v = point-a.origin, point-b.origin
    den = np.linalg.norm(u)*np.linalg.norm(v)
    return float(np.linalg.norm(np.cross(u, v))/den) if den > 0 else 0.


def _link(a, b, p, q, first, later):
    if first.surface_enu is None or later.surface_enu is None:
        return None
    if len(p.votes)+len(q.votes) < 3 or p.families+q.families < 3:
        return None
    u = np.asarray(first.surface_enu)
    v = np.asarray(later.surface_enu)
    ax = _project(a, u, p.box)
    ay = _project(a, v, p.box)
    bx = _project(b, u, q.box)
    by = _project(b, v, q.box)
    if any(x is None for x in (ax, ay, bx, by)):
        return None
    if max(ax[0], by[0]) > 1. or max(ay[0], bx[0]) > .95:
        return None
    extent = min(ax[1], by[1])
    if extent <= 0 or max(ax[1], by[1]) > 2.8*extent:
        return None
    angle = min(_baseline_angle(a, b, u), _baseline_angle(a, b, v))
    if angle < .015:
        return None
    # Small yaw changes with little translation can support an existing
    # multi-vote candidate, never two isolated optical guesses.
    if angle < .04 and not (first.source == "lidar" or later.source == "lidar" or
                            (p.strong and q.strong)):
        return None
    spread = float(np.linalg.norm(u-v))
    limit = min(.85, .12+.25*extent)
    if spread > limit:
        return None
    return dict(spread_m=spread, max_spread_m=limit, parallax_sin=angle,
                offset_a=ay[0], offset_b=bx[0], support_a=p.votes, support_b=q.votes)


def _measure(station, proposals):
    return [station.value if p.central else dense.estimate(
        TargetView(station.camera, p.box, station.scans), station.color, station.sides)
            for p in proposals]


def _proof(proposals, values):
    return [dict(proposal=asdict(p), value=asdict(v)) for p, v in zip(proposals, values)]


def select(first: second.Station, later):
    """Keep F8 unless a *unique* independently measured pair supports a change.

    When overriding the control only a first-station proposal is eligible.
    The other station verifies it. Both are measured separately.
    """
    why = eligible(first)
    if not why or later is None:
        return False, first.box, first.value, "protected" if not why else "not_requested", {}
    if (first.camera.stamp_ns >= later.camera.stamp_ns or
            math.dist(first.camera.origin, later.camera.origin) < .25 or
            set(v.digest for v in first.votes).intersection(v.digest for v in later.votes) or
            set(v.bill for v in first.votes).intersection(v.bill for v in later.votes)):
        raise ValueError("no independent second station")
    left, right = candidates(first), candidates(later)
    if first.value.surface_enu is None:
        use, reason, proof = second.select(first, later)
        if use:
            return True, later.box, later.value, "control_recovered", dict(f8=proof)
    else:
        reason = "control_retains"
    if not any(not v.central for v in left) or not right:
        return False, first.box, first.value, "no_rival", dict(f8=reason)
    lv, rv = _measure(first, left), _measure(later, right)
    links = []
    for i, p in enumerate(left):
        for j, q in enumerate(right):
            proof = _link(first.camera, later.camera, p, q, lv[i], rv[j])
            if proof:
                links.append(dict(a=i, b=j, **proof))
    trace = dict(first=_proof(left, lv), later=_proof(right, rv), links=links, f8=reason)
    if len(links) != 1:
        return False, first.box, first.value, "ambiguous" if links else "unsupported", trace
    k, other = links[0]["a"], links[0]["b"]
    if left[k].central:
        return False, first.box, first.value, "confirmed", trace
    if first.value.surface_enu is not None:
        # Never trade two competing confident instances. A new measurement
        # must win on independent support, not apparent nearness.
        if len(left[0].votes) > 1 or not right[other].strong or not left[k].full_count:
            return False, first.box, first.value, "competing", trace
    return False, left[k].box, lv[k], "paired_original_vote", trace
