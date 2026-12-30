"""F15. Same Q2 box and same physical three exposures as F4, without depth maps."""
from dataclasses import dataclass

import numpy as np

from . import single
from ._triview_match import NoEvidence, reconstruct, require
from ._triview_surface import _area, _plane, first_rays, groups
from .contracts import Estimate, TargetView


__all__ = ("Vote", "compare")
MODES = ("F15T", "F15C", "F15")


@dataclass(frozen=True)
class Vote:
    """Original Q2 receipt. Only full-frame alternatives can explicitly oppose."""
    index: int
    ledger: int
    digest: str
    status: str
    overlap: float
    cut: bool


def _weak(votes, proof):
    if not votes:
        return False
    if len(votes) != 6 or [v.index for v in votes] != list(range(6)):
        raise ValueError("six Q2 receipts required")
    ledgers, requests = set(), set()
    yes, no = [], []
    for v in votes:
        if v.ledger in ledgers or v.digest in requests:
            continue
        ledgers.add(v.ledger)
        requests.add(v.digest)
        if v.status == "ok" and v.overlap >= .35 and not v.cut:
            yes.append(v.index)
        elif v.index < 2 and (v.status == "not_found" or (v.status == "ok" and v.overlap <= .10)):
            no.append(v.index)
    proof.update(support=yes, contrary=no, independent=len(ledgers))
    return len(yes) == 1 and bool(no)


def _wall(f, view, value, proof):
    """A lone contradictory vote cannot by itself suppress a physical return."""
    uv, z = view.camera.project(value.surface_enu)
    if z <= 0.:
        return False
    inside = f.triple & f.inside
    active = np.flatnonzero(inside)
    required = max(12, int(np.ceil(.60*f.inside.sum())))
    if len(active) < required:
        return False
    # Three robust refits in disparity units. Every counted witness must be
    # an independently closed triangle, including the outside strips.
    for _ in range(3):
        error, coeff = _plane(f, active)
        good = f.triple & (error <= .65)
        active = np.flatnonzero(good & f.inside)
        if len(active) < required:
            return False
    supported = []
    for axis, sign in ((0, -1), (0, 1), (1, -1), (1, 1)):
        band = ((f.q[:, axis]*sign > 1.) & (abs(f.q[:, 1-axis]) <= 1.))
        selected = np.flatnonzero(good & band)
        if (len(selected) >= max(4, .55*band.sum()) and
                np.ptp(f.q[selected, 1-axis]) >= .85):
            supported.append([axis, sign])
    # Do not veto an actual foreground point surrounded by a background plane.
    lo, hi = np.asarray(view.box).reshape(2, 2)*[view.camera.width/1000., view.camera.height/1000.]
    q = (2.*uv-hi-lo)/(hi-lo)
    centre = active[np.linalg.norm(f.q[active]-q, axis=1) < .38]
    other = np.flatnonzero(inside & ~good)
    near = other[f.disp[other] > f.disp[active].max()+1.]
    residual = float(abs(coeff[:2] @ q+coeff[2]-f.fb/z))
    proof.update(sides=supported, envelope=coeff.tolist(), count=len(active), local=centre.tolist(),
                 error_px=residual, nearer=len(near))
    return bool(len(supported) >= 3 and len(centre) >= 3 and residual <= .65 and
                _area(f.uv[centre]) >= .6*np.prod(f.step) and len(near) < 3)


def _choose(view, f, rays, split, proof):
    ids = groups(f, view.camera, rays, split, proof)
    dist = np.linalg.norm(f.point[ids]-view.camera.origin, axis=1)
    angular = np.linalg.norm(f.q[ids], axis=1)
    weights = np.exp(-angular**2)
    order = np.argsort(dist, kind="stable")
    median = dist[order[np.searchsorted(np.cumsum(weights[order]), .5*weights.sum())]]
    score = abs(dist-median)/(.035+.025*median)+.65*angular
    # Nominate before looking at any occlusions. A single surviving rim sample
    # must not replace a mostly obscured surface.
    short = [int(ids[i]) for i in np.argsort(score, kind="stable")
             if np.max(abs(f.q[ids[i]])) <= .85][:7]
    checks = []
    visible = []
    for i in short:
        rec = dict(index=i)
        rec["occluded"] = single._occluded(view, f.point[i], rec)
        checks.append(rec)
        if not rec["occluded"]:
            visible.append(i)
    proof.update(median=float(median), shortlist=checks, visible=visible)
    require(len(visible) >= max(3, .6*len(short)), "front_obstruction")
    require(_area(f.uv[visible]) >= .5*np.prod(f.step), "sliver")
    i = visible[0]
    proof["selected"] = f.record(i)
    proof["selected"]["index"] = i
    proof["selected"]["origin"] = view.camera.origin.tolist()
    proof["selected"]["direction"] = view.camera.rays(f.uv[i]).tolist()
    source = "rgb_triangle" if f.triple[i] else "rgb_split"
    confidence = min(.92, .55+.25*min(len(ids)/36., 1.)+.12*len(visible)/len(short))
    return Estimate(f.point[i], None, source, confidence, len(ids))


def _reject(reason):
    return Estimate(None, None, "triview", 0., 0, "triview:"+reason)


def compare(baseline: Estimate, view: TargetView, bgr, others, *, votes=(), evidence=None, stage=None):
    """Return F15T (triple only), F15C (supplement), F15 (independent veto).

    The caller supplies one frozen F4 result, not the best of several attempts.
    No identifiers, category strings, evaluation files, or depth maps are used.
    """
    proof = evidence if evidence is not None else {}
    proof.clear()
    result = {name: baseline for name in MODES}
    if view is None:
        if baseline.surface_enu is not None:
            raise ValueError("surface without detector")
        proof["decision"] = "no_box"
        return result
    weak = _weak(votes, proof.setdefault("votes", {}))
    existing = baseline.surface_enu is not None
    if existing:
        if single._occluded(view, baseline.surface_enu, proof.setdefault("base_visibility", {})):
            proof["decision"] = "occluded_base"
            result["F15"] = _reject("occluded_base")
            return result
        if not weak:
            proof["decision"] = "keep_base"
            return result
    try:
        f = reconstruct(view, bgr, others, proof.setdefault("match", {}))
    except NoEvidence as exc:
        proof["decision"] = str(exc)
        return result
    if existing:
        if _wall(f, view, baseline, proof.setdefault("wall", {})):
            result["F15"] = _reject("disputed_plane")
            proof["decision"] = "disputed_plane"
        else:
            proof["decision"] = "keep_base"
        return result
    rays = first_rays(view, proof.setdefault("scan", {}))
    for mode in ("F15T", "F15C"):
        if stage is not None and mode == "F15C":
            stage("F15T")
        detail = proof[mode] = {}
        if mode == "F15C" and (not f.left.any() or not f.right.any()):
            detail["decision"] = "no_two_wings"
            continue
        try:
            value = _choose(view, f, rays, mode == "F15C", detail)
        except NoEvidence as exc:
            detail["decision"] = str(exc)
            continue
        detail["decision"] = "accepted"
        if mode == "F15T":
            result["F15T"] = value
        result["F15C"] = result["F15"] = value
        proof["decision"] = mode
        return result
    proof["decision"] = "unverified"
    return result
