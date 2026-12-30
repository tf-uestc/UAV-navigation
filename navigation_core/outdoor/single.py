"""F11L and F11. Single rig, no auxiliary images, no external calls."""
from dataclasses import asdict, replace

import cv2
import numpy as np

from . import _single_radial as radial
from . import foreground, frustum, near_backup, near_pair, relief
from ._ranging_geometry import FRESH_NS, HISTORY_NS, Returns, box_pixels, reject
from .contracts import Estimate, TargetView


__all__ = ("estimate", "laser", "supplement")
_EMPTY = reject("single:unavailable")
_BLOCK = ("invalid_view", "invalid_geometry", "ambiguous_foreground", "competing_sheets", "perforated_core", "interleaved_surfaces",
          "nearer_layer", "nearer_obstruction", "first_return_conflict", "inconsistent_primary")


def _blocked(why):
    return why.split(":")[-1] in _BLOCK


class _Occluded(Exception):
    pass


def _occluded(view, point, proof):
    """Test line of sight from the colour camera, independently of beam travel.

    A displaced scanner can see behind a narrow front patch. A small optical
    cone around the proposed endpoint is sufficient to examine every local
    triangle which could cover this pixel. Build topology before cropping,
    so a closer beam from outside the colour image can break a spurious link.
    """
    rays = relief._latest(view, {})
    if rays is None:
        return False
    cam = view.camera
    uv, z = cam.project(point)
    detail = proof["occlusion"] = dict(pixel=uv.tolist(), optical_z=float(z), faces=0)
    if z <= 0.:
        raise ValueError("behind camera")
    # Only real current directions in the image may support a veto. The
    # 0.05 chord is about two local elevation intervals in the nominal rig.
    near = np.flatnonzero((rays.end[:, 2] > .01) & (rays.end[:, 2] < z-.025-.015*z))
    if len(near) < 3:
        return False
    axis = (point-cam.origin) @ cam.optical_to_enu
    axis /= np.linalg.norm(axis)
    d = rays.end[near]
    gap = np.linalg.norm(d/np.linalg.norm(d, axis=1)[:, None]-axis, axis=1)
    near = near[gap <= .05]
    if len(near) < 3:
        return False
    first = near_pair._rays(rays)
    ids = np.flatnonzero(np.isin(first.row, rays.row[near]))
    pixels = relief._project(first.end[ids], cam.K)
    in_frame = ((pixels >= 0.) & (pixels < [cam.width, cam.height])).all(axis=1)
    ids, pixels = ids[in_frame], pixels[in_frame]
    if len(ids) < 3:
        return False
    x, y = np.floor(pixels).astype(int).T
    keep = relief._first(y*cam.width+x, first.end[ids, 2], pixels[:, 0], pixels[:, 1])
    ids, pixels = ids[keep], pixels[keep]
    if len(ids) < 3:
        return False
    cloud = view.scans[-1]
    rows = first.row[ids]
    detail["nearby"] = rows.tolist()
    samples = Returns(cloud.points_enu[rows], pixels, pixels-uv, first.end[ids, 2],
                      np.full(len(ids), cam.stamp_ns-cloud.stamp_ns), rows)
    front = first.end[:, 2] < z-.025-.015*z
    mapping = np.cumsum(front)-1
    scene = frustum._Scan(samples, cloud.points_enu[first.row[front]], mapping[ids], ())
    try:
        mesh, _ = radial._angular(view, scene, np.ones(len(ids), bool))
    except frustum._Abstain:
        return False
    # Do not fill a hole by taking the convex hull of disconnected samples.
    # The scanner graph already limits beam spacing, range slope, aspect
    # ratio and orientation. Also bound the RGB separation of each edge.
    faces = mesh.triangles
    a, b, c = cam.rays(pixels)[faces].transpose(1, 0, 2)
    span = np.maximum.reduce([np.linalg.norm(e, axis=1) for e in (a-b, b-c, c-a)])
    faces = faces[span <= .05]
    detail["faces"] = len(faces)
    if not len(faces):
        return False
    a, b, c = (pixels[faces]-uv).transpose(1, 0, 2)
    area = radial._det(b-a, c-a)
    weights = np.column_stack([radial._det(b, c), radial._det(c, a), radial._det(a, b)])/area[:, None]
    edges = np.column_stack([np.linalg.norm(e, axis=1) for e in (b-c, c-a, a-b)])
    margin = np.min(weights*abs(area[:, None])/edges, axis=1)
    j = int(np.argmax(margin))
    # Include an exactly grazing hit. The tolerance is for float32 ENU
    # quantization, not an expanded mask around the triangle.
    if margin[j] < -.0002:
        return False
    front = float(1./(weights[j] @ (1./samples.z[faces[j]])))
    detail.update(face=rows[faces[j]].tolist(), margin_px=float(margin[j]), front_z=front)
    return bool(front < z-.025-.015*z)


def _raw(value, view, row, proof):
    """Validate the exact original row at the sensor's own origin and timestamp."""
    scan = view.scans[-1]
    cam = view.camera
    point = scan.points_enu[row]
    uv, z = cam.project(point)
    center, half = box_pixels(view)
    beam = point-scan.origin
    length = np.linalg.norm(beam)
    if (tuple(point) != value.surface_enu or z <= 0. or length < .14999 or length > 70.05
            or np.any(uv < center-half) or np.any(uv >= center+half)
            or not 0 <= cam.stamp_ns-scan.stamp_ns <= FRESH_NS):
        raise ValueError("invalid physical endpoint")
    if _occluded(view, point, proof):
        proof["occlusion"]["candidate_row"] = int(row)
        raise _Occluded
    proof.update(selected_row=int(row), scan_ns=scan.stamp_ns, age_ns=cam.stamp_ns-scan.stamp_ns,
                 laser_origin=scan.origin.tolist(), direction_enu=(beam/length).tolist(),
                 beam_m=float(length), pixel=uv.tolist(), endpoint_enu=point.tolist(),
                 slant_m=value.range_m(cam), camera_origin=cam.origin.tolist())
    return value


def _check_sweeps(view, current, detail):
    """An extra echo cannot manufacture F1's halo or historical support."""
    cam = view.camera
    scans = []
    changed = False
    detail["first_sweeps"] = records = []
    for scan in view.scans:
        if cam.stamp_ns-scan.stamp_ns > HISTORY_NS:
            continue
        if scan is view.scans[-1]:
            first = current.visible
        else:
            end = (scan.points_enu-cam.origin) @ cam.optical_to_enu
            start = (scan.origin-cam.origin) @ cam.optical_to_enu
            length = np.linalg.norm(end-start, axis=1)
            valid = np.flatnonzero((length >= .14999) & (length <= 70.05))
            if len(valid):
                rays = near_pair._rays(relief._Rays(start, end[valid], valid, scan.stamp_ns))
                valid = rays.row
            first = scan.points_enu[valid]
        records.append(dict(stamp_ns=scan.stamp_ns, rows=len(scan.points_enu), first=len(first)))
        if len(scan.points_enu) != len(first):
            changed = True
            scan = replace(scan, points_enu=first)
        scans.append(scan)
    if changed:
        checked = foreground.estimate(replace(view, scans=tuple(scans)))
        detail["first_result"] = asdict(checked)
        return checked


def _primary(view, value, detail):
    """F1 confidence gate plus a current first-return and obstruction check."""
    if value.surface_enu is None:
        return value.reason
    if value.confidence < .55 or value.support < 3:
        return "weak_primary"
    try:
        # The supporting directions must actually be observable this sweep.
        scene = frustum._collect(replace(view, scans=view.scans[-1:]), detail)
        p = scene.points
        endpoint = np.flatnonzero(np.all(p.xyz == value.surface_enu, axis=1) & p.inside())
        if not len(endpoint):
            return "first_return_conflict"
        j = int(endpoint[0])
        z = p.z[j]
        detail["row"] = int(p.row[j])
        closer = p.inside(.55) & (p.z < .65*z) & (p.z < z-.6)
        detail["nearer"] = p.row[closer].tolist()
        # A lone foreground echo can be a twig. It still rules out a
        # measurement immediately behind it or a gross depth mismatch.
        if np.any(p.z[closer] < .25*z) or np.any(np.linalg.norm(p.uv[closer]-p.uv[j], axis=1) <= 2.):
            return "nearer_obstruction"
        if closer.sum() >= 3:
            axes = np.linalg.eigvalsh(np.cov(p.xy[closer].T, bias=True))
            if axes[0] > .035**2:
                return "nearer_obstruction"
        layer = p.inside() & (abs(p.z-z) <= .14+.10*z)
        detail["current_rows"] = p.row[layer].tolist()
        if layer.sum() < 3:
            return "sparse_primary"
        xy = p.uv[layer]
        area = cv2.contourArea(cv2.convexHull(xy.astype(np.float32)))
        if area < 1.:
            return "collinear_primary"
        checked = _check_sweeps(view, scene, detail)
        if checked is not None and checked != value:
            return "secondary_echo_support"
        mesh = frustum._mesh(scene, view.scans[-1].origin, layer, view.camera)
        frustum._fragmentation(p, mesh, view.camera, detail)
        return "preserved"
    except frustum._Abstain as exc:
        return str(exc)


def _abstain(why, proof):
    proof.update(decision=why, modality="abstain", depth_blocked=_blocked(why))
    return reject("single:"+why)


def _conflict(proof):
    return any(c.get("reason") == "interleaved_surfaces" for c in proof.get("components", []))


def _laser(view, bgr, proof):
    view = TargetView(view.camera, view.box, view.scans[-5:])
    primary = foreground.estimate(view)
    detail = {}
    proof.update(f1=asdict(primary), primary=detail, stamp_ns=view.camera.stamp_ns,
                 scan_stamps=[s.stamp_ns for s in view.scans])
    why = _primary(view, primary, detail)
    detail["decision"] = why
    if why == "preserved":
        proof.update(decision="accepted", modality="f1_laser")
        return _raw(primary, view, detail["row"], proof)
    if _blocked(why) and why != "perforated_core":
        return _abstain(why, proof)
    # Freeze the F10 tests but supply zero auxiliary exposures.
    central = proof["frustum"] = {}
    value = frustum.supplement(_EMPTY, view, bgr, (), evidence=central)
    if value.surface_enu is not None and why != "perforated_core":
        proof.update(decision="accepted", modality="frustum_laser")
        return _raw(value, view, central["selected_row"], proof)
    reason = central["decision"] if why != "perforated_core" else why
    if _conflict(central):
        return _abstain("interleaved_surfaces", proof)
    if reason not in ("perforated_core", "no_connected_sheet", "no_supported_sheet"):
        return _abstain(reason, proof)
    physical = proof["radial"] = {}
    try:
        value = radial.recover(view, physical)
    except frustum._Abstain as exc:
        physical["decision"] = str(exc)
        if _conflict(physical):
            return _abstain("interleaved_surfaces", proof)
        return _abstain(str(exc) if _blocked(str(exc)) else reason, proof)
    if reason == "perforated_core" and not physical.get("bypass"):
        return _abstain(reason, proof)
    if why == "perforated_core":
        # A conflict resolved by measured parallax of the two sensor
        # origins may restore F1 only on the actual selected beam sheet.
        row = detail["row"]
        scene = next(c for c in physical["components"] if c.get("row") == physical["selected_row"])
        if row not in scene["members"]:
            return _abstain("inconsistent_primary", proof)
        detail["decision"] = "preserved_after_bypass"
        proof.update(decision="accepted", modality="f1_laser")
        return _raw(primary, view, row, proof)
    proof.update(decision="accepted", modality="radial_laser")
    return _raw(value, view, physical["selected_row"], proof)


def laser(view: TargetView, bgr=None, *, evidence=None) -> Estimate:
    """F11L. Prefer measured F1. No depth field or extra camera input is used."""
    proof = {} if evidence is None else evidence
    proof.clear()
    if not isinstance(view, TargetView):
        return _abstain("invalid_view", proof)
    try:
        return _laser(view, bgr, proof)
    except _Occluded:
        if proof.get("modality") == "f1_laser":
            proof["primary"]["decision"] = "nearer_obstruction"
        return _abstain("nearer_obstruction", proof)
    except (ValueError, cv2.error, np.linalg.LinAlgError):
        proof.update(decision="invalid_geometry", modality="abstain", depth_blocked=True)
        return reject("single:invalid_geometry")


def _registered(bgr, inner, proof):
    """Veto a depth silhouette supported substantially better at a displaced location.

    Textureless RGB provides no vote. A symmetric reflection of exactly the
    same surface cannot be distinguished on one exposure and is not a vote.
    """
    if bgr is None:
        return True
    if not isinstance(bgr, np.ndarray) or bgr.dtype != np.uint8 or bgr.shape != (512, 512, 3):
        return False
    rgb = cv2.resize(bgr, (256, 256), interpolation=cv2.INTER_AREA)
    edge = cv2.Canny(rgb, 60., 120.)
    kernel = np.ones((3, 3), np.uint8)
    outer = cv2.dilate(inner.astype(np.uint8), kernel)
    y, x = np.nonzero((outer != 0) & ~inner)
    if len(x) < 12 or not edge.any():
        proof["registration"] = "unobservable"
        return True
    distance = cv2.distanceTransform((edge == 0).astype(np.uint8), cv2.DIST_L2, 5)
    def score(a, b):
        ok = (a >= 0) & (a < 256) & (b >= 0) & (b < 256)
        return float(np.count_nonzero(distance[b[ok], a[ok]] <= 1.5)/len(x))
    here = score(x, y)
    alternatives = [(255-x, y), (x, 255-y)]
    for offset in (-16, -12, -8, -4, 4, 8, 12, 16):
        alternatives.extend([(x+offset, y), (x, y+offset)])
    other = max(score(a, b) for a, b in alternatives)
    proof["registration"] = dict(aligned=here, alternative=other, samples=len(x))
    return other < max(.45, here+.18)


def _direct(baseline, view, packet, bgr, proof):
    """Native slant backup. Current beams can negate it, never manufacture it."""
    g = relief._native_grid(packet, proof)
    if g is None:
        return baseline
    inner = near_pair._surface(g, proof)
    if inner is None:
        return baseline
    rays = relief._latest(view, proof)
    coverage = "uncovered"
    if rays is not None:
        if not 0 <= packet.camera.stamp_ns-rays.stamp <= FRESH_NS:
            proof["near"] = "unsynchronized_scan"
            return baseline
        if rays.origin[2] >= np.min(g.z[inner])-.04:
            proof["near"] = "unsupported_beam_origin"
            return baseline
        rays = near_pair._rays(rays)
        matches, contrary, visible, bypass, crossed = relief._votes(rays, packet.camera.K, g, inner)
        cells = relief._cells(matches, rays, g)
        proof.update(agree=relief._record(matches, rays, cells),
                     opposite_rows=rays.row[contrary[:, 0]].tolist(), visible=visible,
                     bypass=bypass, crossed=crossed)
        if len(contrary):
            proof["near"] = "physical_contradiction"
            return baseline
        if len(matches):
            coverage = "shared"
        elif visible:
            proof["near"] = "unverified_overlap"
            return baseline
    # F4N is run without pseudo-coincidences from the offset scanner.
    # Agreement is checked above only in the actual common sight lines.
    candidate = near_backup.supplement(baseline, replace(view, scans=()), packet)
    if candidate.surface_enu is None:
        proof["near"] = candidate.reason.split(":")[-1]
        return baseline
    camera = packet.camera
    uv, _ = camera.project(candidate.surface_enu)
    u, v = np.rint(uv).astype(int)
    if not inner[v, u] or not g.core[v, u]:
        proof["near"] = "different_native_surface"
        return baseline
    pixel = [int(u), int(v)]
    slant = float(packet.depth_m[v, u])
    physical = camera.origin+camera.rays(pixel)*slant
    if not .30 <= slant <= 3. or not np.array_equal(physical, candidate.surface_enu):
        raise ValueError("native endpoint")
    # Three real backing banks are needed without broad laser agreement.
    # Nothing beyond either physical cutoff contributes even a negative vote.
    sides = proof["cliffs"]
    core = inner & g.core
    bins = frustum._cells(np.column_stack([g.x[core], g.y[core]]), 8)
    occupied = np.unique(bins)
    proof.update(coverage=coverage, core_cells=occupied.tolist(), retained_core=int(core.sum()))
    if sum(sides) < 3 or len(occupied) < 9 or core.sum() < .35*g.core.sum():
        proof["near"] = "weak_native_boundary"
        return baseline
    if not _registered(bgr, inner, proof):
        proof["near"] = "displaced_contour"
        return baseline
    if _occluded(view, physical, proof):
        proof["occlusion"]["candidate_native_pixel"] = pixel
        raise _Occluded
    proof.update(modality="native_"+coverage, near="accepted", native_pixel=pixel,
                 endpoint_enu=physical.tolist(), slant_m=slant,
                 camera_origin=camera.origin.tolist(), direction_enu=camera.rays(pixel).tolist())
    return replace(candidate, reason="single_native_"+coverage)


def supplement(baseline: Estimate, view: TargetView, depth_view=None, *, bgr=None, evidence=None) -> Estimate:
    """F11. Add only a new measured endpoint to an eligible F11L abstention."""
    proof = {} if evidence is None else evidence
    proof.clear()
    if baseline.surface_enu is not None:
        proof.update(modality="preserved", near="preserved")
        return baseline
    proof["modality"] = "abstain"
    if _blocked(baseline.reason):
        proof["near"] = "laser_conflict"
        return baseline
    if not near_backup._aligned(view, depth_view) or depth_view.depth_m is None:
        proof["near"] = "no_native_packet"
        return baseline
    proof.update(depth_ns=depth_view.camera.stamp_ns,
                 depth_offset_ns=depth_view.camera.stamp_ns-view.camera.stamp_ns)
    try:
        detail = proof["pair"] = {}
        paired = near_pair.supplement(baseline, view, depth_view, evidence=detail)
        if detail.get("contrary_count", 0):
            proof["near"] = "physical_contradiction"
            return baseline
        if paired.surface_enu is not None:
            proof.update(near="accepted", modality="paired_laser", native_pixel=detail["native_pixel"])
            return _raw(paired, view, detail["selected_row"], proof)
        return _direct(baseline, view, depth_view, bgr, proof)
    except _Occluded:
        proof.update(modality="abstain", near="nearer_obstruction")
        return baseline
    except (ValueError, cv2.error, np.linalg.LinAlgError):
        proof.update(modality="abstain", near="invalid_geometry")
        return baseline


def estimate(view: TargetView, bgr=None, depth_view=None, *, evidence=None) -> Estimate:
    """AirSim and ROS share this read-only, single-station entry point."""
    proof = {} if evidence is None else evidence
    proof.clear()
    proof.update(laser={}, near={})
    baseline = laser(view, bgr, evidence=proof["laser"])
    return supplement(baseline, view, depth_view, bgr=bgr, evidence=proof["near"])
