"""F13. Angularly balanced excess depth in a detector window relative to its measured collar."""
from dataclasses import dataclass

import cv2
import numpy as np

from . import foreground, near_backup, near_pair, relief, single
from ._ranging_geometry import FRESH_NS, HISTORY_NS, Returns, box_pixels, reject
from .contracts import Estimate, TargetView


__all__ = ("laser", "supplement", "estimate")
_STEP, _FINE, _WIDE = .005, .040, .100
_BLOCK = ("competing_modes", "pierced_mode", "disconnected_mode", "obscured_mode",
          "invalid_view", "invalid_geometry")


class _Reject(Exception):
    pass


def _need(ok, reason):
    if not ok:
        raise _Reject(reason)


def _coord(z):
    return np.log1p(z/3.)


def _depth(x):
    return 3.*np.expm1(x)


def _cells(q):
    x, y = np.floor((q+1.)*4.).astype(np.int64).T
    return x+65536*y


def _median(values, weights):
    order = np.argsort(values, kind="stable")
    w = np.cumsum(weights[order])
    return float(values[order[np.searchsorted(w, .5*w[-1])]])


def _collect(view, proof):
    _need(view.scans, "no_scan")
    cam, current = view.camera, view.scans[-1]
    age = cam.stamp_ns-current.stamp_ns
    proof.update(stamp_ns=cam.stamp_ns, scan_ns=current.stamp_ns, age_ns=age, frames=[])
    _need(0 <= age <= FRESH_NS, "stale_scan")
    center, half = box_pixels(view)
    _need(min(half) >= 1.5, "unresolved_box")
    limits = half+np.maximum(.8*half, 12.)
    sources = []
    context = None
    for scan in reversed(view.scans[-5:]):
        dt = cam.stamp_ns-scan.stamp_ns
        if dt > HISTORY_NS:
            break
        record = dict(stamp_ns=scan.stamp_ns, origin=scan.origin.tolist(), raw=len(scan.points_enu))
        proof["frames"].append(record)
        if np.linalg.norm(scan.origin-current.origin) > .02:
            record["ignored"] = "moving_origin"
            continue
        start = (scan.origin-cam.origin) @ cam.optical_to_enu
        end = (scan.points_enu-cam.origin) @ cam.optical_to_enu
        length = np.linalg.norm(end-start, axis=1)
        idx = np.flatnonzero((length >= .14999) & (length <= 70.05))
        if not len(idx):
            _need(scan is not current, "empty_scan")
            continue
        rays = near_pair._rays(relief._Rays(start, end[idx], idx, scan.stamp_ns))
        uv = relief._project(rays.end, cam.K)
        if scan is current:
            # All real projected first hits can interrupt a proposed edge,
            # including different layers, subpixel neighbours and rays
            # beyond the histogram collar.
            context = uv[rays.end[:, 2] > .01]
            context = context[np.argsort(context[:, 0], kind="stable")]
        keep = (rays.end[:, 2] > .01) & (abs(uv-center) < limits).all(axis=1)
        rows = rays.row[keep]
        record.update(first=len(rays.row), collar_and_box=len(rows))
        if not len(rows):
            _need(scan is not current, "empty_window")
            continue
        sources.append(Returns(scan.points_enu[rows], uv[keep], (uv[keep]-center)/half,
                               rays.end[keep, 2], np.full(len(rows), dt), rows))
    _need(sources, "empty_window")
    p = Returns(*(np.concatenate([getattr(block, k) for block in sources]) for k in Returns.__annotations__))
    _, key = np.unique(np.floor(p.uv), axis=0, return_inverse=True)
    # At one camera pixel, time has priority over depth, then nearest first.
    p = p.take(relief._first(key.ravel(), p.age, p.z, p.uv[:, 0], p.uv[:, 1]))
    now = p.age == age
    n = int((now & p.inside()).sum())
    proof.update(current=n, distinct=len(p.z), history=int((~now).sum()))
    _need(n >= 3, "sparse_current")
    return p, now, context


def _weights(keys, selected):
    """Each independently observed angular cell has one unit of mass."""
    weight = np.zeros(len(keys))
    js = np.flatnonzero(selected)
    if len(js):
        _, idx, n = np.unique(keys[js], return_inverse=True, return_counts=True)
        weight[js] = 1./(len(n)*n[idx.ravel()])
    return weight


def _smooth(hist, width):
    steps = int(round(width/_STEP))
    kernel = 1.-abs(np.arange(-steps, steps+1))/steps
    return np.convolve(hist, kernel, mode="same")


@dataclass(frozen=True)
class _Mode:
    x: float
    score: float
    ids: np.ndarray
    reps: np.ndarray
    mass: float


def _modes(p, now, proof, *, native=False):
    inside = p.inside()
    current = now & inside
    ring = now & ~inside
    cells = _cells(p.xy)
    _need(len(np.unique(cells[ring])) >= 4, "inadequate_reference")
    _need(len(np.unique(foreground._side(p.xy[ring]))) >= 2, "one_sided_reference")
    # A measured external plane need not have a narrow raw depth histogram.
    # Project its inverse-Z model to the actual directions before subtraction.
    planes = foreground._planes(p.take(ring))
    residual = abs(foreground._design(p) @ planes.T-1.)
    tolerance = (.012+.014/p.z) if native else (.018+.055/p.z)
    continued = (residual <= tolerance[:, None]).any(axis=1)
    foreground_mask = inside & ~continued
    proof.update(planes=len(planes), continuation=int((current & continued).sum()),
                 ring_cells=len(np.unique(cells[ring])))
    _need((current & ~continued).sum() >= 3, "continued_plane")
    x = _coord(p.z)
    index = np.rint(x/_STEP).astype(int)
    length = max(48, int(index.max())+22)
    fields = []
    for use in (now, np.ones(len(now), bool)):
        mass = _weights(cells, inside & use)
        # Subtract density of real outer returns. Unobserved directions
        # supply neither occupied nor free space in either distribution.
        weight = foreground_mask*mass-_weights(cells, ~inside & use)
        hist = np.bincount(index, weight, minlength=length)
        fields.append((_smooth(hist, _FINE), _smooth(hist, _WIDE), mass))
    current_narrow, _, mass = fields[0]
    narrow = .72*fields[0][0]+.28*fields[1][0]
    broad = .72*fields[0][1]+.28*fields[1][1]
    # Wide bandwidth may stabilize the rank of a narrow peak. It cannot
    # create one or add an endpoint to it.
    score = .8*narrow+.2*broad
    peaks = np.flatnonzero((narrow > np.r_[0., narrow[:-1]]) &
                           (narrow >= np.r_[narrow[1:], 0.]) &
                           (narrow >= .04) & (current_narrow >= .04))
    ranked = peaks[np.argsort(-score[peaks], kind="stable")]
    proof["peaks"] = []
    candidates = []
    active = current & ~continued
    for k in ranked:
        center = k*_STEP
        seed = active & (abs(x-center) <= _FINE)
        if seed.sum() < 3:
            continue
        center = _median(x[seed], mass[seed])
        if any(abs(m.x-center) < _FINE for m in candidates):
            continue
        ids = np.flatnonzero(active & (abs(x-center) <= _FINE))
        if len(ids) < 3:
            continue
        reps = ids[relief._first(cells[ids], abs(x[ids]-center),
                                np.linalg.norm(p.xy[ids], axis=1), p.uv[ids, 0], p.uv[ids, 1])]
        if len(reps) < 3:
            continue
        q = p.xy[reps]
        if min(np.ptp(q, axis=0)) < .06 or np.max(abs(q), axis=1).min() > .82:
            continue
        strength = float(mass[ids].sum())
        if strength < .05:
            continue
        m = _Mode(center, float(score[k]), ids, reps, strength)
        candidates.append(m)
        proof["peaks"].append(dict(z=float(_depth(center)), x=float(center), score=m.score, mass=m.mass,
                                   current=float(current_narrow[k]), narrow=float(narrow[k]),
                                   wide=float(broad[k]), cells=cells[reps].tolist(),
                                   rows=p.row[reps].tolist()))
    _need(candidates, "no_excess_mode")
    best = candidates[0]
    for other in candidates[1:]:
        a, b = np.sort(np.rint([best.x/_STEP, other.x/_STEP]).astype(int))
        valley = float(narrow[a:b+1].min())
        apart = abs(best.x-other.x) >= 2.*_FINE or valley < .55*min(best.score, other.score)
        if apart and other.score >= .20*best.score and other.mass >= .20*best.mass:
            raise _Reject("competing_modes")
    # Grid balancing can undercount a narrow column of opposing directions,
    # and even the narrow kernel can straddle two distant, parallel planes.
    # Inspect real unbinned first hits before permitting either case.
    if not native:
        _separation(p, active, best, proof)
    return best


def _separation(p, active, mode, proof):
    ordered = np.flatnonzero(active)
    ordered = ordered[np.argsort(p.z[ordered], kind="stable")]
    z = p.z[ordered]
    cuts = np.flatnonzero(np.diff(z) > .025+.012*z[:-1])+1
    if not len(cuts):
        return
    banks = np.split(ordered, cuts)
    center = float(_depth(mode.x))
    front = min(banks, key=lambda ids: float(abs(p.z[ids]-center).min()))
    count = len(np.intersect1d(front, mode.ids))
    proof["strata"] = [dict(count=len(ids), lo=float(p.z[ids[0]]), hi=float(p.z[ids[-1]]))
                       for ids in banks]
    _need(count >= 3 and np.isin(mode.reps, front).all(), "competing_modes")
    for ids in banks:
        if ids is front or len(ids) < max(3., .2*count):
            continue
        core = p.xy[ids]
        if len(np.unique(_cells(core))) >= 2 and np.min(np.max(abs(core), axis=1)) <= .85:
            raise _Reject("competing_modes")


def _neighbours(context, a, b, square):
    """An observed first return in the open diameter disk breaks this Gabriel edge."""
    center = .5*(a+b)
    radius = .5*np.sqrt(square)
    left, right = np.searchsorted(context[:, 0], [center[0]-radius, center[0]+radius])
    offset = context[left:right]-center
    d2 = np.einsum("ij,ij->i", offset, offset)
    return not (d2 < .25*square-1.e-6*max(1., square)).any()


def _boundaries(view, p, now, mode, proof, context):
    """Independent adjacent front and rear first returns on two different banks."""
    cam, scan = view.camera, view.scans[-1]
    q = p.xy
    middle = np.median(q[mode.reps], axis=0)
    front = mode.ids
    z = float(_depth(mode.x))
    # A frame edge supplies no optical witness beyond it, even if the
    # scanner happened to observe there. Check only the detector support,
    # never a preferred location in the image.
    extent = np.array([cam.width, cam.height])
    center, half = box_pixels(view)
    borders = np.column_stack((center-half < 1., center+half > extent-1.)).ravel()
    touching = borders.reshape(2, 2).any(axis=1)
    if touching.any():
        outside = (p.uv < 1.) | (p.uv >= extent-1.)
        joined = now & (abs(_coord(p.z)-mode.x) <= _FINE) & p.inside(1.25)
        _need(not (outside[joined] & touching).any(), "clipped_surface")
    hull = cv2.convexHull(q[front].astype(np.float32))
    proof["footprint"] = cv2.pointPolygonTest(hull, (0., 0.), True)
    _need(proof["footprint"] >= .04 and np.linalg.norm(q[front], axis=1).min() <= .45,
          "hollow_window")
    if len(mode.reps) >= 12:
        _need((now & p.inside(.25)).any(), "hollow_window")
    _gaps(p.uv[front], proof)
    slant = np.linalg.norm(p.xyz-scan.origin, axis=1)
    back = now & (p.z > z+.065+.05*z)
    back[front] = False
    behind = np.flatnonzero(back)
    _need(len(behind) >= 2, "missing_rear")
    # Search actual optical neighbours. The scanner can be displaced, so a
    # range step must be positive from *both* sensor origins.
    radius = float(np.clip(np.linalg.norm(box_pixels(view)[1])*.55, 12., 36.))
    focal = min(cam.K[0, 0], cam.K[1, 1])
    records = []
    for start in range(0, len(front), 64):
        ids = front[start:start+64]
        gap = p.uv[ids, None]-p.uv[behind]
        square = np.einsum("ijk,ijk->ij", gap, gap)
        factor = 1.04+1.5*np.sqrt(square)/focal
        valid = ((square <= radius**2) & (p.z[behind] > factor*p.z[ids, None]+.055)
                 & (slant[behind] > 1.03*slant[ids, None]+.055))
        # A background patch in the middle of the object is not a rim.
        toward = q[behind]-middle
        a = q[ids]-middle
        valid &= np.einsum("ijk,ik->ij", toward[None]-a[:, None], a) > 0.
        best = np.argmin(np.where(valid, square, np.inf), axis=1)
        for k in np.flatnonzero(valid.any(axis=1)):
            records.append((float(square[k, best[k]]), int(ids[k]), int(behind[best[k]])))
    used, outside, contacts = set(), set(), []
    cells = _cells(q)
    interrupted = 0
    for square, i, j in sorted(records):
        if cells[i] not in used and j not in outside:
            if not _neighbours(context, p.uv[i], p.uv[j], square):
                interrupted += 1
                continue
            used.add(cells[i])
            outside.add(j)
            contacts.append((i, j))
    a, b = np.asarray(contacts, int).reshape(-1, 2).T
    sector = foreground._side(q[b]-middle)
    proof.update(edges=np.column_stack((p.row[a], p.row[b])).tolist(), sectors=sector.tolist(),
                 interrupted_edges=interrupted)
    if borders.any():
        measured = ((p.uv[b] >= 0.) & (p.uv[b] < extent)).all(axis=1)
        _need(np.isin(np.flatnonzero(borders), sector[measured]).all(), "clipped_surface")
    _need(len(a) >= 2 and len(np.unique(sector)) >= 2 and
          np.linalg.norm(np.ptp(q[a], axis=0)) >= .22, "no_two_banks")


def _gaps(pixels, proof):
    """Reject disjoint equal-Z objects. Dilation never generates support."""
    if len(pixels) < 6:
        return
    sample = np.linspace(0, len(pixels)-1, min(len(pixels), 128), dtype=int)
    # A spinning scanner's inter-ring angle can be much larger than its
    # horizontal spacing. Estimate the two pitches independently.
    spacings = ([], [])
    for start in range(0, len(sample), 16):
        ids = sample[start:start+16]
        gap = pixels[ids, None]-pixels
        dd = np.einsum("ijk,ijk->ij", gap, gap)
        dd[np.arange(len(ids)), ids] = np.inf
        for axis in (0, 1):
            sector = abs(gap[..., axis]) >= abs(gap[..., 1-axis])
            nearest = np.sqrt(np.where(sector, dd, np.inf).min(axis=1))
            spacings[axis].extend(nearest[np.isfinite(nearest)])
    pitch = np.array([np.median(s) if s else 1. for s in spacings])
    radius = np.clip(np.ceil(.8*pitch), 1, 16).astype(int)
    u, v = np.floor(pixels-pixels.min(axis=0)).astype(int).T
    mask = np.zeros((v.max()+1, u.max()+1), np.uint8)
    mask[v, u] = 1
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, tuple(map(int, 2*radius+1)))
    _, labels = cv2.connectedComponents(cv2.dilate(mask, kernel))
    counts = np.bincount(labels[v, u])[1:]
    proof.update(sample_spacing_px=pitch.tolist(), islands=counts.tolist())
    _need(counts.max() > .80*len(u), "disconnected_mode")


def _alternation(view, p, now, mode, proof):
    """Is a repeated rear bank surrounded by this mode in physical beam angles?"""
    scan = view.scans[-1]
    vec = (p.xyz-scan.origin) @ view.camera.optical_to_enu
    dist = np.linalg.norm(vec, axis=1)
    unit = vec/dist[:, None]
    front = mode.ids
    z = float(_depth(mode.x))
    rear = np.flatnonzero(now & p.inside(.85) & (p.z > z+.08+.085*z))
    if len(rear) < 3:
        return
    # Project onto a local tangent plane for angular ordering only.
    n = unit[front].mean(axis=0)
    n /= max(np.linalg.norm(n), 1.e-8)
    u = np.cross(n, np.eye(3)[np.argmin(abs(n))])
    u /= max(np.linalg.norm(u), 1.e-8)
    xy = np.column_stack((unit@u, unit@np.cross(n, u)))/np.maximum(.05, unit@n)[:, None]
    opposed, enclosed = [], []
    radii = []
    actual = unit[now]
    for start in range(0, len(rear), 64):
        ids = rear[start:start+64]
        # The fourth neighbour in *all* true current directions measures
        # the local angular pitch, independently of which layer won. On
        # dense scans the original bounded neighbourhood is sufficient.
        arc = unit[ids, None]-actual
        dist2 = np.einsum("ijk,ijk->ij", arc, arc)
        fourth = np.sqrt(np.partition(dist2, 4, axis=1)[:, 4])
        radius = np.clip(1.8*fourth, .06, .16)
        radii.extend(radius.tolist())
        gap = unit[ids, None]-unit[front]
        local = (np.einsum("ijk,ijk->ij", gap, gap) <= radius[:, None]**2)
        local &= dist[ids, None] > dist[front]*1.04+.07
        for k in np.flatnonzero(local.sum(axis=1) >= 2):
            nearby = front[local[k]]
            x, y = (xy[nearby]-xy[ids[k]]).T
            angle = np.sort(np.arctan2(y, x))
            if np.max(np.diff(np.r_[angle, angle[0]+2.*np.pi])) <= np.pi+.35:
                opposed.append(int(ids[k]))
                if len(nearby) >= 3:
                    # A few local holes can be hidden by the area of a
                    # large, otherwise coherent layer. Count a hard veto
                    # only with a finite inward margin on the beam plane.
                    hull = cv2.convexHull(xy[nearby].astype(np.float32))
                    margin = cv2.pointPolygonTest(hull, tuple(xy[ids[k]]), True)
                    if margin >= .0015:
                        enclosed.append(int(ids[k]))
    proof["neighbour_chords"] = [min(radii), max(radii)]
    proof["opposed_rows"] = p.row[opposed].tolist()
    proof["enclosed_rows"] = p.row[enclosed].tolist()
    _need(len(enclosed) < 3 or len(np.unique(_cells(p.xy[enclosed]))) < 2, "pierced_mode")
    # Compare local contradictions with interior directions. A dense rim
    # cannot outvote an empty or interleaved interior.
    interior = len(front)
    if len(opposed) >= 3:
        hull = cv2.convexHull(xy[front].astype(np.float32))
        interior = sum(cv2.pointPolygonTest(hull, tuple(pt), True) > 1.e-5 for pt in xy[front])
        proof["interior_directions"] = interior
    _need(len(opposed) < max(3., .2*interior), "pierced_mode")


def _laser(view, proof):
    p, now, context = _collect(view, proof)
    mode = _modes(p, now, proof)
    proof["members"] = p.row[mode.ids].tolist()
    _boundaries(view, p, now, mode, proof, context)
    _alternation(view, p, now, mode, proof)
    ids = mode.reps
    weights = np.exp(-.8*np.sum(p.xy[ids]**2, axis=1))
    slant = np.linalg.norm(p.xyz[ids]-view.camera.origin, axis=1)
    median = _median(slant, weights)
    cost = abs(slant-median)/(.07+.04*median)+.28*np.linalg.norm(p.xy[ids], axis=1)
    use = np.flatnonzero(np.max(abs(p.xy[ids]), axis=1) <= .9)
    shortlist = ids[use[np.argsort(cost[use], kind="stable")[:7]]]
    proof.update(median_m=median, shortlist=p.row[shortlist].tolist(), visibility=[])
    _need(len(shortlist) >= 3, "few_representatives")
    good = []
    for i in shortlist:
        rec = dict(row=int(p.row[i]))
        proof["visibility"].append(rec)
        rec["covered"] = single._occluded(view, p.xyz[i], rec)
        if not rec["covered"]:
            good.append(i)
    _need(len(good) >= max(3., .6*len(shortlist)), "obscured_mode")
    area = cv2.contourArea(cv2.convexHull(p.uv[good].astype(np.float32)))
    _need(area >= 1. and min(np.ptp(p.xy[good], axis=0)) >= .06, "thin_support")
    row = int(p.row[good[0]])
    proof.update(visible_rows=p.row[good].tolist(), decision="accepted", modality="contrast_laser")
    value = Estimate(tuple(p.xyz[good[0]]), None, "lidar", min(.93, .38+.5*mode.score),
                     len(ids), "contrast_laser")
    return single._raw(value, view, row, proof)


def laser(view: TargetView, *, evidence=None) -> Estimate:
    """F13L. The input is a box, calibrated central camera and real measured sweeps."""
    proof = {} if evidence is None else evidence
    proof.clear()
    try:
        _need(isinstance(view, TargetView), "invalid_view")
        return _laser(view, proof)
    except _Reject as exc:
        reason = str(exc)
    except single._Occluded:
        reason = "obscured_mode"
    except (ValueError, cv2.error, np.linalg.LinAlgError):
        reason = "invalid_geometry"
    proof.update(decision=reason, modality="abstain", depth_blocked=reason in _BLOCK)
    return reject("contrast:"+reason)


def _native_window(packet, proof):
    center, half = box_pixels(packet)
    _need(min(half) >= 3., "unresolved_native")
    v, u = np.indices((256, 256))
    d = packet.depth_m
    # Discard invalid and distant samples before computing a collar, a
    # denominator, a plane, a connected component or a conflict.
    source = np.where(np.isfinite(d) & (d >= .30) & (d <= 3.), d, 0.).astype(float)
    k = packet.camera.K
    z = source/np.sqrt(1.+((u-k[0, 2])/k[0, 0])**2+((v-k[1, 2])/k[1, 1])**2)
    x, y = (u-center[0])/half[0], (v-center[1])/half[1]
    g = relief._Grid(x, y, z, source, 1, float(min(k[0, 0], k[1, 1])))
    region = (z > 0.) & (abs(x) < 1.+max(.8, 6./half[0])) & (abs(y) < 1.+max(.8, 6./half[1]))
    proof.update(valid=int((region & g.inside).sum()), collar=int((region & ~g.inside).sum()))
    _need(proof["valid"] >= 12, "sparse_native")
    # A spatially constant slant radius is not an optical plane. Reject it
    # before the slant-to-Z transformation can create an apparent shape.
    _need(np.ptp(source[region]) > .006, "stuck_range")
    uv = np.column_stack((u[region], v[region]))
    row = (256*v[region]+u[region]).astype(int)
    p = Returns(packet.camera.origin+packet.camera.rays(uv)*source[region, None],
                uv, np.column_stack([x[region], y[region]]), z[region], np.zeros(len(row), int), row)
    mode = _modes(p, np.ones(len(row), bool), proof, native=True)
    # A peak is not a mask. Trace the original four-connected surface
    # through modest local changes of depth and remove its one-pixel rim.
    labels = near_backup._connected(z > 0., z)
    support = np.bincount(labels.flat[p.row[mode.ids]])
    leader = int(support.argmax())
    _need(leader != 0 and support[leader] >= .75*support.sum(), "fragmented_native")
    patch = labels == leader
    inside = patch & g.inside
    _need(not (patch[:, [0, -1]].any() or patch[[0, -1]].any()), "clipped_native")
    n = int(inside.sum())
    core = int((patch & g.core).sum())
    spill = int((patch & ~g.inside).sum())
    proof.update(area=n, core=core, spill=spill)
    _need(n >= max(16, .10*g.inside.sum()) and spill <= .20*n and core >= .35*g.core.sum(),
          "unlocalized_native")
    # A distant offset copy or a clipped fringe is not a central layer.
    offset = np.array([np.median(x[inside]), np.median(y[inside])])
    proof["offset"] = offset.tolist()
    _need(max(abs(offset)) <= .30, "displaced_native")
    kernel = np.ones((3, 3), np.uint8)
    eroded = cv2.erode(patch.astype(np.uint8), kernel, borderType=cv2.BORDER_CONSTANT,
                       borderValue=0).astype(bool)
    med = cv2.medianBlur(source.astype(np.float32), 3)
    error = abs(source-med)
    stable = eroded & inside & (error <= .012+.008*source)
    pieces = near_backup._connected(stable, z)
    counts = np.bincount(pieces[g.core])
    _need(len(counts) > 1, "thin_native")
    inner = pieces == 1+int(counts[1:].argmax())
    _need(inner.sum() >= max(6., .38*n) and (inner & g.core).sum() >= .30*g.core.sum(),
          "fragmented_native")
    near = source[inner]
    noise = float(np.median(error[inner]))
    spread = float(np.ptp(np.percentile(near, [10., 90.])))
    proof.update(noise=noise, spread=spread, interior=int(inner.sum()))
    _need(spread >= max(.004, 6.*noise) and noise < .012 and
          np.median(abs(near-np.median(near))) >= .0008, "stuck_or_noisy")
    retained = patch & (cv2.dilate(inner.astype(np.uint8), kernel) > 0)
    _coherent(source, inner, retained, proof)
    _native_banks(g, retained, error, proof)
    return g, inner


def _coherent(source, inner, retained, proof):
    """A noisy constant radius must not become a surface merely by division by ray length."""
    results = proof["trends"] = []
    # All three points are direct measurements on the same connected
    # patch. A valid child of the one-pixel erosion is used as the
    # midpoint, so no triplet can wrap across an image boundary.
    for axis in (0, 1):
        valid = inner & np.roll(retained, 1, axis) & np.roll(retained, -1, axis)
        a, b, c = np.roll(source, 1, axis)[valid], source[valid], np.roll(source, -1, axis)[valid]
        change = float(np.median(abs(c-a))) if len(b) else 0.
        curvature = float(np.median(abs(a-2.*b+c))) if len(b) else 0.
        results.append(dict(axis=axis, count=len(b), change=change, curvature=curvature,
                            coherent=len(b) >= 6 and change > 1.e-6 and change >= 2.*curvature))
    _need(any(r["coherent"] for r in results), "incoherent_range")


def _native_banks(g, patch, error, proof):
    """Each bank needs measured discontinuities on independent scanlines."""
    banks = proof["banks"] = []
    used = set()
    for axis, along, across in ((1, g.x, g.y), (0, g.y, g.x)):
        for sign in (-1, 1):
            low = g.z + .075 + (.035+1.8/g.focus)*g.z
            a = np.roll(g.z, -sign, axis)
            b = np.roll(g.z, -2*sign, axis)
            good = (patch & g.inside & (along*sign > .18) & (abs(across) < .95)
                    & (a > low) & (b > low) & (abs(b-a) < .025+.03*np.minimum(a, b)))
            border = slice(-2, None) if sign > 0 else slice(None, 2)
            if axis:
                good[:, border] = False
            else:
                good[border] = False
            front = np.flatnonzero(good)
            delta = sign*(1 if axis else 256)
            # No common rear pixel may count for two apparently distinct sides.
            if used:
                front = front[~np.isin(front, list(used)) & ~np.isin(front+delta, list(used))
                              & ~np.isin(front+2*delta, list(used))]
            lines = front//256 if axis else front % 256
            front = front[np.unique(lines, return_index=True)[1]]
            rear = np.column_stack((front+delta, front+2*delta))
            samples = g.source.flat[rear.ravel()]
            accepted = (len(front) >= 3 and np.ptp(across.flat[front]) >= .30 and
                        np.ptp(np.percentile(samples, [10, 90])) >=
                        max(.004, 5.*np.median(error.flat[rear.ravel()])) and
                        np.median(abs(samples-np.median(samples))) >= .0008)
            if accepted:
                used.update(rear.ravel().tolist())
                used.update(front.tolist())
            banks.append(dict(axis=axis, sign=sign, accepted=bool(accepted),
                              pixels=np.column_stack((front, rear)).tolist()))
    _need(sum(b["accepted"] for b in banks) >= 3, "missing_native_banks")


def _native(view, packet, proof):
    g, inner = _native_window(packet, proof)
    rays = relief._latest(view, proof)
    coverage = "uncovered"
    if rays is not None:
        _need(0 <= packet.camera.stamp_ns-rays.stamp <= FRESH_NS, "unsynchronized_scan")
        _need(rays.origin[2] < g.z[inner].min()-.04, "unsupported_origin")
        rays = near_pair._rays(rays)
        agree, oppose, visible, bypass, crossed = relief._votes(rays, packet.camera.K, g, inner)
        proof.update(agree=relief._record(agree, rays, relief._cells(agree, rays, g)),
                     opposed_rows=rays.row[oppose[:, 0]].tolist(), visible=visible, bypass=bypass,
                     crossed=crossed)
        _need(not len(oppose), "physical_contradiction")
        _need(len(agree) or not visible, "unverified_overlap")
        if len(agree):
            coverage = "shared"
    v, u = np.nonzero(inner & g.core)
    depth = g.source[v, u]
    radius = np.hypot(g.x[v, u], g.y[v, u])
    cost = radius+.12*abs(depth-np.median(depth))/(.06+.04*np.median(depth))
    i = int(np.argmin(cost))
    pixel = [int(u[i]), int(v[i])]
    slant = float(depth[i])
    cam = packet.camera
    direction = cam.rays(pixel)
    point = cam.origin+direction*slant
    _need(not single._occluded(view, point, proof), "obscured_native")
    proof.update(modality="native_"+coverage, near="accepted", native_pixel=pixel, slant_m=slant,
                 endpoint_enu=point.tolist(), direction_enu=direction.tolist(), camera_origin=cam.origin.tolist())
    return Estimate(tuple(point), None, "near_depth", .55 if coverage == "shared" else .45,
                    int(len(depth)), "contrast_native_"+coverage)


def supplement(baseline: Estimate, view: TargetView, depth_view=None, *, evidence=None) -> Estimate:
    """F13. Preserve every laser measurement. Only native slant measurements can supplement it."""
    proof = {} if evidence is None else evidence
    proof.clear()
    if baseline.surface_enu is not None:
        proof.update(near="preserved", modality="preserved")
        return baseline
    proof.update(modality="abstain")
    if baseline.reason.split(":")[-1] in _BLOCK:
        proof["near"] = "laser_conflict"
        return baseline
    if not near_backup._aligned(view, depth_view) or depth_view.depth_m is None:
        proof["near"] = "no_native_packet"
        return baseline
    proof.update(depth_ns=depth_view.camera.stamp_ns,
                 depth_offset_ns=depth_view.camera.stamp_ns-view.camera.stamp_ns)
    try:
        return _native(view, depth_view, proof)
    except _Reject as exc:
        proof["near"] = str(exc)
    except (ValueError, cv2.error, np.linalg.LinAlgError):
        proof["near"] = "invalid_geometry"
    return baseline


def estimate(view: TargetView, depth_view=None, *, evidence=None) -> Estimate:
    proof = {} if evidence is None else evidence
    proof.clear()
    proof.update(laser={}, near={})
    bare = laser(view, evidence=proof["laser"])
    return supplement(bare, view, depth_view, evidence=proof["near"])
