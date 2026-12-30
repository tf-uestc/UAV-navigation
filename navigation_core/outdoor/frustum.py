"""F10. Measured laser surfaces on the full angular boundary of a detection."""
from dataclasses import dataclass, replace

import cv2
import numpy as np

from . import foreground, near_pair, relief, visibility
from ._ranging_geometry import FRESH_NS, HISTORY_NS, Returns, box_pixels
from .contracts import Estimate, TargetView


__all__ = ("supplement",)


class _Abstain(Exception):
    pass


def _need(ok, reason):
    if not ok:
        raise _Abstain(reason)


def _count(mask):
    return int(np.count_nonzero(mask))


def _unique(keys):
    return len(np.unique(keys))


@dataclass(frozen=True)
class _Scan:
    points: Returns
    visible: np.ndarray
    sample: np.ndarray
    extra: tuple


def _sweep(cam, scan, center, limits):
    # First in physical beam coordinates, before applying any camera crop.
    start = (scan.origin-cam.origin) @ cam.optical_to_enu
    end = (scan.points_enu-cam.origin) @ cam.optical_to_enu
    lengths = np.linalg.norm(end-start, axis=1)
    valid = np.flatnonzero((lengths >= .14999) & (lengths <= 70.05))
    if not len(valid):
        return None
    rays = near_pair._rays(relief._Rays(start, end[valid], valid, scan.stamp_ns))
    uv = relief._project(rays.end, cam.K)
    choice = np.flatnonzero((rays.end[:, 2] > .01) & np.all(abs(uv-center) < limits, axis=1))
    if not len(choice):
        return None
    # This expanded collar deliberately includes real hits outside the RGB.
    # Only in-frame hits may ever be selected. Each angular pixel gets one Z.
    _, bins = np.unique(np.floor(uv[choice]), axis=0, return_inverse=True)
    ids = choice[relief._first(bins.ravel(), rays.end[choice, 2], uv[choice, 1], uv[choice, 0])]
    return rays, ids, uv[ids]


def _collect(view, proof):
    cam = view.camera
    _need(view.scans, "no_scan")
    latest = view.scans[-1]
    proof.update(scan_ns=latest.stamp_ns, age_ns=cam.stamp_ns-latest.stamp_ns, frames=[],
                 camera_origin=cam.origin.tolist())
    _need(0 <= cam.stamp_ns-latest.stamp_ns <= FRESH_NS, "stale_scan")
    center, half = box_pixels(view)
    _need(min(half) >= 1.5, "unresolved_box")
    limits = half+np.maximum(16., .8*half)
    history = []
    for i, scan in enumerate(reversed(view.scans[-5:])):
        if cam.stamp_ns-scan.stamp_ns > HISTORY_NS:
            break
        info = dict(stamp_ns=scan.stamp_ns, rows=len(scan.points_enu), directions=0,
                    origin=scan.origin.tolist(), box=0)
        proof["frames"].append(info)
        if np.linalg.norm(scan.origin-latest.origin) > .02:
            info["skip"] = "moving_origin"
            continue
        sweep = _sweep(cam, scan, center, limits)
        if sweep is None:
            _need(i != 0, "empty_latest_sweep")
            continue
        rays, ids, uv = sweep
        rows = rays.row[ids]
        block = Returns(scan.points_enu[rows], uv, (uv-center)/half, rays.end[ids, 2],
                        np.full(len(rows), cam.stamp_ns-scan.stamp_ns), rows)
        info.update(beams=len(rays.row), directions=len(block.z), box=_count(block.inside()))
        if not i:
            _need(info["box"] >= 3, "sparse_current")
            primary = block
            all_xyz = scan.points_enu[rays.row]
            sample = ids
        else:
            if info["box"]:
                history.append(block.take(block.inside()))
    return _Scan(primary, all_xyz, sample, tuple(history))


def _cells(xy, bins=12):
    x, y = np.floor((xy+1.)*(.5*bins)).astype(int).clip(0, bins-1).T
    return y*bins+x


def _history(scene, cam):
    """At most one corroboration per current direction. No historical graph edges."""
    p = scene.points
    owner = np.full(len(p.z), -1, int)
    if not scene.extra:
        return owner, None
    old = Returns(*(np.concatenate([getattr(block, k) for block in scene.extra])
                    for k in Returns.__annotations__))
    ids = np.flatnonzero(np.all((p.uv >= 0.) & (p.uv < [cam.width, cam.height]), axis=1))
    x, y = np.floor(p.uv[ids]).astype(int).T
    binary = np.ones((cam.height, cam.width), np.uint8)
    binary[y, x] = 0
    _, labels = cv2.distanceTransformWithLabels(binary, cv2.DIST_L2, 5, labelType=cv2.DIST_LABEL_PIXEL)
    lookup = np.full(len(ids)+1, -1)
    lookup[labels[y, x]] = ids
    x, y = np.floor(old.uv).astype(int).T
    who = lookup[labels[y, x]]
    dist = np.linalg.norm(old.uv-p.uv[who], axis=1)
    band = .035+(.012+1.5*dist/cam.K[0, 0])*np.minimum(old.z, p.z[who])
    residual = abs(p.z[who]-old.z)
    # Newer measurements own a direction, even on disagreement. An older
    # beam cannot substitute for a conflicting exposure in the same pixel.
    unique = relief._first(y*cam.width+x, old.age, old.z)
    keep = (p.inside()[who] & (binary[y, x] > 0) & (dist >= 1.) & (dist <= 8.) & (residual <= band))
    use = unique[keep[unique]]
    if len(use):
        sel = use[relief._first(who[use], old.age[use], dist[use], residual[use])]
        owner[who[sel]] = sel
    return owner, old


@dataclass(frozen=True)
class _Mesh:
    edges: np.ndarray
    link: np.ndarray
    cut: np.ndarray
    triangles: np.ndarray


def _mesh(scene, origin, eligible, camera):
    """Adjacency uses measured incidence. A single line cannot join two sheets."""
    p = scene.points
    local = np.floor(p.uv).astype(int)
    local -= local.min(axis=0)
    w, h = local.max(axis=0)+2
    lookup = np.full((h, w), -1, dtype=int)
    lookup[local[:, 1], local[:, 0]] = np.arange(len(local))
    mesh = cv2.Subdiv2D((0, 0, int(w), int(h)))
    mesh.insert(local.astype(np.float32))
    triangles = np.rint(np.asarray(mesh.getTriangleList()).reshape(-1, 3, 2)).astype(int)
    _need(len(triangles), "no_measured_triangles")
    u, v = triangles.transpose(2, 0, 1)
    faces = lookup[v, u]
    faces = faces[(faces >= 0).all(axis=1)]
    _need(len(faces), "degenerate_mesh")
    sides = np.stack((faces[:, [0, 1]], faces[:, [1, 2]], faces[:, [2, 0]]), axis=1)
    edges, index = np.unique(np.sort(sides.reshape(-1, 2), axis=1), axis=0, return_inverse=True)
    i, j = edges.T
    vec = p.xyz.astype(float)-origin
    distance = np.linalg.norm(vec, axis=1)
    ray = vec/distance[:, None]
    separation = np.linalg.norm(ray[i]-ray[j], axis=1)
    tangent = np.minimum(distance[i], distance[j])*separation
    # Depth discontinuities are compared on camera rays. Because the
    # laser can be a metre behind the eye, neighbouring optical pixels
    # can have widely separated beam angles when their ranges differ.
    optical = camera.rays(p.uv)
    gap = np.linalg.norm(optical[i]-optical[j], axis=1)
    local = gap <= .096
    z = np.minimum(p.z[i], p.z[j])
    delta = abs(p.z[i]-p.z[j])
    # Allow varying relief over many short edges. Bound any individual link
    # in both physical beam coordinates and optical Z.
    connected = (local & (separation <= .061) & (delta <= .06+.115*z) &
                 (abs(distance[i]-distance[j]) <= .035+.014*z+1.65*tangent))
    cut = ~connected & (delta > .065+(.032+.90*gap)*z)
    use = eligible[faces].all(axis=1) & connected[index.reshape(-1, 3)].all(axis=1)
    # Reject collinear or arbitrarily thin triangles even if integer raster
    # rounding happens to give them positive area.
    a, b, c = p.uv[faces[use]].transpose(1, 0, 2)
    aa, bb = b-a, c-a
    height = abs(aa[:, 0]*bb[:, 1]-aa[:, 1]*bb[:, 0])
    longest = np.maximum.reduce([np.linalg.norm(d, axis=1) for d in (aa, bb, c-b)])
    valid = height >= .9*longest
    return _Mesh(edges[local], connected[local], cut[local], faces[use][valid])


def _fragmentation(p, mesh, camera, proof):
    """Test independent directions *before* dropping any isolated vertices.

    A split can cut one salt-and-pepper layer into disconnected fragments.
    Testing only a winning fragment would hide the opposite returns in the
    gaps. Form the angular hull of the nearer banks of all core jumps.
    Only actual opposing points in that hull count, never empty pixels.
    """
    core = p.inside(.70)
    i, j = mesh.edges[mesh.cut & core[mesh.edges].all(axis=1)].T
    front = np.unique(np.where(p.z[i] < p.z[j], i, j))
    back = np.unique(np.where(p.z[i] < p.z[j], j, i))
    proof.update(core_count=_count(core), front_bank=p.row[front].tolist(), rear_bank=p.row[back].tolist())
    if min(len(front), len(back)) < 3:
        return
    mask = np.zeros((camera.height, camera.width), np.uint8)
    hull = cv2.convexHull(np.floor(p.uv[front]).astype(np.int32))
    cv2.fillConvexPoly(mask, hull, 1)
    x, y = np.floor(p.uv[core]).astype(int).T
    n = _count(mask[y, x])
    x, y = np.floor(p.uv[back]).astype(int).T
    opposed = back[mask[y, x] != 0]
    proof.update(enclosed_directions=n, enclosed_opposition=p.row[opposed].tolist())
    _need(len(opposed) < max(3, .16*n), "perforated_core")


def _components(triangles):
    """Faces must share an edge. Touching vertices cannot vote in two groups."""
    nodes = [[] for _ in triangles]
    edges = {}
    for k, (a, b, c) in enumerate(triangles):
        for i, j in ((a, b), (b, c), (c, a)):
            other = edges.setdefault((min(i, j), max(i, j)), k)
            if k != other:
                nodes[k].append(other)
                nodes[other].append(k)
    used = np.zeros(len(nodes), bool)
    groups = []
    for i in range(len(nodes)):
        if used[i]:
            continue
        used[i] = True
        group = [i]
        for j in group:
            for child in nodes[j]:
                if not used[child]:
                    group.append(child)
                    used[child] = True
        groups.append(np.unique(triangles[group]))
    if not groups:
        return
    count = np.bincount(np.concatenate(groups))
    for group in groups:
        ids = group[count[group] == 1]
        if len(ids) >= 3:
            yield ids


def _witnesses(p, mesh, groups):
    """Each background endpoint can back at most one foreground sheet."""
    group = np.full(len(p.z), -1)
    for n, ids in enumerate(groups):
        group[ids] = n
    i, j = mesh.edges.T
    a, b = np.where(p.z[i] < p.z[j], i, j), np.where(p.z[i] < p.z[j], j, i)
    ids = np.flatnonzero(mesh.cut & (group[a] >= 0) & (group[a] != group[b]))
    if not len(ids):
        return np.zeros(len(a), bool)
    dist = np.linalg.norm(p.uv[a[ids]]-p.uv[b[ids]], axis=1)
    nearest = ids[relief._first(b[ids], dist, p.z[a[ids]], a[ids])]
    owner = np.full(len(p.z), -1)
    owner[b[nearest]] = group[a[nearest]]
    return group[a] == owner[b]


def _silhouette(view, p, a, b, color):
    """Confirm a localized closed region, not a difference between two pixels."""
    keep = np.zeros(len(a), bool)
    size = np.array([view.camera.width, view.camera.height])
    pairs = np.stack((p.uv[a], p.uv[b]), axis=1)
    good = np.flatnonzero(((pairs >= 2.) & (pairs < size-2.)).all(axis=(1, 2)) &
                          (np.linalg.norm(pairs[:, 0]-pairs[:, 1], axis=1) >= 4.))
    if len(good) < 3:
        return keep
    # A bright pixel or random texture cannot represent a bank. Require a
    # coherent 5x5 raw-pixel neighbourhood on both sides of the jump.
    x, y = np.floor(pairs[good]).astype(int).transpose(2, 0, 1)
    dv, du = np.indices((5, 5)).reshape(2, -1)-2
    patch = color[y[:, :, None]+dv, x[:, :, None]+du]
    front, back = np.median(patch, axis=(0, 2))
    axis = front-back
    length = np.linalg.norm(axis)
    if length < 28.:
        return keep
    axis /= length**2
    values = np.einsum("...c,c->...", patch-back, axis)
    agreement = ((np.mean(values[:, 0] >= .72, axis=1) >= .76) &
                 (np.mean(values[:, 1] <= .28, axis=1) >= .76))
    if _count(agreement) < 3:
        return keep
    center, half = box_pixels(view)
    radius = 1.4*half+6
    lo = np.maximum(0, np.floor(center-radius).astype(int))
    hi = np.minimum(size, np.ceil(center+radius).astype(int))
    region = color[lo[1]:hi[1], lo[0]:hi[0]]
    field = np.einsum("...c,c->...", region-back, axis).clip(0., 1.)
    # A genuine transition occupies a short interval along the projected
    # edge. A smooth intensity ramp and oscillating bands fail this test.
    start, end = pairs[good].transpose(1, 0, 2)
    direction = end-start
    length = np.linalg.norm(direction, axis=1)
    direction /= length[:, None]
    span = np.minimum(length[:, None], np.arange(0., length.max()+.5, .5))
    xy = start[:, None, :]-lo+direction[:, None, :]*span[:, :, None]
    line = cv2.remap(field, xy.astype(np.float32), None, cv2.INTER_LINEAR,
                     borderMode=cv2.BORDER_REPLICATE)
    agreement &= ((line[:, :-4]-line[:, 4:]).max(axis=1) >= .66)
    agreement &= (np.maximum(0., np.diff(line, axis=1)).sum(axis=1) <= .28)
    # The transition must close around this detection. Stripes continuing
    # through the collar, and multiple equivalent regions, are not evidence.
    mask = (field >= .5).astype(np.uint8)
    _, labels, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)
    ix, iy = x-lo[0], y-lo[1]
    inside = ((ix >= 0) & (iy >= 0) & (ix < mask.shape[1]) & (iy < mask.shape[0])).all(axis=1)
    agreement &= inside
    if _count(agreement) < 3:
        return keep
    near = np.zeros(len(x), int)
    near[inside] = labels[iy[inside, 0], ix[inside, 0]]
    label = int(np.argmax(np.bincount(near[agreement])))
    left, top, width, height, area = stats[label]
    if (not label or area < 25 or min(width, height) < 5 or min(left, top) <= 0
            or left+width >= mask.shape[1] or top+height >= mask.shape[0]
            or _count(mask) > 1.45*area):
        return keep
    valid = agreement & (near == label)
    if _count(valid) >= 3 and np.min(direction[valid]@direction[valid].T) < -.30:
        keep[good[valid]] = True
    return keep


def _outline(view, p, mesh, witness, ids, cells, shape, cut_sides, color, detail):
    here = np.zeros(len(p.z), bool)
    here[ids] = True
    i, j = mesh.edges.T
    cross = here[i] ^ here[j]
    inner, outer = np.where(here[i], i, j), np.where(here[i], j, i)
    hi, lo = p.z[outer], p.z[inner]
    split = mesh.cut & cross
    contacts = split & (hi > lo) & witness
    closer = split & (hi < lo)
    # A continued surface across an actual image boundary need not be a
    # rejection. It supplies neither an edge nor a foreground vote.
    continuation = cross & mesh.link & ~p.inside()[outer]
    sectors = foreground._side(p.xy[outer])
    leaks = continuation & ~cut_sides[sectors]
    leak = _unique(cells[inner[leaks]])
    # Find *pairs* of distinct directions across the boundary, giving each
    # external point and each foreground cell at most one vote.
    used, background, pairs = set(), set(), []
    edges = np.flatnonzero(contacts)
    gap = np.linalg.norm(p.uv[inner[edges]]-p.uv[outer[edges]], axis=1)
    for k in edges[np.argsort(gap, kind="stable")]:
        a, b = inner[k], outer[k]
        if cells[a] not in used and b not in background:
            pairs.append((a, b))
            used.add(cells[a])
            background.add(b)
    a, b = np.asarray(pairs, int).reshape(-1, 2).T
    contrast = np.zeros(len(a), bool)
    if color is not None and len(a) >= 3:
        contrast = _silhouette(view, p, a, b, color)
    span = float(np.linalg.norm(np.ptp(p.xy[a], axis=0))) if len(a) else 0.
    detail.update(boundary_hits=len(a), nearer_contacts=_unique(cells[inner[closer]]), leak=leak,
                  color_hits=_count(contrast), color_rows=p.row[a[contrast]].tolist(), edge_span=span,
                  boundary_rows=np.column_stack((p.row[a], p.row[b])).tolist())
    # Detect a competing measured layer *within* a sheet, not the farther
    # returns at its external contour. An empty pixel is never evidence.
    mask = np.zeros(tuple(shape[::-1]), np.uint8)
    hull = cv2.convexHull(p.uv[ids].astype(np.float32))
    cv2.fillConvexPoly(mask, np.floor(hull).astype(np.int32), 1)
    interior = cv2.erode(mask, np.ones((3, 3), np.uint8), borderType=cv2.BORDER_CONSTANT, borderValue=0)
    x, y = np.floor(p.uv).astype(int).T
    member = p.inside() & (interior[y.clip(0, shape[1]-1), x.clip(0, shape[0]-1)] != 0)
    conflict = np.unique(outer[split & member[outer]])
    detail.update(mixed_rows=p.row[conflict].tolist(), interior=_count(member))
    _need(len(conflict) < max(3, .20*detail["interior"]), "interleaved_surfaces")
    _need(leak < max(3, .28*detail["cells"]) or len(a) > 1.5*leak, "boundary_continuation")
    return len(a) >= 2 and span >= .22


def _bilateral(cam, scene, reps, bgr, others, detail):
    """Supplement weak geometric evidence only with real two-sided observations."""
    try:
        gray, rig = visibility._rig(cam, bgr, others)
        p = replace(scene.points, row=scene.sample)
        matches = np.ones(len(reps), bool)
        for (camera, image), label in zip(rig, ("left", "right")):
            buffer = visibility._buffer(camera, scene.visible)
            record = detail[label] = {}
            side = visibility._side(gray, image, buffer, p, reps, record)
            matches &= side.good
            if record["matched"] <= record["ambiguous"]:
                return False
        detail["dual_rows"] = scene.points.row[reps[matches]].tolist()
        return _count(matches) >= max(3, .08*len(reps))
    except (visibility._Stop, cv2.error, ValueError, np.linalg.LinAlgError):
        return False


@dataclass(frozen=True)
class _Surface:
    score: float
    point: int
    support: int
    mass: float
    median: float
    detail: dict


def _candidate(view, scene, mesh, witness, ids, owner, old, cells, clipped, appearance, detail):
    cam, p = view.camera, scene.points
    xy = p.xy[ids]
    span = np.ptp(xy, axis=0)
    area = cv2.contourArea(cv2.convexHull(xy.astype(np.float32)))/4.
    radial = np.max(abs(xy), axis=1)
    _need(radial.min() <= .68 and min(span) >= .065 and area >= .004, "thin_or_peripheral")
    # Pick one observed slant-range medoid per occupied angular cell.
    slants = np.linalg.norm(p.xyz[ids]-cam.origin, axis=1)
    order = np.lexsort((p.uv[ids, 1], p.uv[ids, 0], slants, cells[ids]))
    _, first, count = np.unique(cells[ids][order], return_index=True, return_counts=True)
    at = order[first+(count-1)//2]
    reps = ids[at]
    n = len(at)
    _need(n >= 3, "few_independent_cells")
    _need(np.linalg.matrix_rank(p.uv[reps]-p.uv[reps].mean(axis=0)) == 2, "collinear")
    backing = owner[reps]
    corroborated = backing[backing >= 0]
    detail.update(cells=n, area=area, support_rows=p.row[reps].tolist(), support_cells=cells[reps].tolist(),
                  prior_count=len(corroborated), prior=[] if not len(corroborated) else
                  np.column_stack((cam.stamp_ns-old.age[corroborated], old.row[corroborated],
                                   p.row[reps[backing >= 0]])).tolist())
    boundary = _outline(view, p, mesh, witness, ids, cells, np.array([cam.width, cam.height]),
                        clipped, appearance[0], detail)
    # Apply the veto to every measured ray before balancing by angular area.
    core = p.inside(.55)
    q = np.percentile(p.z[reps], 10.)
    nearer = core & (p.z < q-.08-.055*q)
    nearer[ids] = False
    # Keep competing surfaces in the ranking even if one would independently
    # be vetoed by the other. Two comparable objects must not be resolved by
    # simply declaring the nearer of the two to be the requested instance.
    blocked = np.any(p.z[nearer] < .25*q) or _count(nearer) >= max(3, .24*_count(core))
    detail.update(nearer_rows=p.row[nearer].tolist(), blocked=bool(blocked))
    # Backing plus genuine angular extent can suffice on a textureless
    # object. Small sheets need an independently observable contour.
    dense = n >= 7 and area >= .032 and min(span) >= .22
    distinct_color = detail["color_hits"] >= max(3, .45*detail["boundary_hits"])
    requires_rgb = not dense or not boundary
    stereo = requires_rgb and _bilateral(cam, scene, reps, *appearance[1:], detail)
    detail.update(bilateral=stereo, dense=bool(dense))
    if not dense:
        _need(boundary and (stereo or distinct_color), "unverified_sparse_structure")
    elif not boundary:
        matrix = foreground._design(p.take(reps))
        coeff = np.linalg.lstsq(matrix, np.ones(len(reps)), rcond=None)[0]
        residual = float(np.percentile(abs(matrix@coeff-1.), 80))
        detail["plane_residual"] = residual
        _need(residual >= .026 and area >= .12 and stereo, "no_measured_outline")
    # A competing layer may not be overcome by accumulating old support.
    weight = np.exp(-1.4*np.sum(xy[at]**2, axis=1))
    mass = float(weight.sum())
    median = float(np.median(slants[at]))
    width = .07+.045*median
    deviation = abs(slants-median)
    use = (radial <= .83) & (deviation <= width)
    if np.any(nearer):
        shadow = np.zeros((cam.height, cam.width), np.uint8)
        x, y = np.floor(p.uv[nearer]).astype(int).T
        shadow[y, x] = 1
        x, y = np.floor(p.uv[ids]).astype(int).T
        use &= cv2.dilate(shadow, np.ones((5, 5), np.uint8))[y, x] == 0
    current = np.flatnonzero(use)
    _need(len(current), "no_representative_endpoint")
    risk = deviation[current]/width+.24*radial[current]
    pos = int(current[np.argmin(risk)])
    score = (.22*min(1., mass/9.) + .15*min(1., area/.25)
             + .17*float(np.exp(-2.*radial.min()**2)) + .15*min(1., detail["boundary_hits"]/5.)
             + .12*float(boundary) + .06*distinct_color + .08*stereo)
    detail.update(mass=mass, median_m=median, score=float(score), row=int(p.row[ids[pos]]))
    return _Surface(float(score), int(ids[pos]), n, mass, median, detail)


def _select(view, bgr, others, proof):
    scene = _collect(view, proof)
    cam, p = view.camera, scene.points
    inside = p.inside()
    planes = foreground._planes(p.take(~inside))
    residual = abs(foreground._design(p) @ planes.T - 1.)
    extension = (residual <= .018+.07/p.z[:, None]).any(axis=1)
    eligible = inside & ~extension
    proof.update(planes=len(planes), remaining=_count(eligible), current=_count(inside))
    _need(_count(eligible) >= 3, "exterior_surface")
    mesh = _mesh(scene, view.scans[-1].origin, eligible, cam)
    proof["faces"] = len(mesh.triangles)
    _fragmentation(p, mesh, cam, proof)
    _need(len(mesh.triangles), "no_connected_sheet")
    owner, history = _history(scene, cam)
    cells = _cells(p.xy)
    center, half = box_pixels(view)
    clipped = np.column_stack((center-half <= 3., center+half >= np.array([cam.width, cam.height])-3.)).ravel()
    color = None
    if isinstance(bgr, np.ndarray) and bgr.dtype == np.uint8 and bgr.shape == (cam.height, cam.width, 3):
        color = cv2.cvtColor(bgr, cv2.COLOR_BGR2LAB).astype(np.float32)
    candidates = []
    groups = list(_components(mesh.triangles))
    witness = _witnesses(p, mesh, groups)
    for ids in groups:
        detail = dict(current=len(ids))
        proof["components"].append(detail)
        try:
            surface = _candidate(view, scene, mesh, witness, ids, owner, history, cells, clipped,
                                 (color, bgr, others), detail)
            candidates.append(surface)
            detail["reason"] = "nearer_layer" if detail["blocked"] else "eligible"
        except _Abstain as exc:
            detail["reason"] = str(exc)
    _need(candidates, "no_supported_sheet")
    candidates.sort(key=lambda c: (c.detail["blocked"], -c.score))
    best = candidates[0]
    _need(not best.detail["blocked"], "nearer_layer")
    for rival in candidates[1:]:
        _need(best.score-rival.score >= .12 and not
              (rival.median < best.median-.08-.045*best.median and rival.mass >= .20*best.mass),
              "competing_sheets")
    row = int(p.row[best.point])
    point = p.xyz[best.point].astype(float)
    pixel, z = cam.project(point)
    low, high = np.asarray(view.box).reshape(2, 2)*[cam.width/1000., cam.height/1000.]
    _need(z > 0. and np.all((pixel >= low) & (pixel < high)), "endpoint_outside_detection")
    beam = point-view.scans[-1].origin
    proof.update(modality="frustum_laser", selected_row=row, decision="accepted",
                 cell=int(cells[best.point]), pixel=pixel.tolist(),
                 direction_enu=(beam/np.linalg.norm(beam)).tolist(),
                 endpoint_enu=p.xyz[best.point].tolist())
    # Older scans can corroborate the reported confidence, never break a
    # tie, establish support, or change the current surface or its endpoint.
    confidence = best.score+.05*best.detail["prior_count"]/best.support
    return Estimate(tuple(map(float, p.xyz[best.point])), None, "lidar", confidence,
                    best.support, "frustum_laser")


def supplement(baseline: Estimate, view: TargetView, bgr=None, others=(), *, evidence=None) -> Estimate:
    """Keep F9 verbatim or return one independently supported current first return.

    Depth is never accessed here. The caller runs F4 and the calibrated F9
    near-field supplement before this optional laser-only fallback.
    """
    proof = {} if evidence is None else evidence
    proof.clear()
    if baseline.surface_enu is not None:
        proof.update(modality="preserved", decision="preserved")
        return baseline
    proof.update(modality="abstain", components=[])
    try:
        _need(isinstance(view, TargetView), "invalid_view")
        return _select(view, bgr, others, proof)
    except _Abstain as exc:
        proof["decision"] = str(exc)
    except (ValueError, cv2.error, np.linalg.LinAlgError):
        proof["decision"] = "degenerate_geometry"
    return baseline
