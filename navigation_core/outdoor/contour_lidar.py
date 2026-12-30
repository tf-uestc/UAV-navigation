"""F17C. Test an RGB silhouette against actual current front/rear beam pairs."""
from dataclasses import dataclass

import cv2
import numpy as np

from . import foreground, frustum, range_contrast, single
from ._contour_cut import Abstain, require, segment
from ._ranging_geometry import box_pixels
from .contracts import Estimate, TargetView


__all__ = ("supplement",)


@dataclass(frozen=True)
class _Geometry:
    scene: frustum._Scan
    distances: np.ndarray
    unit: np.ndarray
    context: np.ndarray
    grid: np.ndarray
    edges: np.ndarray
    link: np.ndarray
    cut: np.ndarray


def _geometry(view, scene):
    p = scene.points
    cam = view.camera
    xyz = scene.visible
    vec = xyz-view.scans[-1].origin
    length = np.linalg.norm(vec, axis=1)
    unit = vec/length[:, None]
    uv, z = cam.project(xyz)
    # Neither image clipping nor the silhouette may hide an intervening
    # first hit in one of the two angular neighbourhoods.
    context = uv[z > .01]
    context = context[np.argsort(context[:, 0], kind="stable")]
    radius = length[scene.sample]
    optical = cam.rays(p.uv)
    mesh = frustum._mesh(scene, view.scans[-1].origin, np.ones(len(p.row), bool), cam)
    a, b = mesh.edges.T
    i, j = scene.sample[a], scene.sample[b]
    da = np.linalg.norm(unit[i]-unit[j], axis=1)
    dp = np.linalg.norm(optical[a]-optical[b], axis=1)
    z, r = np.minimum(p.z[a], p.z[b]), np.minimum(radius[a], radius[b])
    dz, dr = p.z[b]-p.z[a], radius[b]-radius[a]
    # Intra-object relief accumulates over short measured links. A steep
    # discontinuity must be positive in both the camera and laser frame.
    link = ((da <= .085) & (abs(dz) <= .045+(.015+1.85*dp)*z)
            & (abs(dr) <= .045+(.015+1.85*da)*r))
    cut = ((da <= .10) & (dz*dr > 0.) & (abs(dz) > .07+(.03+1.85*dp)*z)
           & (abs(dr) > .07+(.03+1.85*da)*r))
    grid = np.floor((p.xy+1.)*6.).astype(int)
    return _Geometry(scene, radius, unit, context, grid, mesh.edges, link, cut)


def _adjacent(g, i, j):
    """Open Gabriel disks in continuous pixels and 3D unit-vector space."""
    uv = g.scene.points.uv
    edge = uv[j]-uv[i]
    if not range_contrast._neighbours(g.context, uv[i], uv[j], float(edge @ edge)):
        return False
    a, b = g.unit[g.scene.sample[[i, j]]]
    axis = a+b
    # On the unit sphere, ||q-(a+b)/2||^2 < ||a-b||^2/4
    # is q.(a+b) > 1+a.b. No tangent-plane approximation or crop.
    return not np.any(np.einsum("ij,j->i", g.unit, axis) > 1.+(a @ b)+1.e-10)


def _labels(outline, g):
    p = g.scene.points
    h, w = outline.front.shape
    x, y = np.floor(p.uv+.5).astype(int).T
    valid = (x >= 1) & (x < w-1) & (y >= 1) & (y < h-1)

    def take(mask):
        result = np.zeros(len(x), bool)
        result[valid] = mask[y[valid], x[valid]]
        return result

    return take(outline.core) & p.inside(), take(outline.front), take(outline.rear)


def _groups(n, edges, active):
    parent = np.arange(n)

    def root(i):
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i

    for i, j in edges:
        a, b = root(i), root(j)
        if a != b:
            parent[max(a, b)] = min(a, b)
    groups = {}
    for i in np.flatnonzero(active):
        groups.setdefault(root(i), []).append(i)
    return [np.asarray(group) for group in sorted(groups.values(), key=len, reverse=True)]


def _split(p, ids, proof):
    """Check close parallel layers that a slope allowance alone could join."""
    z = np.sort(p.z[ids])
    gaps = np.flatnonzero(np.diff(z) > .025+.012*z[:-1])+1
    for k in gaps:
        if min(k, len(z)-k) < max(3., .15*len(z)):
            continue
        width = max(float(np.ptp(np.percentile(part, [10., 90.]))) for part in (z[:k], z[k:]))
        if width < z[k]-z[k-1]:
            proof["split"] = dict(lower=float(z[k-1]), upper=float(z[k]),
                                  count=[int(k), len(z)-int(k)], width=width)
            raise Abstain("parallel_layers")


def _repeated(g, near, far, tested):
    # A rear stripe can contradict several foreground directions and vice
    # versa. Check both the balanced case and the union of distinct rows.
    if min(len(near), len(far)) < 3:
        return False
    if min(len(np.unique(g.grid[q], axis=0)) for q in (near, far)) < 2:
        return False
    return (min(len(near), len(far)) >= .08*tested or
            len(np.union1d(near, far)) >= .16*tested)


def _alternating(g, edges, focal, proof):
    """Inspect opposite signed curvature on the same measured chord.

    Four almost collinear measured first hits K--I--J--L can expose an
    interleaved layer even where the Z histograms overlap on a slope.
    The brackets around I and J must use different neighbours. Curvature
    of one sign (e.g. a rounded surface) is not a pair of layers.
    """
    if not len(edges):
        return
    p = g.scene.points
    u, v = edges.T
    i, j = np.r_[u, v], np.r_[v, u]
    order = np.argsort(i, kind="stable")
    first, sizes = np.unique(i[order], return_index=True, return_counts=True)[1:]
    column = np.arange(len(i))-np.repeat(first, sizes)
    neighbours = np.full((len(p.row), sizes.max()), -1, int)
    neighbours[i[order], column] = j[order]
    k = neighbours[i]
    a = p.uv[j]-p.uv[i]
    b = p.uv[k]-p.uv[i, None]
    square = np.sum(a*a, axis=1)
    ratio = -np.einsum("ij,ikj->ik", a, b)/square[:, None]
    miss = np.linalg.norm(b+ratio[..., None]*a[:, None], axis=2)
    valid = ((k >= 0) & (ratio >= .45) & (ratio <= 2.2)
             & (miss <= .55*ratio*np.sqrt(square[:, None])))
    # Choose the best aligned real neighbour before seeing any depths.
    cost = miss/np.sqrt(square[:, None])+.03*abs(ratio-1.)
    slot = np.argmin(np.where(valid, cost, np.inf), axis=1)
    at = np.arange(len(i)), slot
    k, r = k[at], np.where(valid[at], ratio[at], 1.)
    # Nonuniform spacing cancels linear inclination. Pay a margin for the
    # residual projected transverse offset between these three directions.
    residual = p.z[i]-(p.z[k]+r*p.z[j])/(1.+r)
    tol = .016+(.004+1.15*miss[at]/((1.+r)*focal))*p.z[i]
    excess = np.where(valid[at], np.sign(residual)*np.maximum(0., abs(residual)-tol), 0.)
    # Only centres with a real bracketing neighbour on both sides could
    # disprove alternation. A dense untestable boundary cannot outvote them.
    eligible = valid[at].reshape(2, -1).all(axis=0)
    tested = np.unique(edges[eligible])
    left, right = excess.reshape(2, -1)
    opposed = ((left*right < 0.) & (abs(left-right) > .028+.004*np.minimum(p.z[u], p.z[v])))
    near = np.unique(np.where(left < 0., u, v)[opposed])
    far = np.unique(np.where(left > 0., u, v)[opposed])
    k, l = k.reshape(2, -1)
    proof["alternating"] = dict(tested=len(tested), near=p.row[near].tolist(), rear=p.row[far].tolist(),
                                chords=p.row[np.column_stack((k, u, v, l))[opposed]].tolist())
    require(not _repeated(g, near, far, len(tested)), "alternating_curvature")


def _residuals(p, ids, focal):
    """Leave a real endpoint out of a local quadratic fit to surrounding hits.

    This is a contradiction test only. A fitted surface is never a source of
    candidate positions, nor an extra endpoint in a sparse neighbourhood.
    """
    xy, z = p.uv[ids], p.z[ids]
    out = np.full(len(p.row), np.nan)
    if len(ids) < 13:
        return out
    for start in range(0, len(ids), 64):
        query = xy[start:start+64]
        rows = np.arange(len(query))
        delta = xy[None]-query[:, None]
        square = np.einsum("ijk,ijk->ij", delta, delta)
        square[rows, rows+start] = np.inf
        close = np.argpartition(square, 11, axis=1)[:, :12]
        scale = np.sqrt(square[rows[:, None], close].max(axis=1))
        x, y = (delta[rows[:, None], close]/scale[:, None, None]).transpose(2, 0, 1)
        angle = np.sort(np.arctan2(y, x), axis=1)
        sectors = np.diff(np.column_stack((angle, angle[:, 0]+2.*np.pi)), axis=1)
        keep = (sectors.max(axis=1) < np.pi) & (scale < .22*focal)
        # The first row of the least-squares inverse gives the fitted
        # intercept at the withheld pixel. Bound its noise amplification.
        design = np.stack((np.ones_like(x), x, y, x*x, x*y, y*y), axis=-1)
        weights = np.linalg.pinv(design, rcond=1.e-8)[:, 0, :]
        keep &= np.linalg.norm(weights, axis=1) <= 1.2
        residual = z[rows+start]-np.sum(weights*z[close], axis=1)
        out[ids[rows[keep]+start]] = residual[keep]
    return out


def _local_conflicts(g, edges, front, focal, proof):
    # Irregular scanning can leave too few collinear chords. Check for
    # repeated opposite residuals across real local angular neighbours.
    p = g.scene.points
    err = _residuals(p, np.flatnonzero(front), focal)
    u, v = edges.T
    valid = np.isfinite(err)
    r = np.where(valid & (abs(err) > .016+.004*p.z), err, 0.)
    conflict = ((r[u]*r[v] < 0.) & (abs(r[u]-r[v]) > .05+.012*np.minimum(p.z[u], p.z[v])))
    near = np.unique(np.where(r[u] < 0., u, v)[conflict])
    far = np.unique(np.where(r[u] > 0., u, v)[conflict])
    proof["withheld"] = dict(tested=int(valid.sum()), near=p.row[near].tolist(),
                             rear=p.row[far].tolist(), pairs=p.row[edges[conflict]].tolist(),
                             residual_m=r[edges[conflict]].tolist())
    require(not _repeated(g, near, far, int(valid.sum())), "alternating_residuals")
    return err


def _surface(g, outline, core, front, focal, proof):
    p = g.scene.points
    proof.update(front_rows=p.row[front].tolist(), core_rows=p.row[core].tolist())
    require(core.sum() >= 5, "sparse_core")
    _split(p, np.flatnonzero(front), proof)
    within = front[g.edges].all(axis=1)
    _alternating(g, g.edges[within], focal, proof)
    a, b = g.edges[within & g.cut].T
    nearer, further = (np.unique(np.where(p.z[a] < p.z[b], i, j)) for i, j in ((a, b), (b, a)))
    proof.update(inner_near=p.row[nearer].tolist(), inner_rear=p.row[further].tolist())
    require(min(len(nearer), len(further)) < max(3., .15*front.sum()), "interleaved")
    links = g.edges[within & g.link]
    # A segment cannot span a notch of the observed silhouette.
    if len(links):
        a, b = p.uv[links].transpose(1, 0, 2)
        mid = np.stack([a+(b-a)*t for t in (.25, .50, .75)])
        x, y = np.floor(mid+.5).astype(int).transpose(2, 0, 1)
        links = links[outline.front[y, x].all(axis=0)]
    groups = _groups(len(front), links, front)
    selected = np.zeros_like(front)
    selected[groups[0]] = True
    proof.update(components=[len(gg) for gg in groups], patch_rows=p.row[selected].tolist())
    require(selected.sum() > .80*front.sum() and (core & selected).sum() >= .8*core.sum(),
            "disconnected_front")
    # A disconnected foreground occluder remains in the raw graph above
    # and in the camera visibility test, but can never set the slope of
    # the measured surface behind it.
    err = _local_conflicts(g, g.edges[selected[g.edges].all(axis=1)], selected, focal, proof)
    return selected, err


def _gradient(p, i, j, members):
    """A smooth local rise extrapolated to the next sample is not a step."""
    forward = p.uv[j]-p.uv[i]
    d = float(np.linalg.norm(forward))
    if d < 1.:
        return None
    # Do not condition the gradient witnesses on a "flat enough" link.
    # On a smooth convex ramp the links parallel to the steepest ascent
    # can fail first, leaving only a false low slope along the contour.
    back = p.uv[i]-p.uv[members]
    length = np.linalg.norm(back, axis=1)
    along = (length >= .45*d) & (length <= 2.*d) & (back @ forward >= .55*length*d)
    if not along.any():
        return None
    rising = (p.z[i]-p.z[members[along]])*d/length[along]
    k = int(np.argmax(rising))
    neighbour = int(members[along][k])
    slope = max(0., float(rising[k]))
    if p.z[j]-p.z[i] <= .065+.03*p.z[i]+1.6*slope:
        return None
    return neighbour, slope


def _edges(g, outline, patch, rear, proof):
    p = g.scene.points
    a, b = g.edges.T
    across = (patch[a] & rear[b]) | (patch[b] & rear[a])
    i, j = np.where(patch[a], a, b), np.where(patch[a], b, a)
    # Every contact used in the fraction must be a true neighbour, even
    # if no final pair would be claimed from its sector.
    raw = np.flatnonzero(across)
    across[raw] = [_adjacent(g, i[k], j[k]) for k in raw]
    opposing = across & g.cut & (p.z[j] < p.z[i])
    proof.update(across=int(across.sum()), rising=int((across & g.cut & ~opposing).sum()),
                 reverse=p.row[g.edges[opposing]].tolist())
    records = []
    rejected = dict(nonlocal_pair=len(raw)-int(across.sum()), colour=0, ramp=0, reused=0)
    proof.update(rejected=rejected, edges=records)
    members = np.flatnonzero(patch)
    candidates = np.flatnonzero(across & g.cut & ~opposing)
    length = np.linalg.norm(p.uv[i[candidates]]-p.uv[j[candidates]], axis=1)
    used = set()
    sectors = []
    ends = []
    for k in candidates[np.argsort(length, kind="stable")]:
        u, v = int(i[k]), int(j[k])
        ca, cb = tuple(g.grid[u]), tuple(g.grid[v])
        if ca == cb or ca in used or cb in used:
            rejected["reused"] += 1
            continue
        crossing = outline.crossing(p.uv[u], p.uv[v])
        if crossing is None:
            rejected["colour"] += 1
            continue
        arc = _gradient(p, u, v, members)
        if arc is None:
            rejected["ramp"] += 1
            continue
        k0, predicted = arc
        rim, delta = crossing
        sector = int(foreground._side(p.xy[[v]])[0])
        records.append(dict(rows=p.row[[u, v]].tolist(), cells=g.grid[[u, v]].tolist(),
                            pixel=p.uv[[u, v]].tolist(), sector=sector, rim=rim.tolist(),
                            delta_bgr=delta, z=p.z[[u, v]].tolist(),
                            beam_m=g.distances[[u, v]].tolist(),
                            neighbour=int(p.row[k0]), rise_m=predicted))
        used.update((ca, cb))
        sectors.append(sector)
        ends.append(p.xy[u])
    require(len(records) >= 3, "few_real_edges")
    # An isolated painted arc on an otherwise continuous surface is not
    # a silhouette. Distinct observed near and rear directions count once.
    coverage = [len(np.unique(side[candidates]))/len(np.unique(side[across])) for side in (i, j)]
    proof["rim_coverage"] = coverage
    require(min(coverage) >= .55, "continuous_exterior")
    require(len(set(sectors)) >= 2 and np.linalg.norm(np.ptp(ends, axis=0)) >= .55,
            "one_sided_edges")
    require(min(len(np.unique(i[opposing])), len(np.unique(j[opposing]))) <
            max(3., .50*len(records)), "nearer_exterior")


def _choose(view, g, candidates, residual, proof):
    """Freeze a short list around the cell-balanced median before visibility."""
    p = g.scene.points
    ids = np.flatnonzero(candidates)
    distance = np.linalg.norm(p.xyz.astype(float)-view.camera.origin, axis=1)
    key = 12*g.grid[ids, 1]+g.grid[ids, 0]
    order = np.lexsort((p.uv[ids, 0], p.uv[ids, 1], distance[ids], key))
    cells, first, count = np.unique(key[order], return_index=True, return_counts=True)
    reps = ids[order[first+(count-1)//2]]
    proof.update(cells=cells.tolist(), representatives=p.row[reps].tolist())
    require(len(reps) >= 5, "sparse_cells")
    hull = cv2.convexHull(p.xy[reps].astype(np.float32))
    area = float(cv2.contourArea(hull))
    proof["area"] = area
    require(area >= .055 and np.min(np.ptp(p.xy[reps], axis=0)) >= .12, "thin_support")
    median = float(np.median(distance[reps]))
    cost = abs(distance[reps]-median)/(.055+.04*median)
    median_xy = np.median(p.xy[reps], axis=0)
    cost += .25*np.linalg.norm(p.xy[reps]-median_xy, axis=1)
    short = reps[np.argsort(cost, kind="stable")[:7]]
    proof.update(median_m=median, shortlist=p.row[short].tolist(), visibility=[])
    good = []
    for index in short:
        rec = dict(row=int(p.row[index]))
        proof["visibility"].append(rec)
        rec["covered"] = single._occluded(view, p.xyz[index], rec)
        if not rec["covered"]:
            good.append(index)
    proof["visible"] = p.row[good].tolist()
    require(len(good) >= max(3., .60*len(short)), "occluded_support")
    require(cv2.contourArea(cv2.convexHull(p.uv[good].astype(np.float32))) >= 1.,
            "collinear_shortlist")
    j = good[0]
    # The first visible candidate is final. No walk down the remaining
    # shortlist to escape even one direct contradiction at this point.
    row = int(p.row[j])
    seen = [name for name in ("alternating", "withheld")
            if any(row in proof[name][side] for side in ("near", "rear"))]
    local = float(residual[j]) if np.isfinite(residual[j]) else None
    proof["endpoint_check"] = dict(row=row, opposed=seen, residual_m=local)
    require(not seen and (local is None or abs(local) <= .05+.012*p.z[j]), "disputed_endpoint")
    value = Estimate(tuple(p.xyz[j]), None, "lidar", min(.85, .45+.025*len(proof["edges"])),
                     len(reps), "contour_laser")
    return single._raw(value, view, row, proof)


def _measure(view, image, proof):
    require(isinstance(view, TargetView), "invalid_view")
    view = TargetView(view.camera, view.box, view.scans[-1:])
    cam = view.camera
    require(isinstance(image, np.ndarray) and image.dtype == np.uint8 and
            image.shape == (cam.height, cam.width, 3), "invalid_rgb")
    proof.update(stamp_ns=cam.stamp_ns, box=list(view.box))
    scene = frustum._collect(view, proof)
    require(scene.points.inside().sum() >= 5, "sparse_current")
    detail = proof["outline"] = {}
    outline = segment(image, *box_pixels(view), detail)
    g = _geometry(view, scene)
    core, front, rear = _labels(outline, g)
    patch, residual = _surface(g, outline, core, front, min(cam.K[0, 0], cam.K[1, 1]), proof)
    _edges(g, outline, patch, rear, proof)
    return _choose(view, g, patch & core, residual, proof)


def supplement(baseline: Estimate, view: TargetView, bgr, *, evidence=None) -> Estimate:
    """Add one current physical hit only when a frozen F4 measurement is absent."""
    proof = {} if evidence is None else evidence
    proof.clear()
    if baseline.surface_enu is not None:
        proof.update(decision="preserved", modality="preserved")
        return baseline
    if view is None:
        proof.update(decision="no_box", modality="abstain")
        return baseline
    try:
        candidate = _measure(view, bgr, proof)
        proof.update(decision="accepted", modality="contour_laser")
        return candidate
    except (Abstain, frustum._Abstain) as exc:
        reason = str(exc)
    except single._Occluded:
        reason = "obscured_endpoint"
    except cv2.error:
        reason = "opencv_failure"
    except (ValueError, np.linalg.LinAlgError):
        reason = "invalid_geometry"
    proof.update(decision=reason, modality="abstain")
    return baseline
