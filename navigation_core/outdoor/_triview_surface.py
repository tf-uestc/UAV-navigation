"""F15 local disparity surfaces and physical first-return intersections."""
from dataclasses import dataclass

import cv2
import numpy as np

from . import near_pair, relief
from ._triview_match import NoEvidence, require


def _pairs(shape, du, dv):
    """Neighbour indices, without wraparound between scanlines."""
    grid = np.arange(np.prod(shape)).reshape(shape)
    h, w = shape
    a = grid[max(0, -dv):h-max(0, dv), max(0, -du):w-max(0, du)]
    b = grid[max(0, dv):h-max(0, -dv), max(0, du):w-max(0, -du)]
    return a.ravel(), b.ravel()


def _fit(f, valid, foc):
    """Fit d(u,v)-d_i through the *measured* sample, in a 5x5 neighbourhood.

    For pinhole cameras, inverse optical depth on a plane is affine in (u,v).
    The wide angular bound only proposes neighbours. Re-fit after eliminating
    incompatible measurements; do not invent a disparity at an invalid centre.
    """
    h, w = f.shape
    idx = np.arange(len(valid)).reshape(h, w)
    pad = np.pad(idx, 2, constant_values=-1)
    nxt = np.stack([pad[j:j+h, i:i+w].ravel() for i in range(5) for j in range(5)
                    if (i, j) != (2, 2)], axis=1)
    dx, dy = (f.uv[nxt]-f.uv[:, None]).transpose(2, 0, 1).astype(float)
    dz = f.disp[nxt]-f.disp[:, None]
    cap = .72+1.45*np.minimum(f.disp[nxt], f.disp[:, None])*np.hypot(dx, dy)/foc
    use = (nxt >= 0) & valid[nxt] & valid[:, None] & (abs(dz) <= cap)
    for _ in range(2):
        xx = (dx*dx*use).sum(axis=1)
        xy = (dx*dy*use).sum(axis=1)
        yy = (dy*dy*use).sum(axis=1)
        xd = (dx*dz*use).sum(axis=1)
        yd = (dy*dz*use).sum(axis=1)
        det = xx*yy-xy*xy
        gx, gy = (yy*xd-xy*yd)/np.maximum(1., det), (xx*yd-xy*xd)/np.maximum(1., det)
        err = abs(dz-gx[:, None]*dx-gy[:, None]*dy)
        use &= err <= .72+.006*f.disp[:, None]
    xx = (dx*dx*use).sum(axis=1)
    xy = (dx*dy*use).sum(axis=1)
    yy = (dy*dy*use).sum(axis=1)
    stable = ((xx*yy-xy*xy) > 1.) & (use.sum(axis=1) >= 3)
    return np.column_stack((gx, gy)), stable


def _predict(f, slope, a, b):
    return f.disp[a]+np.sum(slope[a]*(f.uv[b]-f.uv[a]), axis=1)


def _regions(f, slope, valid, stable, foc):
    # Put the edges between adjacent vertices into a doubled grid. No bridging
    # across a hole, a failed measurement, or a diagonal point contact.
    h, w = f.shape
    graph = np.zeros((2*h-1, 2*w-1), np.uint8)
    graph[::2, ::2] = (valid & stable).reshape(h, w)
    for du, dv in ((0, 1), (1, 0)):
        a, b = _pairs(f.shape, du, dv)
        d = np.minimum(f.disp[a], f.disp[b])
        dist = np.linalg.norm(f.uv[a]-f.uv[b], axis=1)
        keep = (valid[a] & valid[b] & stable[a] & stable[b] &
                (abs(f.disp[b]-f.disp[a]) <= .72+1.45*d*dist/foc) &
                (abs(_predict(f, slope, a, b)-f.disp[b]) <= .8+.006*d) &
                (abs(_predict(f, slope, b, a)-f.disp[a]) <= .8+.006*d))
        graph[dv::2, du::2] = keep.reshape(h-dv, w-du)
    n, labels = cv2.connectedComponents(graph, connectivity=4)
    index = labels[::2, ::2].ravel()
    result = []
    for k in range(1, n):
        ids = np.flatnonzero(index == k)
        if len(ids) >= 8:
            result.append(ids)
    return result


def _area(uv):
    if len(uv) < 3:
        return 0.
    return float(cv2.contourArea(cv2.convexHull(uv.astype(np.float32))))


def _faces(f, member):
    """Two genuine observed triangles per complete tile, one if a corner is absent."""
    grid = np.arange(len(member)).reshape(f.shape)
    a, b = grid[:-1, :-1].ravel(), grid[:-1, 1:].ravel()
    c, d = grid[1:, :-1].ravel(), grid[1:, 1:].ravel()
    result = []
    for o, x, y, skip in ((a, b, c, None), (d, c, b, None), (b, a, d, c), (c, d, a, b)):
        good = member[o] & member[x] & member[y]
        if skip is not None:
            good &= ~member[skip]
        result.append(np.column_stack((o[good], x[good], y[good])))
    return np.vstack(result)


def _planes(f, faces, k):
    # A triangular image cell has perpendicular horizontal and vertical edges.
    a, x, y = faces.T
    du = f.uv[x, 0]-f.uv[a, 0]
    dv = f.uv[y, 1]-f.uv[a, 1]
    gx = (f.disp[x]-f.disp[a])/du
    gy = (f.disp[y]-f.disp[a])/dv
    c = f.disp[a]+gx*(k[0, 2]-f.uv[a, 0])+gy*(k[1, 2]-f.uv[a, 1])
    return np.column_stack((gx*k[0, 0], gy*k[1, 1], c)), np.column_stack((du, dv))


@dataclass(frozen=True)
class Lasers:
    agree: np.ndarray
    crossing: np.ndarray
    nearer: np.ndarray
    faces: np.ndarray
    uv: np.ndarray
    rows: np.ndarray


def _through(f, faces, k, rays):
    """Intersect real beams with measured cells, from the scanner, not the eye."""
    start = rays.origin
    end = rays.end
    normal, span = _planes(f, faces, k)
    direction = end-start
    length = np.linalg.norm(direction, axis=1)
    hit = np.full(len(end), np.inf)
    index = np.zeros(len(end), dtype=int)
    # Reject rays which cannot intersect the 3-D bounding box. This includes
    # endpoints outside the colour camera only when their whole ray misses.
    verts = np.unique(faces)
    xyz = np.column_stack(((f.uv[verts]-k[:2, 2])/k.diagonal()[:2], np.ones(len(verts))))*f.z[verts, None]
    lo, hi = xyz.min(axis=0)-1.e-7, xyz.max(axis=0)+1.e-7
    with np.errstate(divide="ignore", invalid="ignore"):
        t0, t1 = (lo-start)/direction, (hi-start)/direction
    parallel = direction == 0.
    first = np.where(parallel, -np.inf, np.minimum(t0, t1)).max(axis=1)
    last = np.where(parallel, np.inf, np.maximum(t0, t1)).min(axis=1)
    ids = np.flatnonzero((last >= np.maximum(first, 0.)) &
                         ~(parallel & ((start < lo) | (start > hi))).any(axis=1))
    ray = direction[ids]
    for begin in range(0, len(faces), 48):
        sl = slice(begin, begin+48)
        normals = normal[sl]
        den = np.einsum("ik,jk->ij", ray, normals)
        t = np.divide(f.fb-normals @ start, den, out=np.zeros_like(den), where=abs(den) > 1.e-8)
        z = start[2]+ray[:, 2:3]*t
        with np.errstate(divide="ignore", invalid="ignore"):
            u = k[0, 0]*(start[0]+ray[:, :1]*t)/z+k[0, 2]
            v = k[1, 1]*(start[1]+ray[:, 1:2]*t)/z+k[1, 2]
            origin = f.uv[faces[sl, 0]]
            x = (u-origin[:, 0])/span[sl, 0]
            y = (v-origin[:, 1])/span[sl, 1]
            contained = (x >= -1.e-6) & (y >= -1.e-6) & (x+y <= 1.+1.e-6)
        t[~(contained & (t > 0.) & (z > .01))] = np.inf
        col = t.argmin(axis=1)
        near = t[np.arange(len(ray)), col]
        update = near < hit[ids]
        hit[ids[update]] = near[update]
        index[ids[update]] = begin+col[update]
    used = np.flatnonzero(np.isfinite(hit))
    anchor = start+direction[used]*hit[used, None]
    delta = (hit[used]-1.)*length[used]
    z = anchor[:, 2]
    uv = anchor[:, :2]/z[:, None]*k.diagonal()[:2]+k[:2, 2]
    # Half a disparity pixel is a growing metric uncertainty at long range.
    tol = .055+.025*z+.50*z*z/f.fb
    return Lasers(abs(delta) <= tol, delta < -tol, delta > tol, faces[index[used]], uv, rays.row[used])


def _laser(f, faces, camera, rays, proof):
    if rays is None:
        proof["laser"] = dict(agree=0, crossing=0, nearer=0)
        return False, False
    cuts = _through(f, faces, camera.K, rays)
    agree, cross, near = (int(mask.sum()) for mask in (cuts.agree, cuts.crossing, cuts.nearer))
    # Multiple hits on one facet do not provide independent seam support.
    a = cuts.faces
    mixed = ((f.left[a].any(axis=1) & f.right[a].any(axis=1)) & cuts.agree)
    m = np.flatnonzero(mixed)
    if len(m):
        m = m[np.unique(a[m], axis=0, return_index=True)[1]]
    seam = len(m) >= 3 and _area(cuts.uv[m]) >= .6*np.prod(f.step)
    spread = cuts.uv[cuts.agree]
    strong = agree >= 5 and _area(spread) >= 3.*np.prod(f.step)
    proof["laser"] = dict(agree=agree, crossing=cross, nearer=near,
                          examples=cuts.rows[cuts.agree][:8].tolist(), seam=cuts.rows[m][:8].tolist(),
                          passed=cuts.rows[cuts.crossing][:8].tolist(),
                          blocked=cuts.rows[cuts.nearer][:8].tolist())
    require(not cross, "measured_transmission")
    require(near < 3 or near < .20*len(a), "nearer_beams")
    return bool(strong), bool(seam)


def _links(f, valid):
    """First actual neighbouring sample along each of the four grid directions."""
    for axis, direction in ((0, -1), (0, 1), (1, -1), (1, 1)):
        available = valid.copy()
        for step in (1, 2, 3):
            du, dv = (step*direction, 0) if axis == 0 else (0, step*direction)
            a, b = _pairs(f.shape, du, dv)
            use = available[a] & valid[b]
            available[a[use]] = False
            yield axis, direction, a[use], b[use]


def _rim(f, member, valid, stable, slope, proof):
    rear, seen, continuation, holes, supported = [], set(), set(), set(), set()
    for axis, sign, a, b in _links(f, valid):
        sel = member[a] & ~member[b]
        a, b = a[sel], b[sel]
        residual = _predict(f, slope, a, b)-f.disp[b]
        threshold = 1.05+.047*f.disp[a]
        jumps = residual >= threshold
        outer = f.q[b, axis]*sign >= .36
        # Inspect actual opposite neighbours of each disputed sample. A
        # distant pixel embedded between foreground matches is a hole, not
        # independent evidence for an exterior silhouette.
        beyond = b+(b-a)
        good = (beyond >= 0) & (beyond < len(member))
        if axis == 0:
            good &= beyond//f.shape[1] == b//f.shape[1]
        gap = good & member[np.clip(beyond, 0, len(member)-1)]
        holes.update(b[gap & (abs(residual) >= threshold)].tolist())
        for i, j in zip(a[outer & jumps & stable[b] & ~gap], b[outer & jumps & stable[b] & ~gap]):
            if int(i) not in seen and int(j) not in seen:
                rear.append((axis, sign, int(i), int(j)))
                seen.update((int(i), int(j)))
        if np.sum(outer & ~f.inside[b] & (abs(residual) <= .85+.006*f.disp[a])) >= 2:
            continuation.add((axis, sign))
    for axis, direction in ((0, -1), (0, 1), (1, -1), (1, 1)):
        pts = [a for i, d, a, _ in rear if (i, d) == (axis, direction)]
        if len(pts) >= 2 and np.ptp(f.uv[pts, 1-axis]) >= .75*f.step[1-axis]:
            supported.add((axis, direction))
    proof.update(boundaries=rear, edges=sorted(supported), extension=sorted(continuation),
                 holes=sorted(holes))
    require(len(holes) < max(3., .025*int(member.sum())), "perforated_surface")
    require(len(continuation) < 3, "background_extension")
    return len(supported)


def _plane(f, ids):
    design = np.column_stack((f.q[ids], np.ones(len(ids))))
    coeff = np.linalg.lstsq(design, f.disp[ids], rcond=None)[0]
    prediction = f.q @ coeff[:2]+coeff[2]
    return abs(f.disp-prediction), coeff


def _alternation(f, member, valid, proof):
    """Repeated, fully measured peaks or troughs across an apparent surface.

    Fit through the two adjacent real samples. A smooth affine slope has no
    second difference, even when the spacing is not quite uniform.
    """
    bad = set()
    for du, dv in ((1, 0), (0, 1), (2, 0), (0, 2)):
        if min(f.shape) <= 2*max(du, dv):
            continue
        a, c = _pairs(f.shape, 2*du, 2*dv)
        b = (a+c)//2
        use = valid[a] & valid[b] & valid[c] & (member[a] | member[b] | member[c])
        if max(du, dv) == 2:
            use &= valid[(a+b)//2] & valid[(b+c)//2]
        a, b, c = a[use], b[use], c[use]
        axis = int(dv > 0)
        w = (f.uv[b, axis]-f.uv[a, axis])/(f.uv[c, axis]-f.uv[a, axis])
        left = f.disp[b]-f.disp[a]
        right = f.disp[b]-f.disp[c]
        error = abs((1.-w)*left+w*right)
        extremum = (left*right > 0.) & (np.minimum(abs(left), abs(right)) > .75)
        bad.update(b[extremum & (error > .95+.003*f.disp[b])].tolist())
    proof["turns"] = sorted(bad)
    require(len(bad) < max(4., .10*member.sum()), "interleaved_surface")


def _measure(f, ids, valid, stable, slope, camera, rays, proof, split):
    member = np.zeros(len(f.inside), bool)
    member[ids] = True
    q = f.q[ids]
    core = (abs(q) <= .65).all(axis=1)
    area = _area(q)
    triple = ids[f.triple[ids]]
    nl, nr = int(f.left[ids].sum()), int(f.right[ids].sum())
    proof.update(size=len(ids), core=int(core.sum()), area=area, triple=len(triple), wings=[nl, nr])
    require(core.sum() >= 3 and min(np.ptp(q, axis=0)) >= .3 and area >= .10, "narrow_surface")
    if split:
        require(nl >= 4 and nr >= 4, "one_wing")
    _alternation(f, member, valid, proof)
    faces = _faces(f, member)
    require(len(faces) >= 3, "no_facets")
    edges = _rim(f, member, valid, stable, slope, proof)
    strong, seam = _laser(f, faces, camera, rays, proof)
    if split:
        common = len(triple) >= 3 and _area(f.uv[triple]) >= .75*np.prod(f.step)
        if common:
            touching = cv2.dilate((f.triple & member).reshape(f.shape).astype(np.uint8),
                                  np.array([[0, 1, 0], [1, 1, 1], [0, 1, 0]], np.uint8))
            seam_sides = touching.ravel().astype(bool) & member
            common = (seam_sides & f.left).sum() >= 2 and (seam_sides & f.right).sum() >= 2
        proof.update(seam="triple" if common else ("lidar" if seam else "unsupported"))
        require(common or seam, "unobserved_seam")
    residual, _ = _plane(f, ids)
    curved = float(np.percentile(residual[ids], 75)) > 1.+.012*np.median(f.disp[ids])
    proof.update(curved=bool(curved), strong_laser=strong)
    require(edges >= 2 or (edges >= 1 and strong and curved and area >= .55), "no_depth_boundary")
    return float(np.exp(-np.sum(q*q, axis=1)).sum())


def groups(f, cam, rays, split, proof):
    valid = f.triple | ((f.left | f.right) if split else False)
    proof["points"] = int((valid & f.inside).sum())
    require(proof["points"] >= 8, "few_measurements")
    slope, stable = _fit(f, valid, cam.K[0, 0])
    components = _regions(f, slope, valid & f.inside, stable, cam.K[0, 0])
    proof["regions"] = []
    result = []
    for ids in components:
        detail = {}
        proof["regions"].append(detail)
        try:
            score = _measure(f, ids, valid, stable, slope, cam, rays, detail, split)
        except NoEvidence as exc:
            detail["decision"] = str(exc)
            continue
        detail.update(decision="candidate", score=score)
        result.append((score, ids, detail))
    result.sort(key=lambda item: -item[0])
    require(result, "no_measured_surface")
    score, ids, detail = result[0]
    require(len(result) < 2 or result[1][0] < .45*score, "competing_surfaces")
    detail["decision"] = "selected"
    proof["members"] = ids.tolist()
    proof["facets"] = len(_faces(f, np.isin(np.arange(len(valid)), ids)))
    return ids


def first_rays(view, detail):
    latest = relief._latest(view, detail)
    return near_pair._rays(latest) if latest is not None else None
