"""Angular support of a visible foreground on one measured LiDAR scan (F14).

All range statistics come from the current scan. The image grid counts
observations and conflicts. It never imputes a missing depth or an endpoint.
"""
import math

import cv2
import numpy as np

from ._ranging_geometry import FRESH_NS, box_pixels
from .contracts import Estimate
from .frustum import _sweep


class _Reject(Exception):
    pass


def _require(ok, reason):
    if not ok:
        raise _Reject(reason)


def _project(view, proof):
    cam = view.camera
    _require(view.scans, "no_sweep")
    scan = view.scans[-1]
    _require(0 <= cam.stamp_ns-scan.stamp_ns <= FRESH_NS, "stale")
    center, half = box_pixels(view)
    _require(np.min(half) >= 5., "narrow_box")
    # First by beam in optical coordinates relative to the actual laser
    # origin, then by optical Z inside a pixel, both before cropping.
    strip = _sweep(cam, scan, center, 1.6*half)
    _require(strip is not None, "no_projection")
    rays, idx, uv = strip
    good = ((uv >= 0.) & (uv < (cam.width, cam.height))).all(axis=1)
    idx, uv = idx[good], uv[good]
    q = (uv-center)/half
    inside = ((q >= -1.) & (q < 1.)).all(axis=1)
    proof.update(stamp=scan.stamp_ns, inside=int(inside.sum()), collar=int((~inside).sum()))
    _require(inside.sum() >= 24, "sparse")
    _require((~inside).sum() >= 8, "no_collar")
    z = rays.end[idx, 2]
    return rays.row[idx], np.column_stack((q, z)), inside


def _cell(q):
    c = np.floor((q+1.)*6).astype(int).clip(0, 11)
    return 12*c[:, 1]+c[:, 0]


def _peak(t, weights):
    """Maximum supported closed interval, tie broken toward the nearer mode."""
    if not len(t):
        return 0., 0., np.zeros(len(t), bool)
    order = np.argsort(t, kind="stable")
    left = t[order]
    upper = np.searchsorted(left, left+.15, "right")
    z = np.exp(left)-2.
    # A broad band can otherwise include two completely discrete sheets
    # separated by an unobserved physical gap, especially at long range.
    breaks = np.r_[np.flatnonzero(np.diff(z) > .08+.024*z[:-1])+1, len(z)]
    upper = np.minimum(upper, np.repeat(breaks, np.diff(np.r_[0,breaks])))
    mass = np.r_[0., np.cumsum(weights[order])]
    values = mass[upper]-mass[:-1]
    j = np.flatnonzero(values >= values.max()-1.e-10)[0]
    lo, hi = left[j], left[upper[j]-1]
    member = np.zeros(len(t), bool)
    member[order[j:upper[j]]] = True
    return float((lo+hi)*.5), float(values[j]), member


def _part(points, proof):
    q, z = points[:, :2], points[:, 2]
    cell = _cell(q)
    count = np.bincount(cell, minlength=144)
    # At most a single angular vote per occupied cell, softly central.
    xy = np.stack((cell % 12, cell // 12), axis=1)
    wt = np.exp(-np.sum(((xy-5.5)/6.)**2, axis=1))/count[cell]
    t = np.log(z+2.)
    center, mass, member = _peak(t, wt)
    front = ~member & (t < center)
    behind = ~member & (t > center)
    _, mf, _ = _peak(t[front], wt[front])
    _, mb, _ = _peak(t[behind], wt[behind])
    proof.update(mode_m=math.exp(center)-2., mass=mass, front=mf, behind=mb)
    _require(member.sum() >= 20, "few_hits")
    _require(mf < .15*mass and mb < .55*mass, "competing")
    _require(not (front & (np.max(abs(q), axis=1) <= .33)).any(), "occluded")
    return member


def _measured_patch(q, use, bins, proof):
    """Graph connectivity over actual directions, independent of grid angle."""
    ids = np.flatnonzero(use)
    _require(20 <= len(ids) <= 6144, "patch_size")
    uv = q[ids]
    # Local distance to the fourth other direction estimates the sampling
    # step. Bound long links on a sparse patch even if a bin is occupied.
    neighbours = np.empty((len(uv),12),int)
    span = np.empty_like(neighbours,dtype=float)
    for begin in range(0,len(ids),96):
        idx = np.arange(begin, min(begin+96,len(ids)))
        d = np.sum((uv[idx,None,:]-uv[None,:,:])**2,axis=2)
        d[np.arange(len(idx)),idx] = np.inf
        closest = np.argpartition(d,12,axis=1)[:,:12]
        neighbours[idx] = closest
        span[idx] = np.take_along_axis(d,closest,axis=1)
    radius2 = np.minimum(.21**2,1.65**2*np.partition(span,3,axis=1)[:,3])
    pair = span <= np.minimum(radius2[:,None],radius2[neighbours])
    u, edge = np.nonzero(pair)
    v = neighbours[u,edge]
    label = np.arange(len(ids))
    # Propagate the least component index along actual undirected edges.
    for _ in range(len(ids)):
        old = label.copy()
        np.minimum.at(label,u,old[v])
        np.minimum.at(label,v,old[u])
        label = label[label]
        if np.array_equal(label,old):
            break
    sizes = np.bincount(label)
    keep = label == np.argmax(sizes)
    proof["patch_points"] = int(keep.sum())
    proof["patch_components"] = int(np.count_nonzero(sizes))
    count = len(np.unique(bins[ids[keep]]))
    _require(keep.mean() >= .85 and count >= .85*len(np.unique(bins[use])), "angular_gap")
    result = np.zeros_like(use)
    result[ids[keep]] = True
    return result


def _shape(points, member, proof):
    q = points[:, :2]
    bins = _cell(q)
    cells = bins[member]
    mask = np.zeros(144, np.uint8)
    mask[cells] = 1
    grid = mask.reshape(12,12)
    _require(grid.sum() >= 12 and grid[3:9,3:9].sum() >= 3, "little_coverage")
    _require(grid[5:7,5:7].any(), "hollow_center")
    # A regular scan slightly coarser than the vote lattice can straddle
    # a bin boundary. Use a finer lattice for connectivity only. The 7x7
    # neighbourhood is an adjacency test, never extra occupied cells.
    loc = np.floor((q+1.)*36).astype(int).clip(0,71)
    raw = np.zeros((72,72), np.uint8)
    raw[loc[member,1],loc[member,0]] = 1
    near = cv2.dilate(raw,np.ones((7,7),np.uint8))
    _, cc = cv2.connectedComponents(near,connectivity=8)
    labels = cc[loc[:,1],loc[:,0]]
    distinct = np.unique(np.column_stack((labels[member],bins[member])),axis=0)
    counts = np.bincount(distinct[:,0])[1:]
    chosen = int(counts.argmax()+1)
    _require(counts.max() >= .85*grid.sum(), "fragmented")
    use = _measured_patch(q, member & (labels == chosen),bins,proof)
    _require(len(np.unique(bins[use])) >= .85*grid.sum(), "weak_patch")
    support = q[use]
    _require(len(support) >= 20 and len(np.unique(bins[use])) >= 12 and
             np.all(np.ptp(support, axis=0) >= .50), "thin_support")
    _require(np.any(np.max(abs(support), axis=1) <= 1./6.+1.e-9), "hollow_center")
    # Check for holes and seams using actual pixels at twice the cell
    # resolution. Interpolation across a sparse gap is not allowed.
    low, high = np.min(support, axis=0), np.max(support, axis=0)
    _require(np.all(low < -.10) and np.all(high > .10), "off_axis")
    fine = np.floor((support+1.)*12).astype(int).clip(0, 23)
    patch = np.zeros((24,24), np.uint8)
    patch[fine[:,1],fine[:,0]] = 1
    for line in (patch, patch.T):
        occupied = np.flatnonzero(line.any(axis=0))
        _require(np.diff(occupied).max() < 4, "empty_span")
    proof.update(cells=int(grid.sum()), largest=int(counts.max()))
    return use


def _mix(points, use, half, cam, proof):
    """Test raw returns before cell medians can conceal a second surface."""
    q, z = points[:, :2], points[:, 2]
    cell = _cell(q)
    base = np.bincount(cell[use], minlength=144) > 0
    total = np.bincount(cell, minlength=144)
    interior = cv2.erode(base.reshape(12,12).astype(np.uint8), np.ones((3,3),np.uint8),
                         borderType=cv2.BORDER_CONSTANT, borderValue=0).ravel().astype(bool)
    # Crossing through a core patch contradicts a foreground hypothesis.
    # Near the contour, two observations can legitimately straddle an edge.
    mixed = ~use & base[cell]
    # Exterior samples can share the last coarse cell without actually
    # penetrating the observed silhouette. Test them individually, before
    # using any aggregate. A hull is never used to supply positive votes.
    hull = cv2.convexHull(q[use].astype(np.float32))
    for k in np.flatnonzero(mixed):
        if cv2.pointPolygonTest(hull, tuple(q[k]), False) < 0.:
            mixed[k] = False
    proof["counter"] = int(mixed.sum())
    _require(not (mixed & interior[cell]).any(), "through_patch")
    oppose = np.bincount(cell[mixed], minlength=144)
    _require(float(np.mean(oppose[base]/total[base])) < .15, "split_cells")
    # Also test finer layering *inside* the log-depth window. Compare the
    # nearer surface to its nearest measured angular neighbours in each
    # direction, including adjacent cells, even at nonuniform density.
    ray = q[use]*half/cam.K.diagonal()[:2]
    depths, cells = z[use], cell[use]
    flags = np.zeros(len(ray), dtype=bool)
    # Bounded tiles prevent a large front face exhausting working memory.
    _require(len(ray) <= 6144, "overload")
    for begin in range(0, len(ray), 96):
        idx = np.arange(begin, min(begin+96, len(ray)))
        squared = np.sum((ray[idx,None,:]-ray[None,:,:])**2, axis=2)
        squared[np.arange(len(idx)),idx] = np.inf
        near = np.argpartition(squared, 5, axis=1)[:, :5]
        delta = np.sqrt(np.take_along_axis(squared, near, axis=1))
        a, b = depths[idx, None], depths[near]
        jump = np.abs(a-b) > .042+(.012+1.35*delta)*np.minimum(a,b)
        flags[idx] = np.sum(jump, axis=1) >= 2
    bad = np.bincount(cells[flags], minlength=144)
    proof["raw_split"] = int(flags.sum())
    _require(flags.mean() < .15 and np.mean(bad[base]/total[base]) < .15, "interlaced")

def _split_sheets(projected, z):
    # Separate internal sheets before local slope tolerances can absorb
    # them. Both populations must be spatially interleaved. A smooth
    # sloped plane can have quantized depth gaps yet no angular overlap.
    order = np.argsort(z,kind="stable")
    jumps = np.diff(z[order]) > .035+.011*z[order[:-1]]
    for end in np.flatnonzero(jumps)+1:
        if min(end,len(order)-end) < max(3,.15*len(order)):
            continue
        left = projected[order[:end]]
        right = projected[order[end:]]
        for a,b in ((left,right),(right,left)):
            hull = cv2.convexHull(a.astype(np.float32))
            n = sum(cv2.pointPolygonTest(hull,tuple(x),False)>0. for x in b)
            if n < max(3,.15*len(b)):
                break
        else:
            raise _Reject("two_sheets")


def _check_beams(view, rows, members, proof):
    """Look *from the transmitter* for longer rays enclosed by near returns.

    This uses actual angular neighbours before voting. A camera ray can
    legitimately look behind a surface seen from a displaced LiDAR. Only a
    bracket from the physical scan contributes a contradiction here.
    """
    scan = view.scans[-1]
    raw = (scan.points_enu[rows]-scan.origin)@view.camera.optical_to_enu
    norm = np.linalg.norm(raw,axis=1)
    unit = raw/norm[:,None]
    axis = unit[members].mean(axis=0)
    _require(np.linalg.norm(axis) > .1, "bad_axis")
    axis /= np.linalg.norm(axis)
    tmp = np.eye(3)[np.argmin(abs(axis))]
    ex = np.cross(axis,tmp)
    ex /= np.linalg.norm(ex)
    basis = np.stack([ex,np.cross(axis,ex)],axis=1)
    positive = unit@axis
    _require(np.all(positive[members] > .10), "wide_return")
    # Use the gnomonic tangent plane for angular containment. It preserves
    # the straight edges of the convex cone, even near an image edge.
    projected = (unit@basis)/np.maximum(positive[:,None],.10)
    support = projected[members]
    dist = norm[members]
    _split_sheets(support,raw[members,2]+((scan.origin-view.camera.origin)@
                  view.camera.optical_to_enu)[2])
    hull = cv2.convexHull(support.astype(np.float32))
    _require(cv2.contourArea(hull)>1.e-9, "degenerate_cone")
    inside = np.flatnonzero((positive>.1))
    probes = [j for j in inside if cv2.pointPolygonTest(hull,tuple(projected[j]),False)>0.]
    _require(len(probes) <= 8192 and len(support)<=6144, "overload")
    through, front = [], []
    # Bound each neighbourhood to at most 16 measured points plus self.
    # One small through-hole at a silhouette edge is not repeated mixing.
    for start in range(0,len(probes),64):
        group = np.asarray(probes[start:start+64])
        offset = support[None,:,:]-projected[group,None,:]
        d2 = (offset**2).sum(axis=2)
        d2[d2 < 1.e-15] = np.inf
        ix = np.argpartition(d2,16,axis=1)[:,:16]
        neighbours = dist[ix]
        center = norm[group,None]
        gap = .048+.018*np.minimum(neighbours,center)
        for sign,output in ((1,through),(-1,front)):
            depth_mask = sign*(center-neighbours) > gap
            # A footprint on the front of a slanted surface must not
            # count as an enclosed hole without actual opposing neighbours.
            for k in np.flatnonzero(depth_mask.sum(axis=1) >= 3):
                ids = ix[k,depth_mask[k]]
                directions = offset[k,ids]
                phi = np.sort(np.arctan2(directions[:,1],directions[:,0]))
                if np.max(np.diff(np.r_[phi, phi[0]+2*np.pi])) < np.pi-.025:
                    output.append(int(group[k]))
    proof.update(enclosed=len(probes), pierced=len(through), blocked=len(front))
    # Test a local neighbourhood too: a large front should not dilute a
    # densely perforated patch down to an acceptable global fraction.
    for bad in (through,front):
        if len(bad)<3:
            continue
        _require(len(bad)<.15*len(probes), "pierced")
        flagged = np.zeros(len(rows),dtype=bool)
        flagged[bad] = True
        all_uv = projected[probes]
        for j in bad:
            near = np.argsort(((all_uv-projected[j])**2).sum(axis=1),kind="stable")[:16]
            _require(flagged[np.asarray(probes)[near]].sum()<4, "local_split")


def _edge(points, collar, proof):
    # Do not mistake an arbitrarily cropped sloping road or wall for a target.
    q, z = points[:, :2], points[:, 2]
    fit = np.column_stack((q, np.ones(len(q))))
    beta, _, rank, _ = np.linalg.lstsq(fit, 1./z, rcond=None)
    _require(rank == 3, "collinear")
    planar = abs(1.-z*(fit@beta)) <= .04/z+.020
    c, cz = collar[:, :2], collar[:, 2]
    same = abs(1.-cz*(np.column_stack((c, np.ones(len(c))))@beta)) <= .05/cz+.03
    proof.update(planar=float(planar.mean()), continuation=float(same.mean()))
    _require(planar.mean() < .80 or same.mean() < .30, "continuous_wall")
    median = float(np.median(z))
    _require(np.mean(abs(cz-median) < .09+.08*median) < .45, "ambiguous_boundary")
    # Two actual downstream regions separated by at least 90 degrees.
    keys = np.floor(np.arctan2(c[:,1], c[:,0])*4./np.pi+.5).astype(int) % 8
    back = cz > max(np.percentile(z, 90)+.06, median*1.10+.08)
    regions = np.flatnonzero(np.bincount(keys[back], minlength=8) >= 2)
    proof["back_regions"] = regions.tolist()
    gap = abs(regions[:,None]-regions[None,:])
    _require(((gap >= 2) & (gap <= 6)).any(), "no_backing")


def _pick(view, ids, points, proof):
    cam = view.camera
    xyz = view.scans[-1].points_enu[ids]
    d = np.linalg.norm(xyz-cam.origin, axis=1)
    bins = _cell(points[:, :2])
    cells = np.unique(bins)
    reps = []
    for b in cells:
        idx = np.flatnonzero(bins == b)
        order = np.lexsort((points[idx,0],points[idx,1],d[idx]))
        reps.append(idx[order[(len(order)-1)//2]])
    reps = np.asarray(reps)
    distances = d[reps]
    med = float(np.median(distances))
    size = np.max(abs(points[reps,:2]), axis=1)
    parity = (cells//12+cells%12)%2
    proof.update(rows=ids[reps].tolist(), observed=ids.tolist(), median=med, medians=[])
    for sub in (size <= .8, size <= .6, parity == 0, parity == 1):
        _require(sub.sum() >= 4, "incomplete_sectors")
        other = float(np.median(distances[sub]))
        proof["medians"].append(other)
        _require(abs(other-med) <= .10+.05*med, "unstable")
    # A median of two measurements is not itself a return. Report a point
    # at the median only when an actual measured beam lies close enough.
    radius = np.linalg.norm(points[reps,:2], axis=1)
    pick = reps[np.lexsort((cells, radius, np.abs(distances-med)))[0]]
    _require(abs(float(d[pick])-med) <= .04+.015*med, "empty_median")
    proof["selected"] = int(ids[pick])
    return Estimate(tuple(xyz[pick]), None, "lidar_coverage", .61, len(reps))


def estimate(view, *, evidence=None):
    """One calibrated view. No access to auxiliary models, images or depth."""
    log = {}
    try:
        rows, projected, inside = _project(view, log)
        points = projected[inside]
        member = _part(points, log)
        # Test the unpruned sheet first. A detached component or a slot
        # between rows must not erase contradicting physical directions.
        _check_beams(view, rows, np.flatnonzero(inside)[member], log)
        keep = _shape(points, member, log)
        _, half = box_pixels(view)
        if not np.array_equal(keep,member):
            _check_beams(view, rows, np.flatnonzero(inside)[keep], log)
        _mix(points, keep, half, view.camera, log)
        _edge(points[keep], projected[~inside], log)
        return _pick(view, rows[inside][keep], points[keep], log)
    except _Reject as exc:
        log["refusal"] = str(exc)
        return Estimate(None, None, "lidar_coverage", 0., 0, "coverage:"+str(exc))
    finally:
        if evidence is not None:
            evidence.update(log)
