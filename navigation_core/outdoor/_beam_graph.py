"""F12 physical beam graph. No optical depth or other camera is an input."""
from dataclasses import dataclass

import cv2
import numpy as np

from . import _single_radial, foreground, near_pair, relief
from ._ranging_geometry import FRESH_NS, HISTORY_NS, Returns, box_pixels


class Reject(Exception):
    pass


def require(ok, why):
    if not ok:
        raise Reject(why)


@dataclass(frozen=True)
class Graph:
    p: Returns         # Original rows, including beams not in the colour image
    xy: np.ndarray     # Local tangent plane of the physical scanner
    length: np.ndarray
    visible: np.ndarray
    eligible: np.ndarray
    ring: np.ndarray
    edges: np.ndarray
    link: np.ndarray
    jumps: np.ndarray


def _connected(near, far, chord, dz, min_z):
    """Range-image angle of incidence, with a bounded distance tolerance.

    beta = atan2(near*sin(alpha), far-near*cos(alpha)-tolerance).
    Compare to 20 degrees without dividing by a tiny difference.
    """
    cosine = 1.-.5*chord**2
    sine = chord*np.sqrt(np.maximum(0., 1.-.25*chord**2))
    aligned = near*sine+1.e-10 >= np.tan(np.deg2rad(20.))*(far-near*cosine-.025)
    return aligned & (chord <= .060+1.e-12) & (dz <= .06+.18*min_z+1.e-10)


def _tangent(unit, ids):
    # A rotation of the rig rotates all directions together. No preference
    # is assigned to an image location, a world axis, or an optical channel.
    n = unit[ids].mean(axis=0)
    require(np.linalg.norm(n) > .05, "undefined_beam_cone")
    n /= np.linalg.norm(n)
    a = np.eye(3)[np.argmin(abs(n))]
    u = np.cross(a, n)
    u /= np.linalg.norm(u)
    v = np.cross(n, u)
    depth = unit @ n
    xy = np.column_stack([unit@u, unit@v])/np.maximum(.1, depth[:, None])
    return xy, depth > .15


def _nearest(uv, z, valid):
    idx = np.flatnonzero(valid)
    if not len(idx):
        return idx
    _, key = np.unique(np.floor(uv[idx]), axis=0, return_inverse=True)
    return idx[relief._first(key.ravel(), z[idx], uv[idx, 0], uv[idx, 1])]


def _group(n, edges, eligible):
    """Only measured adjacent in-box samples can join two surfaces."""
    links = edges[eligible[edges].all(axis=1)]
    adjacent = {}
    for i, j in links:
        adjacent.setdefault(i, []).append(j)
        adjacent.setdefault(j, []).append(i)
    seen = np.zeros(n, bool)
    groups = []
    for i in adjacent:
        if seen[i]:
            continue
        seen[i] = True
        ids = [i]
        for j in ids:
            for k in adjacent[j]:
                if not seen[k]:
                    seen[k] = True
                    ids.append(k)
        if len(ids) >= 3:
            groups.append(np.sort(ids))
    return groups


def build(view, proof):
    cam = view.camera
    require(view.scans, "no_scan")
    scan = view.scans[-1]
    stamp = cam.stamp_ns-scan.stamp_ns
    proof.update(scan_ns=scan.stamp_ns, laser_origin=scan.origin.tolist(), age_ns=stamp,
                 camera_origin=cam.origin.tolist(), raw=len(scan.points_enu))
    require(0 <= stamp <= FRESH_NS, "stale_scan")
    center, half = box_pixels(view)
    require(min(half) >= 1.5, "unresolved_box")
    raw = relief._latest(view, {})
    require(raw is not None, "empty_scan")
    rays = near_pair._rays(raw)
    z = rays.end[:, 2]
    uv = relief._project(rays.end, cam.K)
    valid = (z > .01) & np.all(np.isfinite(uv), axis=1)
    uv[~valid] = -1.e6
    collar = valid & np.all(abs(uv-center) < half+np.maximum(.8*half, 16.), axis=1)
    idx = _nearest(uv, z, collar)
    measured = np.zeros(len(z), bool)
    measured[idx] = True
    p = Returns(scan.points_enu[rays.row], uv, (uv-center)/half, z,
                np.full(len(z), stamp), rays.row)
    ring = measured & ~p.inside()
    inside = measured & p.inside()
    proof.update(first=len(z), inside=int(inside.sum()), ring=int(ring.sum()))
    require(inside.sum() >= 3, "sparse_current")
    planes = foreground._planes(p.take(ring))
    candidates = np.flatnonzero(inside)
    residual = abs(foreground._design(p.take(candidates)) @ planes.T-1.)
    exterior = (residual <= .018+.07/z[candidates, None]).any(axis=1)
    eligible = inside.copy()
    eligible[candidates[exterior]] = False
    proof.update(planes=len(planes), continued=int(exterior.sum()), eligible=int(eligible.sum()))
    require(eligible.sum() >= 3, "exterior_surface")
    vectors = rays.end-rays.origin
    length = np.linalg.norm(vectors, axis=1)
    unit = vectors/length[:, None]
    xy, forward = _tangent(unit, inside)
    seed = eligible & forward
    require(seed.sum() >= 3, "undefined_beam_cone")
    lo, hi = xy[seed].min(axis=0), xy[seed].max(axis=0)
    region = np.flatnonzero(forward & np.all((xy > lo-.3) & (xy < hi+.3), axis=1))
    # Insert *all* first beams around the detector before selecting any
    # candidate. Off-screen occluders can break an apparent graph link.
    faces = _single_radial._triangulate(xy, region)
    require(len(faces), "degenerate_beam_graph")
    edges = np.unique(np.sort(np.vstack((faces[:, :2], faces[:, 1:], faces[:, [0, 2]])), axis=1), axis=0)
    i, j = edges.T
    gap = np.linalg.norm(unit[i]-unit[j], axis=1)
    local = (gap <= .060+1.e-12) & (eligible[i] | eligible[j]) & valid[i] & valid[j]
    edges, gap = edges[local], gap[local]
    i, j = edges.T
    near = np.minimum(length[i], length[j])
    far = np.maximum(length[i], length[j])
    dz = abs(z[i]-z[j])
    min_z = np.minimum(z[i], z[j])
    link = _connected(near, far, gap, dz, min_z)
    jump = (~link & ((z[i]-z[j])*(length[i]-length[j]) > 0.)
            & (far-near > .05+(.03+.55*gap)*near) & (dz > .05+.03*min_z))
    graph = Graph(p, xy, length, measured, eligible, ring, edges, link, jump)
    groups = _group(len(z), edges[link], eligible)
    proof.update(angular_points=len(region), links=int(link.sum()), jumps=int(jump.sum()),
                 components=len(groups))
    require(groups, "no_connected_front")
    return graph, groups


def associations(graph, groups):
    """Every rear beam belongs to at most one claimant. Opposition is never erased."""
    i, j = graph.edges[graph.jumps].T
    front = np.where(graph.length[i] < graph.length[j], i, j)
    back = np.where(graph.length[i] < graph.length[j], j, i)
    group = np.full(len(graph.length), -1)
    for k, ids in enumerate(groups):
        group[ids] = k
    eligible = np.flatnonzero(group[front] >= 0)
    winner = np.full(len(group), -1)
    if len(eligible):
        dist = np.linalg.norm(graph.xy[front]-graph.xy[back], axis=1)
        at = eligible[relief._first(back[eligible], dist[eligible], graph.length[front[eligible]],
                                    front[eligible])]
        winner[back[at]] = group[front[at]]
    return front, back, winner[back]


def history(view, graph, reps, proof):
    """Earlier beams corroborate only. They never fill a hole or supply an endpoint."""
    if len(view.scans) < 2:
        return []
    p, cam = graph.p, view.camera
    measurements = []
    seen = set()
    for scan in reversed(view.scans[-5:-1]):
        age = cam.stamp_ns-scan.stamp_ns
        if age > HISTORY_NS:
            break
        if np.linalg.norm(scan.origin-view.scans[-1].origin) > .02:
            continue
        start = (scan.origin-cam.origin) @ cam.optical_to_enu
        end = (scan.points_enu-cam.origin) @ cam.optical_to_enu
        length = np.linalg.norm(end-start, axis=1)
        use = np.flatnonzero((length >= .14999) & (length <= 70.05))
        if not len(use):
            continue
        rays = near_pair._rays(relief._Rays(start, end[use], use, scan.stamp_ns))
        uv = relief._project(rays.end, cam.K)
        pick = ((rays.end[:, 2] > .01) & (uv >= 0.).all(axis=1)
                & (uv < [cam.width, cam.height]).all(axis=1)
                & (uv >= p.uv[reps].min(axis=0)-6.).all(axis=1)
                & (uv <= p.uv[reps].max(axis=0)+6.).all(axis=1))
        idx = _nearest(uv, rays.end[:, 2], pick)
        if not len(idx):
            continue
        # A repeated camera pixel is a duplicate, including across scans.
        old = np.floor(uv[idx])
        current = np.floor(p.uv[graph.visible])
        key = old[:, 1]*cam.width+old[:, 0]
        idx = idx[~np.isin(key, current[:, 1]*cam.width+current[:, 0])]
        if not len(idx):
            continue
        gap = np.linalg.norm(uv[idx, None]-p.uv[reps], axis=2)
        who = np.argmin(gap, axis=1)
        target = reps[who]
        dx = gap[np.arange(len(gap)), who]
        z = rays.end[idx, 2]
        good = ((dx >= .8) & (dx <= 5.) & (abs(z-p.z[target]) <= .035+(.012+dx/cam.K[0, 0])*z))
        used = set()
        for a in np.flatnonzero(good)[np.argsort(dx[good], kind="stable")]:
            row = int(p.row[target[a]])
            pixel = tuple(np.floor(uv[idx[a]]).astype(int))
            if row in used or pixel in seen:
                continue
            seen.add(pixel)
            used.add(row)
            measurements.append((scan.stamp_ns, int(rays.row[idx[a]]), row, uv[idx[a]]-p.uv[target[a]]))
    # No historical vote from a single displaced exposure or from an
    # apparently translating sparse object. Do not promote a single anchor.
    proof["historical_matches"] = [[t, old, row, *delta.tolist()] for t, old, row, delta in measurements]
    if len({m[0] for m in measurements}) < 2 or len({m[2] for m in measurements}) < 2:
        return []
    offsets = np.asarray([m[3] for m in measurements])
    if np.linalg.norm(offsets.mean(axis=0)) > 1.5:
        return []
    owners = dict()
    for stamp, old, current, _ in measurements:
        owners.setdefault(current, [stamp, old, current])
    return list(owners.values())


def alternating(graph, contact, proof):
    """Count back rays bracketed in the *scanner's* local angular neighbourhood.

    A fragmented layer may belong to several graph components. Test all
    its measured banks before the parts are allowed to compete. The hull
    only bounds the denominator. Every opposing ray still needs actual
    closer directions on opposing sides within the physical link range.
    """
    p = graph.p
    f, b, _ = contact
    core = p.inside(.8)
    edge = core[f] & core[b]
    f, b = np.unique(f[edge]), np.unique(b[edge])
    detail = proof["alternation"] = dict(front=p.row[f].tolist(), rear=p.row[b].tolist(), opposed=[])
    if min(len(f), len(b)) < 3:
        return
    hull = cv2.convexHull(graph.xy[f].astype(np.float32))
    observed = np.flatnonzero(core)
    enclosed = np.array([cv2.pointPolygonTest(hull, tuple(t), True) >= -1.e-6 for t in graph.xy[observed]])
    n = int(enclosed.sum())
    rear = np.intersect1d(observed[enclosed], b)
    detail["observed"] = n
    if len(rear) < max(3., .16*min(n, len(f))):
        return
    alternating_rows = []
    # Bound scratch storage even for a scene with thousands of discontinuities.
    for start in range(0, len(rear), 64):
        rows = rear[start:start+64]
        vec = graph.xy[f]-graph.xy[rows, None]
        nearby = np.einsum("ijk,ijk->ij", vec, vec) <= .06**2
        nearby &= graph.length[f] < graph.length[rows, None]-.05-.03*graph.length[f]
        for j in np.flatnonzero(nearby.sum(axis=1) >= 2):
            a = f[nearby[j]]
            dx, dy = vec[j, nearby[j]].T
            theta = np.arctan2(dy, dx)
            order = np.argsort(theta)
            theta = theta[order]
            spread = np.diff(np.r_[theta, theta[0]+2.*np.pi])
            if spread.max() > np.pi+.38:
                continue
            alternating_rows.append(int(rows[j]))
            # Save the actual nearest opposite pair for a local audit.
            pair = int(np.argmin(abs(theta-theta[0]-np.pi)))
            detail["opposed"].append([int(p.row[rows[j]]), int(p.row[a[order[0]]]),
                                      int(p.row[a[order[pair]]])])
    # Interior directions outside the jumps may swamp an interleaved
    # boundary. Also check the bank itself if opposition spans the face
    # in both dimensions. A localized occluding edge is not such a pattern.
    count = len(alternating_rows)
    distributed = count >= 3 and min(np.ptp(p.xy[alternating_rows], axis=0)) >= .40
    detail["distributed"] = bool(distributed)
    repeated = distributed and count >= .16*(len(f)+count)
    require(count < max(3., .16*n) and not repeated, "interleaved_beams")
