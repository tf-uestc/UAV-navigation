"""F9. Match visible laser rays to continuous local patches of native near depth."""
from dataclasses import replace

import cv2
import numpy as np

from . import near_backup, relief
from ._ranging_geometry import FRESH_NS
from .contracts import Estimate


def _surface(g, proof):
    """No points are inferred across missing pixels. The same thresholds apply to every view."""
    labels = relief._components(g)
    counts = np.bincount(labels[g.core])
    ids = [int(i) for i in np.argsort(-counts, kind="stable") if i and counts[i]]
    if not ids or counts[ids[0]] < max(48, .28*g.core.sum()):
        proof["near"] = "insufficient_core"
        return
    if len(ids) > 1 and 2*counts[ids[1]] >= counts[ids[0]]:
        proof["near"] = "rival_component"
        return
    patch = labels == ids[0]
    inside = patch & g.inside
    n = int(inside.sum())
    spill = int((patch & ~g.inside).sum())
    proof.update(core_pixels=int(counts[ids[0]]), area=n, spill=spill)
    if n < max(96, .10*g.inside.sum()) or spill > .30*n:
        proof["near"] = "unlocalized_component"
        return
    kernel = np.ones((3, 3), np.uint8)
    inner = (cv2.erode(patch.astype(np.uint8), kernel, borderType=cv2.BORDER_CONSTANT,
                       borderValue=0) > 0) & inside
    native = g.source.astype(np.float32)
    med = cv2.medianBlur(native, 3)
    inner &= abs(native-med) <= .012+.008*native
    # Erosion or unstable pixels can sever a thin ramp between two competing
    # surfaces. Rebuild depth-consistent adjacency; label connectivity alone
    # would also bridge a large jump along an otherwise connected contour.
    pieces = relief._components(replace(g, z=np.where(inner, g.z, 0.)))
    central = np.bincount(pieces[g.core])
    keep = [int(i) for i in np.argsort(-central, kind="stable") if i and central[i]]
    if not keep or (len(keep)>1 and 2*central[keep[1]] >= central[keep[0]]):
        proof["near"] = "ambiguous_interior"
        return
    inner = pieces == keep[0]
    if inner.sum() < max(64, .60*n) or (inner & g.core).sum() < 28:
        proof["near"] = "thin_or_noisy"
        return
    samples = g.source[inner]
    spread = np.ptp(np.percentile(samples, [10, 90]))
    noise = float(np.median(abs(native-med)[inner]))
    if (spread < max(.008, 6.*noise) or np.median(abs(samples-np.median(samples))) < .0015
            or noise > .012):
        proof["near"] = "stuck_or_noisy_depth"
        return
    # A range boundary cropping the continuous surface of a wall is not a target edge.
    x, y, z = g.x[inner], g.y[inner], g.z[inner]
    design = np.column_stack([x,y,np.ones(len(z))])
    coeff = np.linalg.lstsq(design, 1./z, rcond=None)[0]
    residue = float(np.percentile(abs(z*(design@coeff)-1.), 80))
    # A detached component cannot supply an edge to this one.
    retained = patch & (cv2.dilate(inner.astype(np.uint8),kernel)>0)
    sides = relief._cliffs(g, retained)
    proof.update(planarity=residue, cliffs=sides, interior=int(inner.sum()))
    both = (sides[0] and sides[1]) or (sides[2] and sides[3])
    if not both and residue < .035:
        proof["near"] = "plane_without_measured_edges"
        return
    # Border clipping must not build a surface from a short fringe of a larger object.
    edge = inside & ~inner
    if edge.any() and np.mean((g.source[edge] <= .315) | (g.source[edge] >= 2.97)) > .60:
        proof["near"] = "range_truncation"
        return
    return inner


def _rays(rays):
    """One vote per direction. Keep the first physical hit from the laser origin."""
    vectors = rays.end-rays.origin
    radius = np.linalg.norm(vectors, axis=1)
    keys = np.rint(vectors/radius[:,None]*2048).astype(np.int64)
    _, direction = np.unique(keys, axis=0, return_inverse=True)
    keep = relief._first(direction, radius, rays.row)
    return relief._Rays(rays.origin, rays.end[keep], rays.row[keep], rays.stamp)


def _paired(g, inner, rays, packet, proof):
    if rays.origin[2] >= np.min(g.z[inner])-.04:
        proof["near"] = "unsupported_beam_origin"
        return
    matches, opposed, visible, bypass, crossed = relief._votes(rays, packet.camera.K, g, inner)
    positive = relief._cells(matches, rays, g)
    conflict = relief._cells(opposed, rays, g)
    # Count conflicting rays even when several are in the same angular cell.
    # Discard that cell in full. Other, independently supported cells can survive.
    good0 = positive >= 0
    bad = conflict >= 0
    positive[bad] = -1
    iy, ix = np.nonzero(positive >= 0)
    n = len(iy)
    core = np.s_[2:6,2:6]
    c = int((positive[core] >= 0).sum())
    proof.update(agree=relief._record(matches,rays,positive),
                 oppose=relief._record(opposed,rays,conflict),
                 positive_before=int(good0.sum()), beam_count=len(matches),
                 contrary_count=len(opposed), core_cells=c, bypass=bypass, crossings=crossed,
                 visible=visible)
    if (len(opposed)*5 > len(matches) or int(bad.sum())*4 > n
            or int(bad[core].sum())*4 > c):
        proof["near"] = "contradictory_beams"
        return
    if (n < 8 or c < 3 or len(matches) < 12 or len(np.unique(iy)) < 3 or len(np.unique(ix)) < 3):
        proof["near"] = "insufficient_independent_support"
        return
    chosen, u, v = matches[positive[iy,ix]].T
    xy = np.column_stack((g.x[v,u],g.y[v,u]))
    if (min(np.ptp(xy,axis=0)) < .45 or
            np.linalg.eigvalsh(np.cov(xy.T,bias=True))[0] < .018):
        proof["near"] = "one_dimensional_support"
        return
    distance = np.linalg.norm(rays.end[chosen], axis=1)
    med = float(np.median(distance))
    # The decision must be supported across the depth image, not just at one narrow end.
    reference = float(np.median(g.source[inner]))
    proof.update(cell_median_m=med, native_median_m=reference)
    if abs(med-reference) > .10+.095*reference:
        proof["near"] = "biased_surface_sample"
        return
    rank = np.lexsort((rays.row[chosen], np.linalg.norm(xy, axis=1), abs(distance-med)))
    j = int(rank[0])
    i = int(rays.row[chosen[j]])
    proof.update(selected_row=i, native_pixel=[int(u[j]),int(v[j])],
                 modality="paired_laser", near="accepted")
    return i, n


def supplement(baseline, view, depth_view=None, *, evidence=None):
    """On success return exactly one existing row of the latest registered scan."""
    proof = {} if evidence is None else evidence
    proof.clear()
    proof["modality"] = "preserved" if baseline.surface_enu is not None else "abstain"
    if baseline.surface_enu is not None:
        return baseline
    if (not near_backup._aligned(view, depth_view) or depth_view.depth_m is None):
        proof["near"] = "no_native_packet"
        return baseline
    rays = relief._latest(view,proof)
    if rays is None or not 0 <= depth_view.camera.stamp_ns-rays.stamp <= FRESH_NS:
        proof["near"] = "missing_current_scan"
        return baseline
    g = relief._native_grid(depth_view,proof)
    if g is None:
        return baseline
    inner = _surface(g,proof)
    if inner is None:
        return baseline
    pair = _paired(g, inner, _rays(rays), depth_view, proof)
    if pair is None:
        return baseline
    row, support = pair
    return Estimate(tuple(view.scans[-1].points_enu[row]), None, "lidar",
                    min(.85, .45+.01*support), support, "near_paired_laser")
