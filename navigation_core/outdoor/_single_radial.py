"""Single-station beam topology. The camera and laser have different centres."""
from dataclasses import replace

import cv2
import numpy as np

from . import foreground, frustum as f
from ._ranging_geometry import box_pixels
from .contracts import Estimate


def _det(x, y):
    return x[..., 0]*y[..., 1]-x[..., 1]*y[..., 0]


def _triangulate(uv, ids):
    """Quantize only to index Subdiv2D. All geometry uses unrounded directions."""
    loc = np.rint(uv[ids]*8192).astype(int)
    loc -= loc.min(axis=0)
    w, h = loc.max(axis=0)+2
    keys = loc[:, 1]*w+loc[:, 0]
    ordered, first = np.unique(keys, return_index=True)
    if len(first) < 3:
        return np.empty((0, 3), int)
    mesh = cv2.Subdiv2D((0, 0, int(w), int(h)))
    mesh.insert(loc[first].astype(np.float32))
    faces = np.asarray(mesh.getTriangleList()).reshape(-1, 3, 2)
    x, y = np.rint(faces).astype(int).transpose(2, 0, 1)
    query = y*w+x
    lookup = np.minimum(np.searchsorted(ordered, query), len(ordered)-1)
    valid = np.all((ordered[lookup] == query) & (x >= 0) & (x < w), axis=1)
    return ids[first[lookup[valid]]]


def _angular(view, scene, eligible):
    """The complete observed beam field, including hits projected out of frame.

    In pinhole coordinates at the scanner, a ray is a point and the cone of
    a physical triangle projects to a triangle. A rear beam between two
    nearer beams can therefore break a link before any camera crop.
    """
    p, cam = scene.points, view.camera
    vec = (scene.visible-view.scans[-1].origin) @ cam.optical_to_enu
    length = np.linalg.norm(vec, axis=1)
    direction = vec/length[:, None]
    uv = vec[:, :2]/np.maximum(vec[:, 2:], 1.e-7)
    forward = direction[:, 2] > .23
    seed = scene.sample[eligible & forward[scene.sample]]
    f._need(len(seed) >= 3, "insufficient_forward_rays")
    bounds = uv[seed]
    include = forward & np.all((uv > bounds.min(axis=0)-.35) & (uv < bounds.max(axis=0)+.35), axis=1)
    raw = _triangulate(uv, np.flatnonzero(include))
    f._need(len(raw), "no_beam_triangles")
    mapping = np.full(len(length), -1)
    mapping[scene.sample] = np.arange(len(p.z))
    faces = mapping[raw]
    sides = np.stack([faces[:, [0, 1]], faces[:, [1, 2]], faces[:, [2, 0]]], axis=1)
    edges, which = np.unique(np.sort(sides.reshape(-1, 2), axis=1), axis=0, return_inverse=True)
    i, j = edges.T
    a, b = scene.sample[i], scene.sample[j]
    gap = np.linalg.norm(direction[a]-direction[b], axis=1)
    delta = abs(length[a]-length[b])
    z = np.minimum(length[a], length[b])
    cam_z = np.minimum(p.z[i], p.z[j])
    local = (i >= 0) & (gap <= .085)
    radial = delta <= .035+(.014+1.65*gap)*z
    link = local & (gap <= .061) & radial & (abs(p.z[i]-p.z[j]) <= .065+.14*cam_z)
    # A physical range step must point the same way in the optical view.
    cut = (local & ~link & (delta > .065+(.032+.9*gap)*z)
           & (abs(p.z[i]-p.z[j]) > .065+.032*cam_z)
           & ((p.z[i]-p.z[j])*(length[a]-length[b]) > 0.))
    ok = link[which.reshape(-1, 3)].all(axis=1) & eligible[faces].all(axis=1)
    faces = faces[ok]
    xy = uv[scene.sample]
    a, b, c = xy[faces].transpose(1, 0, 2)
    det = _det(b-a, c-a)
    longest = np.maximum.reduce([np.linalg.norm(d, axis=1) for d in (b-a, c-a, b-c)])
    stable = abs(det) >= .0012*longest
    u, v, w = p.uv[faces].transpose(1, 0, 2)
    area = _det(v-u, w-u)
    longest = np.maximum.reduce([np.linalg.norm(d, axis=1) for d in (v-u, w-u, v-w)])
    # A folded or back-facing sheet is not shared-camera evidence.
    stable &= (abs(area) >= .9*longest) & (area*det > 0.)
    return f._Mesh(edges[local], link[local], cut[local], faces[stable]), xy


def _shadows(scene, mesh, xy, proof):
    """Hide only points inside a real front face in RGB and outside its beam cone.

    A signed distance to a convex hull containing the *whole* measured
    front layer conservatively excludes crossings of adjacent faces.
    Interpolated Z is used only for a rejection test, never as a range.
    """
    p = scene.points
    hidden = np.zeros(len(p.z), bool)
    record = proof["bypass"] = []
    for ids in f._components(mesh.triangles):
        if len(ids) < 7:
            continue
        select = np.zeros(len(p.z), bool)
        select[ids] = True
        faces = mesh.triangles[select[mesh.triangles].all(axis=1)]
        if len(faces) < 3:
            continue
        lo, hi = np.min(p.z[ids]), np.max(p.z[ids])
        layer = (p.z >= .85*lo-.065) & (p.z <= 1.15*hi+.065)
        layer &= np.all(abs(xy) < 5., axis=1)
        hull = cv2.convexHull(xy[layer].astype(np.float32))
        low, high = p.uv[ids].min(axis=0), p.uv[ids].max(axis=0)
        rear = (p.inside() & ~hidden & (p.z > hi+.10+.05*hi)
                & np.all((p.uv > low) & (p.uv < high), axis=1))
        a, b, c = p.uv[faces].transpose(1, 0, 2)
        d = _det(b-a, c-a)
        for j in np.flatnonzero(rear):
            gap = -cv2.pointPolygonTest(hull, tuple(map(float, xy[j])), True)
            if gap < .009 or np.max(abs(xy[j])) >= 4.:
                continue
            # Require >= .28 RGB pixels from all edges, with interior
            # barycentric weights and a real optical-depth separation.
            t = p.uv[j]
            w = np.column_stack([_det(b-t, c-t), _det(c-t, a-t), _det(a-t, b-t)])/d[:, None]
            k = int(np.argmax(w.min(axis=1)))
            if w[k].min() < .035:
                continue
            sides = np.array([b[k]-c[k], c[k]-a[k], a[k]-b[k]])
            margin = float(min(abs(d[k])*w[k]/np.linalg.norm(sides, axis=1)))
            z = float(1./(w[k] @ (1./p.z[faces[k]])))
            if margin >= .28 and p.z[j] > z+.10+.05*z:
                hidden[j] = True
                record.append(dict(rear=int(p.row[j]), face=p.row[faces[k]].tolist(),
                                   margin_px=margin, beam_margin=gap, optical_z=z))
    return hidden


def _remove(scene, mesh, hidden):
    if not np.any(hidden):
        return scene, mesh
    keep = ~hidden
    idx = keep.cumsum()-1
    e = keep[mesh.edges].all(axis=1)
    t = keep[mesh.triangles].all(axis=1)
    return (replace(scene, points=scene.points.take(keep), sample=scene.sample[keep]),
            f._Mesh(idx[mesh.edges[e]], mesh.link[e], mesh.cut[e], idx[mesh.triangles[t]]))


def recover(view, proof):
    """Apply the frozen sheet tests to an independent physical ray graph."""
    proof.update(components=[], modality="abstain")
    scene = f._collect(view, proof)
    p = scene.points
    cam = view.camera
    planes = foreground._planes(p.take(~p.inside()))
    extension = (abs(foreground._design(p) @ planes.T-1.) <= .018+.07/p.z[:, None]).any(axis=1)
    eligible = p.inside() & ~extension
    mesh, xy = _angular(view, scene, eligible)
    proof["faces"] = len(mesh.triangles)
    f._need(len(mesh.triangles), "no_radial_sheet")
    hidden = _shadows(scene, mesh, xy, proof)
    scene, mesh = _remove(scene, mesh, hidden)
    p = scene.points
    optical = f._mesh(scene, view.scans[-1].origin, eligible[~hidden], cam)
    f._fragmentation(p, optical, cam, proof)
    owner, history = f._history(scene, cam)
    cells = f._cells(p.xy)
    center, half = box_pixels(view)
    clipped = np.column_stack((center-half <= 3., center+half >= np.array([cam.width, cam.height])-3.)).ravel()
    groups = list(f._components(mesh.triangles))
    witness = f._witnesses(p, mesh, groups)
    choices = []
    for ids in groups:
        if len(ids) < 7:
            continue
        detail = dict(current=len(ids), members=p.row[ids].tolist())
        proof["components"].append(detail)
        try:
            # This branch has no colour or auxiliary imagery. Sparse
            # fragments cannot qualify merely by being nearest.
            item = f._candidate(view, scene, mesh, witness, ids, owner, history, cells, clipped,
                                (None, None, ()), detail)
            choices.append(item)
            detail["reason"] = "nearer_layer" if detail["blocked"] else "eligible"
        except f._Abstain as exc:
            detail["reason"] = str(exc)
    f._need(choices, "no_radial_support")
    choices.sort(key=lambda c: (c.detail["blocked"], -c.score))
    best = choices[0]
    f._need(not best.detail["blocked"], "nearer_layer")
    for rival in choices[1:]:
        f._need(best.score-rival.score >= .12 and not
                (rival.median < best.median-.08-.045*best.median and rival.mass >= .2*best.mass),
                "competing_sheets")
    row = int(p.row[best.point])
    proof.update(selected_row=row, decision="accepted", modality="radial_laser")
    return Estimate(tuple(p.xyz[best.point]), None, "lidar", best.score, best.support, "radial_laser")
