"""Print only anonymous counts for a complete set of boxed F4 abstentions."""
import argparse
from collections import Counter, defaultdict
import json
from pathlib import Path

import numpy as np

from navigation_core.outdoor import foreground, near_pair, relief
from navigation_core.outdoor._ranging_geometry import Returns, FRESH_NS, HISTORY_NS, box_pixels
from .sensors import read_observation, view_for


def _counts(view):
    cam = view.camera
    center, half = box_pixels(view)
    scope = half + np.maximum(16., .8 * half)
    frames = []
    for scan in reversed(view.scans[-5:]):
        if cam.stamp_ns - scan.stamp_ns > HISTORY_NS:
            break
        # Derive the first physical returns of each sweep separately.
        end = (scan.points_enu - cam.origin) @ cam.optical_to_enu
        origin = (scan.origin - cam.origin) @ cam.optical_to_enu
        d = np.linalg.norm(end - origin, axis=1)
        rows = np.flatnonzero((d >= .14999) & (d <= 70.05))
        if not len(rows):
            continue
        rays = near_pair._rays(relief._Rays(origin, end[rows], rows, scan.stamp_ns))
        uv = relief._project(rays.end, cam.K)
        keep = (rays.end[:, 2] > .01) & np.all(abs(uv - center) < scope, axis=1)
        pix = uv[keep]
        z = rays.end[keep, 2]
        if len(z):
            frames.append((pix, z, np.full(len(z), scan.stamp_ns)))
    if not frames:
        return Counter(no_direction=1)
    uv, z, stamp = (np.concatenate(part) for part in zip(*frames))
    _, bins = np.unique(np.floor(uv), axis=0, return_inverse=True)
    ids = relief._first(bins.ravel(), -stamp, z)
    uv, z, stamp = uv[ids], z[ids], stamp[ids]
    p = Returns(np.empty((len(z), 3)), uv, (uv-center)/half, z, cam.stamp_ns-stamp, ids)
    now = stamp == view.scans[-1].stamp_ns
    core, box = p.inside(.55), p.inside()
    out = Counter()
    n = int((box & now).sum())
    out["rays_0" if not n else "rays_1_2" if n < 3 else "rays_3_9" if n < 10 else
        "rays_10_49" if n < 50 else "rays_50_plus"] += 1
    out["fresh"] += int(cam.stamp_ns-view.scans[-1].stamp_ns <= FRESH_NS)
    out["history_adds_20pct"] += int(box.sum() >= max(n*1.2, n+2))
    out["core_3"] += int((core & now).sum() >= 3)
    out["two_dimensional"] += int(n >= 3 and min(np.ptp(p.xy[box & now], axis=0)) > .12)
    planes = foreground._planes(p.take(~box & now))
    same = np.any(abs(foreground._design(p) @ planes.T - 1.) <= .018 + .07/z[:, None], axis=1)
    out["non_plane_3"] += int((box & now & ~same).sum() >= 3)
    out["core_remaining_3"] += int((core & now & ~same).sum() >= 3)
    out["core_plane_dominant"] += int((core & now & same).sum() >= max(3, .65*(core & now).sum()))
    outside = np.any((uv < 0.) | (uv >= [cam.width, cam.height]), axis=1)
    out["off_image_support"] += int((outside & now).sum() >= 3)
    source = core & now & ~same
    if source.sum() < 3:
        source = box & now & ~same
    if source.sum() >= 3:
        target = np.median(z[source])
        threshold = .08+.045*target
        far = (z > target+threshold) & now
        near = (z < target-threshold) & now
        out["outside_backing"] += int((far & ~box).sum() >= 3)
        out["inside_backing"] += int((far & box).sum() >= 3)
        out["depth_competition"] += int((near & core).sum() >= max(3, .20*(core & now).sum()))
        out["dominant_band"] += int((abs(z[source]-target) <= threshold).mean() >= .60)
        out["broad_relief"] += int(np.ptp(np.percentile(z[source], [20., 80.])) > 2*threshold)
        rel = (uv[source]-cam.K[:2, 2])/cam.K.diagonal()[:2]
        out["within_three"] += int(np.median(z[source]*np.sqrt(1.+np.sum(rel**2, axis=1))) <= 3.)
    return out


def _candidate(folder, f9, lateral, view):
    """Temporary in-memory analysis. No raw candidates or coordinates are exported."""
    import cv2
    from navigation_core.outdoor.contracts import Estimate
    from navigation_core.outdoor.frustum import supplement
    from .sensors import stereo_observations

    cv2.setNumThreads(1)
    raw = json.loads((f9/(folder.name+".json")).read_bytes())
    row, = (r for r in raw["estimates"] if r["mode"] == "F9")
    if row["stamp_ns"] != view.camera.stamp_ns or tuple(row["box"]) != view.box:
        raise ValueError("unpaired F9")
    baseline = Estimate(**{key: row[key] for key in Estimate.__annotations__})
    image = cv2.imdecode(np.frombuffer((folder/"image.png").read_bytes(), np.uint8), cv2.IMREAD_COLOR)
    sides, _ = stereo_observations(folder, view.camera, lateral)
    proof = {}
    supplement(baseline, view, image, sides, evidence=proof)
    result = Counter({"decision_"+proof["decision"]: 1})
    if proof.get("components"):
        largest = max(proof["components"], key=lambda d: d["current"])
        result["largest_"+largest["reason"]] += 1
        result["largest_7plus_cells"] += int(largest.get("cells", 0) >= 7)
        result["largest_2plus_edges"] += int(largest.get("boundary_hits", 0) >= 2)
        result["largest_2plus_color"] += int(largest.get("color_hits", 0) >= 2)
        result["largest_dual"] += int(largest.get("bilateral", False))
    return result


def profile(sensor, predictions, *, expected=None, f9=None, lateral=None):
    if sensor.name != "sensor":
        raise ValueError("use the primary sensor root")
    if (f9 is not None) != (lateral is not None):
        raise ValueError("supply both F9 predictions and lateral sensor root")
    folders = sorted(path.parent for path in sensor.glob("*/sensor.json"))
    if not folders:
        raise ValueError("empty sensor root")
    result = defaultdict(Counter)
    for folder in folders:
        raw = json.loads((predictions/(folder.name+".json")).read_bytes())
        row, = (r for r in raw["estimates"] if r["mode"] == "F4")
        if row["box"] is None or row["surface_enu"] is not None:
            continue
        box = json.loads((folder/"consensus.json").read_bytes())["box"]
        cam, scans = read_observation(folder)
        if row["box"] != box or row["stamp_ns"] != cam.stamp_ns:
            raise ValueError("unpaired sensor stream")
        view = view_for(cam, scans, box)
        extent = 2.*box_pixels(view)[1]
        group = ("small" if min(extent) < 32. else "broad" if max(extent) >= 250. else "regular")
        counts = _counts(view) if f9 is None else _candidate(folder, f9, lateral, view)
        counts.update(cases=1, clipped=int(min(box[0], box[1], 1000.-box[2], 1000.-box[3]) <= 8))
        result[group].update(counts)
        result["all"].update(counts)
    if expected is not None and result["all"]["cases"] != expected:
        raise ValueError("unexpected abstention count")
    return dict(result)


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("sensor", type=Path)
    cli.add_argument("predictions", type=Path)
    cli.add_argument("--expected", type=int)
    cli.add_argument("--f9", type=Path)
    cli.add_argument("--lateral", type=Path)
    print(json.dumps(profile(**vars(cli.parse_args())), sort_keys=True))
