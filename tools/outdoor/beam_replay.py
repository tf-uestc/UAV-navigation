"""Read-only F12L/F12 sensor replay. Emit anonymous totals, never evaluation data."""
import argparse
from collections import Counter
from hashlib import sha256
import json
from pathlib import Path

import cv2
import numpy as np

from navigation_core.outdoor import single
from navigation_core.outdoor.contracts import Estimate, TargetView
from . import consensus, infer, sensors
from .single_replay import _CONTROLS, _encode, _estimate, _need, _physical, _read, _sha, _stable


_MODES = ("F12L", "F12")


def _verify_group(view, row):
    """Rebuild the per-cell choices and the pre-visibility order from original rows."""
    proof = row["laser_proof"]
    cam = view.camera
    scan = view.scans[-1]
    group = proof["faces"][proof["winner"]]
    ids = np.asarray(proof["membership"])
    _need(len(set(ids)) == len(ids) == group["size"] and np.all((ids >= 0) & (ids < len(scan.points_enu))),
          "invalid group membership")
    points = scan.points_enu[ids]
    optical = (scan.points_enu-cam.origin) @ cam.optical_to_enu
    samples = optical[ids]
    z = samples[:, 2]
    pixels = samples[:, :2]/z[:, None]*cam.K.diagonal()[:2]+cam.K[:2, 2]
    _need(np.allclose(pixels, cam.project(points)[0], atol=1.e-9, rtol=0.), "optical projection")
    low, high = np.asarray(view.box).reshape(2, 2)*np.array([cam.width/1000., cam.height/1000.])
    q = (pixels-.5*(low+high))/(.5*(high-low))
    _need(np.all(z > 0.) and np.all((q >= -1.) & (q < 1.)), "outside support")
    # Check first returns for every supporting row, in the measured beam basis.
    vectors = optical.copy()
    vectors -= (scan.origin-cam.origin)@cam.optical_to_enu
    d = np.linalg.norm(vectors, axis=1)
    good = np.flatnonzero((d >= .14999) & (d <= 70.05))
    beam = np.rint(vectors[good]/d[good, None]*2048).astype(np.int64)
    _, index = np.unique(beam, axis=0, return_inverse=True)
    first = {}
    for k, j in zip(index.ravel(), good):
        if k not in first or d[j] < d[first[k]]:
            first[k] = int(j)
    _need(set(map(int, ids)) <= set(first.values()), "non-first supporting return")
    # Python ordering here is intentionally separate from the numpy grouping.
    slant = np.linalg.norm(points-cam.origin, axis=1)
    bins = np.floor((q+1.)*6.).astype(int).clip(0, 11)
    buckets = {}
    for j, (x, y) in enumerate(bins):
        buckets.setdefault(int(12*y+x), []).append(j)
    reps = []
    for cell in sorted(buckets):
        ordered = sorted(buckets[cell], key=lambda k: (slant[k], pixels[k, 1], pixels[k, 0]))
        reps.append(ordered[(len(ordered)-1)//2])
    _need(group["cells"] == sorted(buckets) and group["rows"] == ids[reps].tolist()
          and len(reps) == row["support"], "incorrect cell representatives")
    radii = np.linalg.norm(q[reps], axis=1)
    weights = np.exp(-1.4*radii**2)
    _need(np.array_equal(group["weights"], weights), "incorrect angular weights")
    order = sorted(range(len(reps)), key=lambda k: slant[reps[k]])
    total = np.cumsum(weights[order])
    ref = next(j for j, cum in zip(order, total) if cum >= total[-1]*.5)
    median = float(slant[reps[ref]])
    _need(median == group["median_m"] == proof["median_m"], "incorrect group median")
    delta = abs(slant[reps]-median)/(.10+.09*median)
    eligible = [i for i, k in enumerate(reps) if max(abs(q[k])) <= .88 and delta[i] <= 1.]
    chosen = sorted(eligible, key=lambda i: (delta[i]+.35*radii[i], *pixels[reps[i]]))[:11]
    shortlist = [int(ids[reps[i]]) for i in chosen]
    _need(shortlist == group["shortlist"] == proof["shortlist"], "unfrozen representative order")
    visible = [j for j in shortlist if not single._occluded(view, scan.points_enu[j], {})]
    _need(visible == proof["visible_rows"] and len(visible) >= max(3, .6*len(shortlist))
          and visible[0] == proof["selected_row"], "invalid visibility certificate")
    pts = optical[visible, :2]/optical[visible, 2:]*cam.K.diagonal()[:2]+cam.K[:2, 2]
    _need(cv2.contourArea(cv2.convexHull(pts.astype(np.float32))) >= 1.
          and min(np.ptp(pts/(.5*(high-low)), axis=0)) >= .065, "thin visible support")


def _verify_native(folder, row, cam, scans):
    _need(row["mode"] == "F12" and row["bare_estimate"]["surface_enu"] is None, "unexpected depth")
    proof = row["near_proof"]
    stamp = _read(folder/"sensor.json")["depth_ns"]
    native = sensors.near_view(cam, row["box"], sensors.native_depth(folder), stamp)
    _need(stamp == proof["depth_ns"] and abs(stamp-cam.stamp_ns) <= 20_000_000, "native time")
    u, v = proof["native_pixel"]
    _need(all(type(x) is int and 0 <= x < 256 for x in (u, v)), "pixel index")
    slant = float(native.depth_m[v, u])
    _need(.30 <= slant <= 3. and slant == proof["slant_m"], "invalid near range")
    point = native.camera.origin+native.camera.rays([u, v])*slant
    _need(np.array_equal(point, row["surface_enu"]) and np.array_equal(point, proof["endpoint_enu"]),
          "not an original native measurement")
    _need(not single._occluded(TargetView(cam, row["box"], scans), point, {}), "covered native pixel")


def _station(folder, rows, counts, *, sealed=False):
    laser, full = rows
    cam, scans = sensors.read_observation(folder)
    if sealed:
        meta = _read(folder/"sensor.json")
        times, points = meta["scans_ns"], meta["point_counts"]
        _need(len(scans) == len(times) == len(points) <= 5 and
              all(type(n) is int and n == len(scan.points_enu) > 0 and type(t) is int
                  and t == scan.stamp_ns and 0 <= cam.stamp_ns-t <= 1_000_000_000
                  for scan, t, n in zip(scans, times, points)), "sealed sweep inventory")
        counts["sweeps"] += len(scans)
        counts["no_scans"] += int(not scans)
    else:
        _need(len(scans) == 5, "expected five physical scans")
    _need(_encode(_estimate(laser)) == _encode(full["bare_estimate"])
          and _encode(laser["laser_proof"]) == _encode(full["laser_proof"]), "different laser passes")
    if laser["surface_enu"] is not None:
        _need(_estimate(laser) == _estimate(full), "overwrote laser")
        _verify_group(TargetView(cam, laser["box"], scans), laser)
        counts["same_face_reselected"] += int(laser["laser_proof"]["selected_rank"] > 0)
    checks = full["controls"]
    _need(set(checks) == set(_CONTROLS), "negative control schema")
    for i, name in enumerate(_CONTROLS):
        expected = _estimate(laser) if i < 5 else _estimate(full)
        if i <= 5 or laser["surface_enu"] is not None:
            _need(_encode(checks[name]["estimate"]) == _encode(expected), "negative control mismatch")
        counts["changed_"+name] += int(checks[name]["changed_vs_actual"])
    for row in rows:
        counts[row["mode"]+"_hits"] += int(row["surface_enu"] is not None)
        if row["source"] == "near_depth":
            _verify_native(folder, row, cam, scans)
        else:
            _physical(folder, cam, scans, row)
    counts["boxes"] += int(laser["box"] is not None)
    counts["stations"] += 1


def sensor_manifest(folders):
    """F11-compatible sensor-only seal, independent of method input selection."""
    stream = sha256()
    for folder in folders:
        for name in ("depth.npz", "image.png", "lidar.npz", "rgb.jpg", "sensor.json"):
            path = folder/name
            _need(path.is_file() and not path.is_symlink() and not folder.is_symlink(), "sensor path")
            stream.update(f"{_sha(path.read_bytes())}  sensor/{folder.name}/{name}\n".encode())
    return stream.hexdigest()


def verify(sensor, predictions, q2_sha, *, count=228, sensor_sha=None, sweeps=None):
    settings = _read(predictions/"settings.json")
    expected = dict(modes=list(_MODES), base=None, negative=True, receipt="consensus.json")
    _need(_encode(settings) == _encode(expected), "unexpected F12 settings")
    folders = sorted(path.parent for path in sensor.glob("*/sensor.json"))
    actual = sorted(p.name for p in predictions.glob("*.json") if p.name != "settings.json")
    _need(type(count) is int and len(folders) == count > 0 and sorted(p.name+".json" for p in folders) == actual,
          "incomplete F12 run")
    sealed = sensor_sha is not None
    _need(sealed == (sweeps is not None), "pin sensor SHA and total sweeps together")
    if sealed:
        _need(type(sweeps) is int and 0 <= sweeps <= 5*count and sensor_manifest(folders) == sensor_sha,
              "sensor manifest mismatch")
    listing = "".join(_sha((folder/"consensus.json").read_bytes())+"  sensor/"+folder.name+
                      "/consensus.json\n" for folder in folders)
    _need(_sha(listing.encode()) == q2_sha, "Q2 manifest mismatch")
    stream, consumed = sha256(), sha256()
    counts, laser, near, components = Counter(), Counter(), Counter(), Counter()
    for folder in folders:
        receipt = folder/"consensus.json"
        _need(_encode(_read(receipt)) == _encode(consensus.aggregate(folder)), "Q2 replay")
        doc = _read(predictions/(folder.name+".json"))
        _need(set(doc) == {"identity", "estimates"}
              and doc["identity"] == _sha((folder/"sensor.json").read_bytes()+receipt.read_bytes()),
              "input identity")
        rows = doc["estimates"]
        _need([r["mode"] for r in rows] == list(_MODES), "unexpected methods")
        observed = _encode([_stable(r) for r in rows])
        rerun = infer.infer(folder, **settings)
        _need(observed == _encode([_stable(r) for r in rerun]), "F12 replay mismatch")
        _station(folder, rows, counts, sealed=sealed)
        bare, full = rows
        detail = bare["laser_proof"]
        laser[detail["decision"]] += 1
        near[full["near_proof"].get("near", "no_box")] += 1
        for face in detail.get("faces", []):
            components[face["decision"]] += 1
        consumed.update(_encode(full["single_inputs"])+b"\n")
        stream.update(observed+b"\n")
    if sealed:
        _need(counts["sweeps"] == sweeps and sensor_manifest(folders) == sensor_sha,
              "wrong sweep total or changed sensor archive")
    return dict(counts=dict(counts), laser=dict(laser), near=dict(near), components=dict(components),
                q2_sha=q2_sha, consumed_sha=consumed.hexdigest(), predictions_sha=stream.hexdigest(),
                **({"sensor_sha": sensor_sha} if sealed else {}))


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("sensor", type=Path)
    parser.add_argument("predictions", type=Path)
    parser.add_argument("--q2-sha", required=True)
    parser.add_argument("--count", type=int, default=228)
    parser.add_argument("--sensor-sha")
    parser.add_argument("--sweeps", type=int)
    print(json.dumps(verify(**vars(parser.parse_args())), sort_keys=True, allow_nan=False))
