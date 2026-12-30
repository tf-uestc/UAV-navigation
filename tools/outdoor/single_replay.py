"""Recalculate single-station results from frozen central sensor packets only."""
import argparse
from collections import Counter
from dataclasses import asdict
from hashlib import sha256
import json
import math
from pathlib import Path

import numpy as np

from navigation_core.outdoor.contracts import Estimate
from . import consensus, infer, sensors


_MODES = ("F1", "F11L", "F11")
_TIMES = ("ms", "load_ms", "laser_ms", "additional_ms")
_CONTROLS = ("none", "far_false", "nan", "near_false", "jitter", "keep_near", "shift_local",
             "shift_all", "mirror_x", "mirror_y", "move_8px")


def _need(ok, why):
    if not ok:
        raise ValueError(why)


def _encode(value):
    return json.dumps(value, sort_keys=True, separators=(",", ":"), allow_nan=False).encode()


def _sha(raw):
    return sha256(raw).hexdigest()


def _read(path):
    def unique(pairs):
        fields = dict(pairs)
        _need(len(fields) == len(pairs), "duplicate field")
        return fields
    return json.loads(path.read_bytes(), object_pairs_hook=unique)


def _stable(row):
    fields = _TIMES[:2] if row["mode"] == "F1" else _TIMES
    _need(all(type(row[t]) in (float, int) and math.isfinite(row[t]) and row[t] >= 0.
              for t in fields), "invalid timing")
    if row["mode"] != "F1":
        _need(abs(row["ms"]-row["laser_ms"]-row["additional_ms"]) <= 1.e-9, "time split")
    return {k: v for k, v in row.items() if k not in fields}


def _estimate(row):
    return {key: row[key] for key in Estimate.__annotations__}


def _physical(folder, cam, scans, row):
    """Check the returned row/pixel independently of the estimators."""
    value = Estimate(**_estimate(row))
    bare = Estimate(**row["bare_estimate"])
    _need(value.range_m(cam) == row["range_m"], "incorrect slant")
    if bare.surface_enu is not None:
        _need(value == bare, "overwrote single laser")
    rec = row["laser_proof"] if bare == value else row["near_proof"]
    if value.surface_enu is None:
        return rec.get("modality", "abstain")
    point = np.asarray(value.surface_enu)
    uv, z = cam.project(point)
    lo, hi = np.array(row["box"]).reshape(2, 2)*[cam.width/1000., cam.height/1000.]
    _need(z > 0. and np.all((uv >= lo) & (uv < hi)), "endpoint outside detection")
    _need(np.array_equal(point, rec["endpoint_enu"]), "endpoint proof")
    if value.source == "lidar":
        scan = scans[-1]
        j = rec["selected_row"]
        _need(type(j) is int and 0 <= j < len(scan.points_enu) and
              np.array_equal(point, scan.points_enu[j]), "selected row")
        _need(0 <= cam.stamp_ns-scan.stamp_ns <= 200_000_000 and
              rec["scan_ns"] == scan.stamp_ns, "scan clock")
        vec = (scan.points_enu-cam.origin) @ cam.optical_to_enu
        vec -= (scan.origin-cam.origin) @ cam.optical_to_enu
        d = np.linalg.norm(vec, axis=1)
        _need(.14999 <= d[j] <= 70.05, "laser range")
        key = np.rint(2048.*vec/np.maximum(d[:, None], 1.e-9))
        same = np.all(key == key[j], axis=1)
        _need(not np.any(same & (d >= .14999) & (d < d[j])), "not a first return")
        origin = scan.origin
    else:
        _need(value.source == "near_depth" and row["mode"] == "F11", "unexpected measurement source")
        meta = _read(folder/"sensor.json")
        ts = meta["depth_ns"]
        _need(abs(ts-cam.stamp_ns) <= 20_000_000 and ts == rec["depth_ns"], "native clock")
        packet = sensors.near_view(cam, row["box"], sensors.native_depth(folder), ts)
        u, v = rec["native_pixel"]
        _need(all(type(k) is int and 0 <= k < 256 for k in (u, v)), "native pixel")
        slant = float(packet.depth_m[v, u])
        _need(.30 <= slant <= 3. and rec["slant_m"] == slant, "native slant")
        origin = packet.camera.origin
        _need(np.array_equal(point, origin+packet.camera.rays([u, v])*slant),
              "not the original native sample")
    direction = (point-origin)/np.linalg.norm(point-origin)
    _need(np.allclose(direction, rec["direction_enu"], rtol=0., atol=1.e-12), "wrong origin")
    return rec["modality"]


def _paired(folder, rows, totals, *, sealed=False):
    first, laser, full = rows
    cam, scans = sensors.read_observation(folder)
    if sealed:
        meta = _read(folder/"sensor.json")
        counts = meta["point_counts"]
        _need(len(scans) == len(counts) <= 5 and
              all(type(n) is int and n == len(s.points_enu) > 0 and
                  type(t) is int and t == s.stamp_ns and 0 <= cam.stamp_ns-t <= 1_000_000_000
                  for n, t, s in zip(counts, meta["scans_ns"], scans)), "sealed sweep inventory")
        totals["sweeps"] += len(scans)
        totals["no_scans"] += int(not scans)
    else:
        _need(len(scans) == 5, "requires five original sweeps")
    _need(_encode(_estimate(laser)) == _encode(full["bare_estimate"]) and
          _encode(laser["laser_proof"]) == _encode(full["laser_proof"]), "different laser passes")
    if first["box"] is not None:
        _need(_encode(_estimate(first)) == _encode(laser["laser_proof"]["f1"]), "different F1")
    if first["surface_enu"] is not None:
        if _estimate(first) == _estimate(laser):
            totals["F1_kept"] += 1
        else:
            totals["F1_not_kept"] += 1
    checks = full["controls"]
    _need(set(checks) == set(_CONTROLS), "control set")
    for k, name in enumerate(_CONTROLS):
        expected = _estimate(laser) if k < 5 else _estimate(full)
        if k <= 5 or laser["surface_enu"] is not None:
            _need(_encode(checks[name]["estimate"]) == _encode(expected), "negative control")
        if checks[name]["changed_vs_actual"]:
            totals["changed_"+name] += 1
    for row in rows:
        mode = row["mode"]
        totals[mode+"_hits"] += int(row["surface_enu"] is not None)
        if mode != "F1":
            modality = _physical(folder, cam, scans, row)
            totals[mode+"_"+modality] += 1
    totals["boxes"] += int(first["box"] is not None)
    totals["stations"] += 1


def sensor_manifest(folders):
    """Sorted sensor-only digests. Pin after blind capture validation and before inference."""
    stream = sha256()
    for folder in folders:
        for name in ("depth.npz", "image.png", "lidar.npz", "rgb.jpg", "sensor.json"):
            path = folder/name
            _need(path.is_file() and not path.is_symlink() and not folder.is_symlink(), "sensor path")
            stream.update(f"{_sha(path.read_bytes())}  sensor/{folder.name}/{name}\n".encode())
    return stream.hexdigest()


def verify(sensor: Path, predictions: Path, q2_sha: str, *, count=228, sensor_sha=None, sweeps=None):
    """Read-only. The caller pins Q2 before the run. No score files or other camera paths."""
    settings = _read(predictions/"settings.json")
    expected = dict(modes=list(_MODES), base=None, receipt="consensus.json", negative=True)
    _need(_encode(settings) == _encode(expected), "not frozen F11 settings")
    folders = sorted(p.parent for p in sensor.glob("*/sensor.json"))
    files = sorted(p.name for p in predictions.glob("*.json") if p.name != "settings.json")
    _need(len(folders) == count > 0 and sorted(p.name+".json" for p in folders) == files,
          "incomplete station set")
    sealed = sensor_sha is not None
    _need(sealed == (sweeps is not None), "pin sensor SHA and total sweeps together")
    if sealed:
        _need(type(sweeps) is int and 0 <= sweeps <= 5*count and
              sensor_manifest(folders) == sensor_sha, "sensor manifest mismatch")
    listing = "".join(_sha((d/"consensus.json").read_bytes())+"  sensor/"+d.name+"/consensus.json\n"
                      for d in folders)
    _need(_sha(listing.encode()) == q2_sha, "Q2 manifest mismatch")
    stream, inputs = sha256(), sha256()
    totals, rejected, failed_near, primary = Counter(), Counter(), Counter(), Counter()
    for folder in folders:
        receipt = folder/"consensus.json"
        _need(_encode(_read(receipt)) == _encode(consensus.aggregate(folder)), "Q2 replay")
        doc = _read(predictions/(folder.name+".json"))
        identity = _sha((folder/"sensor.json").read_bytes()+receipt.read_bytes())
        _need(set(doc) == {"identity", "estimates"} and doc["identity"] == identity, "input identity")
        rows = doc["estimates"]
        _need([r["mode"] for r in rows] == list(_MODES), "missing or reordered prediction")
        observed = _encode([_stable(r) for r in rows])
        rerun = infer.infer(folder, **settings)
        _need(observed == _encode([_stable(r) for r in rerun]), "single-station replay mismatch")
        _paired(folder, rows, totals, sealed=sealed)
        _, a, b = rows
        if a["surface_enu"] is None:
            rejected[a["laser_proof"]["decision"]] += 1
        if b["surface_enu"] is None:
            failed_near[b["near_proof"].get("near", "no_box")] += 1
        primary[a["laser_proof"].get("primary", {}).get("decision", "no_box")] += 1
        stream.update(observed+b"\n")
        inputs.update(_encode(b["single_inputs"])+b"\n")
    if sealed:
        _need(totals["sweeps"] == sweeps and sensor_manifest(folders) == sensor_sha,
              "wrong sweep total or changed sensor archive")
    return dict(counts=dict(totals), primary=dict(primary), laser_rejections=dict(rejected),
                near_rejections=dict(failed_near), q2_sha=q2_sha,
                consumed_sha=inputs.hexdigest(), predictions_sha=stream.hexdigest(),
                **({"sensor_sha":sensor_sha} if sealed else {}))


if __name__ == "__main__":
    cli = argparse.ArgumentParser()
    cli.add_argument("sensor", type=Path)
    cli.add_argument("predictions", type=Path)
    cli.add_argument("--q2-sha", required=True)
    cli.add_argument("--count", type=int, default=228)
    cli.add_argument("--sensor-sha")
    cli.add_argument("--sweeps", type=int)
    print(json.dumps(verify(**vars(cli.parse_args())), sort_keys=True, allow_nan=False))
