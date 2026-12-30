"""F13 sensor-only replay and optional F4A augmentation of one frozen prediction stream."""
import argparse
from collections import Counter
from hashlib import sha256
import json
import math
from pathlib import Path

import cv2
import numpy as np

from navigation_core.outdoor import single
from navigation_core.outdoor.contracts import Estimate, TargetView
from navigation_core.storage import write_json
from . import consensus, infer, sensors
from .beam_replay import sensor_manifest
from .single_replay import _CONTROLS, _encode, _estimate, _need, _physical, _read, _sha, _stable


_MODES = ("F13L", "F13")
_F4_STREAM = "533d79cfe85f930e6d4b6d34bd8bfa70a7a0ead2b7abdae7bf72172e606daf46"
_SIDE_STREAM = "cbec390a98b83904578dc2dae2cf63ed504a7c456ae5bdf52312e44bfc750a91"
_COMMON = ("id", "receipt", "box", "detector", "camera", "digest", "ledger_id", "model_s",
           "model_cny", "nscans", "stamp_ns", "age_ms", "eye")


def _verify_laser(view, row):
    """Rebuild support, medoid and visibility order from actual current raw rows."""
    proof = row["laser_proof"]
    cam, scan = view.camera, view.scans[-1]
    optical = (scan.points_enu-cam.origin) @ cam.optical_to_enu
    beam = optical-(scan.origin-cam.origin) @ cam.optical_to_enu
    length = np.linalg.norm(beam, axis=1)
    valid = np.flatnonzero((length >= .14999) & (length <= 70.05))
    bins = np.rint(2048*beam[valid]/length[valid, None]).astype(int)
    closest = {}
    for j, key in zip(valid, map(tuple, bins)):
        if key not in closest or length[j] < length[closest[key]]:
            closest[key] = int(j)
    first = set(closest.values())
    members = proof["members"]
    _need(set(members) <= first and len(set(members)) == len(members), "non-first support")
    ids = np.asarray(members)
    peak = proof["peaks"][0]
    z = optical[:, 2]
    _need((z[ids] > 0.).all(), "behind camera")
    with np.errstate(divide="ignore", invalid="ignore"):
        uv = optical[:, :2]/z[:, None]*cam.K.diagonal()[:2]+cam.K[:2, 2]
    lo, hi = np.asarray(row["box"]).reshape(2, 2)*[cam.width/1000., cam.height/1000.]
    q = (uv-.5*(lo+hi))/(.5*(hi-lo))
    _need(np.all((q[ids] >= -1.) & (q[ids] < 1.)), "outside support")
    delta = abs(np.log1p(z[ids]/3.)-peak["x"])
    _need(delta.max() <= .04, "wide-kernel only")
    buckets = {}
    for i, (x, y) in enumerate(np.floor((q[ids]+1.)*4.).astype(int)):
        buckets.setdefault(int(x+65536*y), []).append(i)
    picks = [min(buckets[cell], key=lambda i: (delta[i], np.linalg.norm(q[ids[i]]), *uv[ids[i]]))
             for cell in sorted(buckets)]
    reps = ids[picks]
    _need(peak["cells"] == sorted(buckets) and peak["rows"] == reps.tolist()
          and row["support"] == len(reps) >= 3, "non-independent support")
    edges = proof["edges"]
    _need(len({a for a, b in edges}) == len({b for a, b in edges}) == len(edges) >= 2
          and len(set(proof["sectors"])) >= 2, "repeated rim")
    context = uv[[k for k in first if z[k] > .01]]
    for a, b in edges:
        d = float(np.linalg.norm(uv[a]-uv[b]))
        _need(a in members and b in first and length[b] > 1.03*length[a]+.055
              and z[b] > (1.04+1.5*d/min(cam.K[0, 0], cam.K[1, 1]))*z[a]+.055, "false rim")
        product = np.sum((context-uv[a])*(context-uv[b]), axis=1)
        _need(not (product < -1.e-6*max(1., d*d)).any(), "jump over an actual neighbour")
    weights = np.exp(-.8*np.sum(q[reps]**2, axis=1))
    slant = np.linalg.norm(scan.points_enu[reps]-cam.origin, axis=1)
    order = sorted(range(len(reps)), key=lambda j: slant[j])
    total = np.cumsum(weights[order])
    median = slant[next(j for j, w in zip(order, total) if w >= total[-1]*.5)]
    _need(float(median) == proof["median_m"], "invalid median")
    cost = abs(slant-median)/(.07+.04*median)+.28*np.linalg.norm(q[reps], axis=1)
    eligible = [j for j in range(len(reps)) if max(abs(q[reps[j]])) <= .9]
    shortlist = [int(reps[j]) for j in sorted(eligible, key=lambda j: cost[j])[:7]]
    _need(shortlist == proof["shortlist"], "changed shortlist")
    seen = [j for j in shortlist if not single._occluded(view, scan.points_enu[j], {})]
    _need(len(seen) >= max(3, .6*len(shortlist)) and seen == proof["visible_rows"]
          and seen[0] == proof["selected_row"]
          and cv2.contourArea(cv2.convexHull(uv[seen].astype(np.float32))) >= 1.
          and min(np.ptp(q[seen], axis=0)) >= .06, "invalid visibility")


def _verify_native(folder, row, cam, scans):
    proof = row["near_proof"]
    stamp = _read(folder/"sensor.json")["depth_ns"]
    native = sensors.near_view(cam, row["box"], sensors.native_depth(folder), stamp)
    _need(stamp == proof["depth_ns"] and abs(stamp-cam.stamp_ns) <= 20_000_000, "native clock")
    u, v = proof["native_pixel"]
    _need(all(type(c) is int and 0 <= c < 256 for c in (u, v)), "native pixel")
    s = float(native.depth_m[v, u])
    _need(.3 <= s <= 3. and s == proof["slant_m"], "not an original native range")
    point = native.camera.origin+native.camera.rays([u, v])*s
    _need(np.array_equal(point, row["surface_enu"]) and np.array_equal(point, proof["endpoint_enu"])
          and math.dist(point, cam.origin) == row["range_m"], "invalid native point")
    view = TargetView(cam, row["box"], scans)
    _need(not single._occluded(view, point, {}), "covered native endpoint")
    accepted = [b for b in proof["banks"] if b["accepted"]]
    _need(len({(b["axis"], b["sign"]) for b in accepted}) >= 3, "insufficient native banks")
    prior = set()
    for bank in accepted:
        direction = bank["sign"]*(1 if bank["axis"] else 256)
        independent = set()
        for a, b, c in bank["pixels"]:
            _need(a+direction == b and b+direction == c and not prior.intersection((a, b, c)),
                  "reused bank support")
            prior.update((a, b, c))
            uv = np.array([[i % 256, i//256] for i in (a, b, c)])
            independent.add(int(uv[0, bank["axis"]]))
            sample = native.depth_m.flat[[a, b, c]].astype(float)
            _need(((sample >= .3) & (sample <= 3.)).all(), "out-of-range bank")
            z = sample*(native.camera.rays(uv) @ native.camera.optical_to_enu[:, 2])
            _need(min(z[1:]) > 1.035*z[0]+.075, "unmeasured rear bank")
        _need(len(independent) >= 3, "one scanline")


def _station(folder, rows, counts, sealed):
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
    _need(_encode(_estimate(laser)) == _encode(full["bare_estimate"]) and
          _encode(laser["laser_proof"]) == _encode(full["laser_proof"]), "different laser passes")
    _need("depth.npz" not in laser["single_inputs"], "unexpected depth")
    if laser["surface_enu"] is not None:
        _need(_encode(_estimate(laser)) == _encode(_estimate(full)) and
              "depth.npz" not in full["single_inputs"], "overwrote laser")
        _verify_laser(TargetView(cam, laser["box"], scans), laser)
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
            _need(row["mode"] == "F13" and laser["surface_enu"] is None, "unexpected near")
            _verify_native(folder, row, cam, scans)
        else:
            _physical(folder, cam, scans, row)
    counts["boxes"] += int(laser["box"] is not None)
    counts["stations"] += 1


def _merge(base, backup, full, pins, counts):
    """No scores enter this operation. Keep the original F4 abstention if neither returns."""
    for row in (base, backup):
        _need(_encode([row[k] for k in _COMMON]) == _encode([full[k] for k in _COMMON]),
              "unpaired F4 receipt")
        _need(all(type(row[k]) in (int, float) and math.isfinite(row[k]) and row[k] >= 0.
                  for k in ("ms", "load_ms")), "F4 timing")
        value = Estimate(**_estimate(row))
        if value.surface_enu is not None:
            _need(row["box"] is not None and math.isclose(math.dist(row["eye"], value.surface_enu),
                                                           row["range_m"], abs_tol=1.e-7), "F4 range")
        else:
            _need(row["range_m"] is None, "F4 abstention range")
    _need(base["mode"] == "F4" and backup["mode"] == "F4N" and
          _encode(base["side_inputs"]) == _encode(backup["side_inputs"]), "F4 stream methods")
    _need(len(base["side_inputs"]) == 2, "missing F4 exposure")
    if base["box"] is not None:
        _need(_encode(backup["base_estimate"]) == _encode(_estimate(base)) and
              set(backup["controls"]) == set(_CONTROLS[:5]), "unpaired F4N controls")
        _need(all(v["valid"] == (base["surface_enu"] is not None)
                  for v in backup["controls"].values()), "F4N negative controls")
    attempted = base["surface_enu"] is None and base["box"] is not None
    take = attempted and full["surface_enu"] is not None
    actual = full if take else base
    extra_ms = full["ms"] if attempted else 0.
    counts["F4_hits"] += int(base["surface_enu"] is not None)
    counts["F4A_hits"] += int(actual["surface_enu"] is not None)
    counts["F4A_attempts"] += int(attempted)
    counts["common_returns"] += int(base["surface_enu"] is not None and full["surface_enu"] is not None)
    if take:
        counts["added_"+actual["source"]] += 1
    controls = {}
    for name, rec in full["controls"].items():
        use = attempted and rec["estimate"]["surface_enu"] is not None
        result = rec["estimate"] if use else _estimate(base)
        controls[name] = dict(estimate=result, r=rec["r"] if use else base["range_m"],
                              changed_vs_base=use, changed_vs_actual=_encode(result) != _encode(_estimate(actual)),
                              modality=rec["modality"] if use else "F4",
                              native_pixel=rec["native_pixel"] if use else None,
                              selected_row=rec["selected_row"] if use else None)
    out = dict(base, mode="F4A", base="F4", base_estimate=_estimate(base),
               single_estimate=_estimate(full), single_inputs=full["single_inputs"],
               f4n_controls=backup.get("controls"), f4_ms=base["ms"], additional_ms=extra_ms,
               ms=base["ms"]+extra_ms, controls=controls, pins=pins,
               attempted=attempted, selected="F13" if take else "F4")
    out.update(_estimate(actual), range_m=actual["range_m"])
    if attempted:
        out.update(depth_error=full["depth_error"], laser_proof=full["laser_proof"],
                   near_proof=full["near_proof"])
    return out


def _inventory(path):
    return sorted(p.name for p in path.glob("*.json") if p.name != "settings.json")


def _publish(out, docs, settings):
    # Validate every prior file before writing anything. An interrupted run
    # may resume under exactly the same frozen settings and input streams.
    out.mkdir(parents=True, exist_ok=True)
    _need(not out.is_symlink() and all(p.name in docs or p.name == "settings.json" for p in out.iterdir()),
          "unexpected F4A artifact")
    files = dict(docs, **{"settings.json": settings})
    for name, doc in files.items():
        path = out/name
        _need(not path.is_symlink() and not path.with_suffix(".tmp").is_symlink(), "F4A link")
        if path.exists():
            _need(_encode(_read(path)) == _encode(doc), "inconsistent F4A output")
    for name, doc in files.items():
        path = out/name
        if not path.exists():
            write_json(path, doc)


def verify(sensor, predictions, q2_sha, *, count=228, sensor_sha=None, sweeps=None,
           f4=None, f4_sha=None, out=None):
    """Recalculate single-station results before reading the optional, independently frozen F4 bytes."""
    expected = dict(modes=list(_MODES), base=None, negative=True, receipt="consensus.json")
    _need(_encode(_read(predictions/"settings.json")) == _encode(expected), "unexpected F13 settings")
    folders = sorted(path.parent for path in sensor.glob("*/sensor.json"))
    names = [p.name+".json" for p in folders]
    _need(type(count) is int and len(folders) == count > 0 and _inventory(predictions) == sorted(names),
          "incomplete F13 run")
    sealed = sensor_sha is not None
    _need(sealed == (sweeps is not None), "pin sensor SHA and total sweeps together")
    if sealed:
        _need(type(sweeps) is int and 0 <= sweeps <= 5*count and sensor_manifest(folders) == sensor_sha,
              "sensor manifest mismatch")
    listing = "".join(_sha((folder/"consensus.json").read_bytes())+"  sensor/"+folder.name+
                      "/consensus.json\n" for folder in folders)
    _need(_sha(listing.encode()) == q2_sha, "Q2 manifest mismatch")
    augment = f4 is not None
    _need(augment == (f4_sha is not None) == (out is not None), "provide F4 root, frozen SHA and output")
    if augment:
        _need(f4_sha == _F4_STREAM, "not the pre-registered F4 SHA")
        for root in (sensor, predictions, f4):
            _need(out.resolve() != root.resolve() and root.resolve() not in out.resolve().parents,
                  "separate F4A destination required")
    stream, consumed, raw = sha256(), sha256(), sha256()
    counts, laser, near = Counter(), Counter(), Counter()
    records = []
    for folder, name in zip(folders, names):
        receipt = folder/"consensus.json"
        _need(_encode(_read(receipt)) == _encode(consensus.aggregate(folder)), "Q2 replay")
        data = (predictions/name).read_bytes()
        doc = _read(predictions/name)
        _need((predictions/name).read_bytes() == data and set(doc) == {"identity", "estimates"}
              and doc["identity"] == _sha((folder/"sensor.json").read_bytes()+receipt.read_bytes()),
              "input identity")
        rows = doc["estimates"]
        _need([r["mode"] for r in rows] == list(_MODES), "unexpected methods")
        observed = _encode([_stable(r) for r in rows])
        rerun = infer.infer(folder, **expected)
        _need(observed == _encode([_stable(r) for r in rerun]), "F13 replay mismatch")
        _station(folder, rows, counts, sealed)
        bare, full = rows
        laser[bare["laser_proof"]["decision"]] += 1
        near[full["near_proof"].get("near", "no_box")] += 1
        stream.update(observed+b"\n")
        consumed.update(_encode(full["single_inputs"])+b"\n")
        raw.update(data)
        if augment:
            records.append((doc["identity"], full, _sha(data)))
    if sealed:
        _need(counts["sweeps"] == sweeps and sensor_manifest(folders) == sensor_sha,
              "wrong sweep total or changed sensor archive")
    f4a = {}
    if augment:
        frozen = dict(modes=["F4", "F4N"], base=None, negative=True, receipt="consensus.json",
                      secondary_sha=_SIDE_STREAM, secondary_count=2*count)
        _need(_inventory(f4) == sorted(names) and _encode(_read(f4/"settings.json")) == _encode(frozen),
              "incomplete or changed F4 run")
        total, docs = sha256(), {}
        for name, (identity, full, digest) in zip(names, records):
            data = (f4/name).read_bytes()
            total.update(data)
            doc = _read(f4/name)
            _need(data == (f4/name).read_bytes() and doc["identity"] == identity and
                  len(doc["estimates"]) == 2, "different F4 identity")
            pins = {"F4": _sha(data), "F13": digest}
            row = _merge(*doc["estimates"], full, pins, counts)
            docs[name] = dict(identity=identity, estimates=[row])
        _need(total.hexdigest() == f4_sha, "F4 byte stream mismatch")
        settings = dict(frozen, modes=["F4A"], base="F4", f4_sha=f4_sha,
                        single_sha=raw.hexdigest(), q2_sha=q2_sha)
        _publish(out, docs, settings)
        f4a = dict(f4_sha=f4_sha, augmented_sha=_sha(b"".join((out/name).read_bytes() for name in names)))
    return dict(counts=dict(counts), laser=dict(laser), near=dict(near), q2_sha=q2_sha,
                consumed_sha=consumed.hexdigest(), predictions_sha=stream.hexdigest(),
                raw_sha=raw.hexdigest(), **f4a, **({"sensor_sha": sensor_sha} if sealed else {}))


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("sensor", type=Path)
    parser.add_argument("predictions", type=Path)
    parser.add_argument("--q2-sha", required=True)
    parser.add_argument("--count", type=int, default=228)
    parser.add_argument("--sensor-sha")
    parser.add_argument("--sweeps", type=int)
    parser.add_argument("--f4", type=Path)
    parser.add_argument("--f4-sha")
    parser.add_argument("--out", type=Path)
    print(json.dumps(verify(**vars(parser.parse_args())), sort_keys=True, allow_nan=False))
