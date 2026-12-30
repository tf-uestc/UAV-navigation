"""Blind F16-only archive and replay of the sealed D/F4 sensor inventory."""
import argparse
from dataclasses import asdict
import json
import math
from pathlib import Path
from time import perf_counter
from zipfile import BadZipFile
import zlib

import cv2
import numpy as np

from navigation_core.outdoor import near_warp, single
from navigation_core.outdoor.contracts import Estimate
from . import sensors, triview_replay as frozen
from .range_contrast_replay import _plain, _publish, _stream
from .single_replay import _CONTROLS, _encode, _estimate, _need, _read, _sha


def _settings():
    return dict(modes=["F16"], base="F4", negative=True, receipt="consensus.json",
                f4_sha=frozen._F4_STREAM, secondary_sha=frozen._SIDE_STREAM,
                secondary_count=2*frozen._COUNT, sensor_sha=frozen._SENSOR, q2_sha=frozen._Q2,
                count=frozen._COUNT, sweeps=5*frozen._COUNT)


def _depth(folder, view):
    meta = _read(folder/"sensor.json")
    stamp = meta.get("depth_ns")
    if (type(stamp) is not int or not meta["first_ns"] <= stamp <= meta["last_ns"] or
            abs(stamp-view.camera.stamp_ns) > 20_000_000):
        return None, "invalid_depth_clock"
    try:
        data = sensors.native_depth(folder)
        return sensors.near_view(view.camera, view.box, data, stamp), None
    except (BadZipFile, KeyError, EOFError, OSError, ValueError, TypeError, zlib.error) as exc:
        return None, type(exc).__name__


def _mask(d):
    return np.isfinite(d) & (d >= .30) & (d <= 3.)


def _probe(name, view, packet):
    """Make the fixed F9 control family. No raw distant values enter perturbations."""
    if view is None or name == "none":
        return None, 0, 0
    if name in ("far_false", "near_false", "jitter", "nan"):
        raw = np.full((256, 256), {"far_false": 47., "nan": np.nan}.get(name, 1.4), np.float32)
        if name == "jitter":
            raw += np.random.RandomState(0).normal(0., .00025, raw.shape)
        return sensors.near_view(view.camera, view.box, raw, view.camera.stamp_ns), 0, 0
    if packet is None:
        return None, 0, 0
    valid = _mask(packet.depth_m)
    near = np.where(valid, packet.depth_m, np.nan)
    v, u = np.indices((256, 256))
    field = np.where(valid, near, np.where((v+u) % 2, 47., np.nan)).astype(np.float32)
    if name in ("shift_local", "shift_all"):
        change = valid.copy()
        if name == "shift_local":
            a, b = np.asarray(view.box).reshape(2, 2)*.256
            change &= (abs(u-.5*(a[0]+b[0])) < .10*(b[0]-a[0]))
            change &= (abs(v-.5*(a[1]+b[1])) < .10*(b[1]-a[1]))
        field[change] += np.where(field[change] <= 1.65, .50, -.50)
    elif name in ("mirror_x", "mirror_y"):
        field = np.flip(near, axis=1 if name == "mirror_x" else 0)
    elif name == "move_8px":
        field = np.full_like(near, np.nan)
        field[:, 8:] = near[:, :-8]
    elif name != "keep_near":
        raise ValueError("unexpected control")
    after = np.where(_mask(field), field, np.nan)
    count = int(np.count_nonzero(~np.isclose(near, after, rtol=0., atol=0., equal_nan=True)))
    return sensors.near_view(view.camera, view.box, field, packet.camera.stamp_ns), int(valid.sum()), count


def _light(image, xy):
    uv = np.floor(xy).astype(int)
    a, b = (xy-uv).T
    x, y = uv.T
    values = ((1.-a)*(1.-b)*image[y, x]+a*(1.-b)*image[y, x+1]+
              (1.-a)*b*image[y+1, x]+a*b*image[y+1, x+1])
    return values-values.mean()


def _gray(image):
    return cv2.GaussianBlur(cv2.cvtColor(image, cv2.COLOR_BGR2GRAY), (3, 3), .6)


def _windows(view, packet, proof):
    # Rebuild true rays independently from the stored native centres.
    centres = proof["windows"]
    _need(all(type(c) is int and 0 <= c < 65536 for c in centres), "native indices")
    v, u = np.divmod(centres, 256)
    _need(min(u) >= 2 and max(u) < 254 and min(v) >= 2 and max(v) < 254, "partial window")
    ids = np.asarray(centres)[:, None]+np.array([dy*256+dx for dy in range(-2, 3) for dx in range(-2, 3)])
    _need(np.unique(ids).size == ids.size, "shared native sample")
    measured = packet.depth_m.flat[ids].astype(float)
    _need(_mask(measured).all(), "outside native range")
    xy = np.stack([ids % 256, ids//256], axis=-1)
    xyz = packet.camera.origin+packet.camera.rays(xy)*measured[..., None]
    pixel, z = view.camera.project(xyz)
    lo, hi = np.asarray(view.box).reshape(2, 2)*.512
    _need((z > 0.).all() and (pixel >= lo).all() and (pixel < hi).all() and
          np.allclose(pixel, 2.*xy+.5, atol=1.e-4, rtol=0.), "misaligned native windows")
    return pixel, xyz


def _confirmed(gray, bgr, primary, xy, z, side, index):
    used, passed = set(), set()
    image = _gray(bgr)
    for item in side["confirmed"]:
        j = item["index"]
        _need(type(j) is int and 0 <= j < len(xy) and j not in passed, "duplicate side evidence")
        passed.add(j)
        rays = xy[j]
        _need((z[j] > .01).all() and (rays >= 2.).all() and (rays <= 509.).all() and
              np.min((rays[:, 0]-primary[j, :, 0])*(1-2*index)) >= 1.5 and
              np.allclose(rays[12], item["centre"], rtol=0., atol=1.e-7)
              and abs(z[j, 12]-item["z"]) < 1.e-7, "unobserved side projection")
        x, y = np.floor(rays).astype(int).T
        footprint = {int(a+512*b+delta) for a, b in zip(x, y) for delta in (0, 1, 512, 513)}
        _need(not footprint.intersection(used), "reused interpolation samples")
        used.update(footprint)
        a, b = _light(gray, primary[j]), _light(image, rays)
        std = min(float(a.std()), float(b.std()))
        _need(std >= 3.-1.e-7 and abs(std-item["texture"]) <= 1.e-7, "absent texture")
        corr = float(a @ b)/(np.linalg.norm(a)*np.linalg.norm(b))
        _need(corr >= .78-1.e-7 and abs(corr-item["at_zero"]) <= 1.e-7, "original appearance")
        for step in ("forward", "reverse"):
            peak = item[step]
            _need(abs(peak["shift"]) <= .8 and peak["peak"]-item["at_zero"] <= .05
                  and item["at_zero"]-peak["rival"] >= .05, "unverified peak")
        _need(abs(item["forward"]["shift"]+item["reverse"]["shift"]) == item["closure"] <= .65,
              "open cycle")
    return passed


def _missing(packet, camera, xy, z, side):
    hidden = side["occluded_or_outside"]
    if not hidden:
        return set()
    _need(len(set(hidden)) == len(hidden) and all(type(i) is int and 0 <= i < len(xy) for i in hidden),
          "unregistered opposite wing")
    v, u = np.nonzero(_mask(packet.depth_m))
    xyz = (packet.camera.origin+packet.camera.rays(np.column_stack((u, v)))*
           packet.depth_m[v, u].astype(float)[:, None])
    uv, depth = camera.project(xyz)
    visible = np.all((uv >= 0.) & (uv < 511.5), axis=1) & (depth > .01)
    x, y = np.floor(uv[visible]+.5).astype(int).T
    plane = np.full((512, 512), np.inf)
    np.minimum.at(plane, (y, x), depth[visible])
    for i in hidden:
        _need((z[i] > .01).all(), "behind a side camera")
        if np.max(xy[i, :, 0]) < -2. or np.min(xy[i, :, 0]) > 513.:
            continue
        _need(np.all((xy[i] >= 2.) & (xy[i] <= 509.)), "partial edge")
        for (a, b), d in zip(np.floor(xy[i]+.5).astype(int), z[i]):
            _need(plane[b-1:b+2, a-1:a+2].min() < d-.025-.015*d, "unmeasured occlusion")
    return set(hidden)


def _laser(view, packet, evidence):
    record = evidence["laser"]
    if "support" not in record:
        _need(not evidence["strong_laser"], "no laser evidence")
        return
    scan, cam = view.scans[-1], packet.camera
    _need(0 <= cam.stamp_ns-scan.stamp_ns <= 200_000_000 and
          0 <= view.camera.stamp_ns-scan.stamp_ns <= 200_000_000 and
          record["scan_ns"] == scan.stamp_ns and not record["crossings"], "laser time or crossing")
    ray = (scan.points_enu-cam.origin) @ cam.optical_to_enu-(scan.origin-cam.origin) @ cam.optical_to_enu
    r = np.linalg.norm(ray, axis=1)
    good = np.flatnonzero((r >= .14999) & (r <= 70.05))
    keys = np.rint(2048.*ray[good]/r[good, None]).astype(int)
    first = {}
    for row, key in zip(good, map(tuple, keys)):
        if key not in first or r[row] < r[first[key]]:
            first[key] = row
    direct = set(first.values())
    cells, rows = set(), set()
    lo, hi = np.asarray(view.box).reshape(2, 2)*.256
    midpoint, radius = .5*(hi+lo), .5*(hi-lo)
    for x, y, row, u, v in record["support"]:
        _need(row in direct and row not in rows and (x, y) not in cells, "unregistered beam")
        rows.add(row)
        cells.add((x, y))
        uv, z = cam.project(scan.points_enu[row])
        d = float(packet.depth_m[v, u])
        depth = float(cam.rays([u, v]) @ cam.optical_to_enu[:, 2])*d
        _need(np.array_equal(np.floor(uv+.5), [u, v]) and .30 <= d <= 3. and
              abs(z-depth) <= .038+.015*depth+1.e-7 and
              np.array_equal(np.floor(4.*((np.array([u, v])-midpoint)/radius+1.)).clip(0., 7.), [x, y]),
              "beam support pixel")
    if evidence["strong_laser"]:
        _need(len(rows) >= 5 and cv2.contourArea(cv2.convexHull(np.array(sorted(cells), np.float32))) >= 2.,
              "non-independent laser support")


def _physical(view, bgr, others, packet, value, proof):
    """Independently check selected native point, all windows, timings, RGB and beams."""
    _need(value.source == "near_depth" and proof["decision"] == "accepted", "unlisted sensor")
    cam = packet.camera
    _need(proof["depth_ns"] == cam.stamp_ns and abs(cam.stamp_ns-view.camera.stamp_ns) <= 20_000_000,
          "native time")
    u, v = proof["native_pixel"]
    _need(all(type(i) is int and 0 <= i < 256 for i in (u, v)), "native endpoint")
    s = float(packet.depth_m[v, u])
    _need(.30 <= s <= 3. and s == proof["slant_m"], "non-near endpoint")
    ray = cam.rays([u, v])
    point = cam.origin+ray*s
    _need(np.array_equal(cam.origin, proof["origin"]) and np.array_equal(ray, proof["direction"]),
          "wrong measured ray")
    _need(np.array_equal(point, proof["endpoint"]) and np.array_equal(point, value.surface_enu)
          and not single._occluded(view, point, {}), "covered or invented endpoint")
    pixels, xyz = _windows(view, packet, proof)
    gray = _gray(bgr)
    passed, absent = [], []
    for index, ((side, image), evidence) in enumerate(zip(others, proof["sides"])):
        uv, z = side.project(xyz)
        _need(side.stamp_ns == evidence["stamp_ns"] > max(cam.stamp_ns, view.camera.stamp_ns),
              "other side exposure")
        passed.append(_confirmed(gray, image, pixels, uv, z, evidence, index))
        absent.append(_missing(packet, side, uv, z, evidence))
        _need(not passed[-1].intersection(absent[-1]), "false occlusion")
    common = passed[0] & passed[1]
    single_side = [passed[i] & absent[1-i] for i in (0, 1)]
    centres = proof["windows"]
    joint = [centres[j] for j in sorted(common)]
    pts = np.array([[j % 256, j//256] for j in joint], dtype=np.float32)
    area = float(cv2.contourArea(cv2.convexHull(pts))) if len(pts) >= 3 else 0.
    _need(joint == proof["joint"] and area == proof["joint_area"], "bad joint support")
    if proof["basis"] == "two_sides":
        total = common.union(*single_side)
        _need(len(total) >= 10 and len(joint) >= 3 and area >= 12. and v*256+u in joint and
              all(len(p & total) >= 4 for p in passed), "missing bilateral checks")
    else:
        total = max(single_side, key=len)
        _need(proof["basis"] == "laser_and_side" and proof["strong_laser"] and len(total) >= 8,
              "unsupported single-pair estimate")
    witnesses = [centres[j] for j in sorted(total)]
    _need(witnesses == proof["support"] and v*256+u in witnesses
          and len(witnesses) == value.support, "native window provenance")
    _laser(view, packet, proof)


def _controls(base, view, bgr, others, packet, actual, original):
    checks = {}
    for i, name in enumerate(_CONTROLS):
        dep, count, changed = _probe(name, view, packet)
        proof = {}
        check = near_warp.supplement(base, view, bgr, others, dep, evidence=proof)
        if i < 5 or base.surface_enu is not None:
            _need(check == base, "protected point or bad depth control")
        if name == "keep_near":
            _need(check == actual and _encode(proof) == _encode(original) and changed == 0,
                  "out-of-range influence")
        if check != base:
            _need(base.surface_enu is None and dep is not None, "unexpected control replacement")
            _physical(view, bgr, others, dep, check, proof)
        checks[name] = dict(estimate=asdict(check), r=check.range_m(view.camera) if view else None,
                            changed_vs_base=check != base, changed_vs_actual=check != actual,
                            shifted_count=changed, native_count=count, near=proof["decision"],
                            native_pixel=proof.get("native_pixel"), proof_sha=_sha(_encode(proof)))
    return checks


def _station(folder, lateral, f4):
    start = perf_counter()
    identity, camera, view, color, others, base, _ = frozen._samples(folder, lateral, f4)
    value = Estimate(**_estimate(base))
    active = view is not None and value.surface_enu is None
    pins = {k: _sha(_plain(folder/k)) for k in ("sensor.json", "image.png", "lidar.npz", "consensus.json")}
    pins["F4"] = _sha(_plain(f4))
    load_start = perf_counter()
    native, error = _depth(folder, view) if active else (None, None)
    read_ms = (perf_counter()-load_start)*1.e3 if active else 0.
    if active:
        pins["depth.npz"] = _sha(_plain(folder/"depth.npz"))
    proof = {}
    begin = perf_counter()
    actual = near_warp.supplement(value, view, color, others, native, evidence=proof)
    elapsed = (perf_counter()-begin)*1.e3 if active else 0.
    if actual != value:
        _need(active and native is not None, "altered existing F4 result")
        _physical(view, color, others, native, actual, proof)
    begin_checks = perf_counter()
    checks = _controls(value, view, color, others, native, actual, proof)
    check_ms = (perf_counter()-begin_checks)*1.e3
    row = dict(base, mode="F16", base="F4", base_estimate=_estimate(base),
               selected="F4" if value == actual else "F16", attempted=active, depth_error=error,
               f4_ms=base["ms"], f4_load_ms=base["load_ms"], additional_ms=elapsed,
               ms=base["ms"]+elapsed, near_load_ms=read_ms, load_ms=base["load_ms"]+read_ms,
               replay_load_ms=(load_start-start)*1.e3, controls_ms=check_ms,
               pins=pins, near_proof=proof, proof_sha=_sha(_encode(proof)), controls=checks)
    if actual != value:
        row.update(asdict(actual), range_m=actual.range_m(camera))
    return dict(identity=identity, estimates=[row])


def _stable(doc):
    _need(set(doc) == {"identity", "estimates"} and len(doc["estimates"]) == 1, "input shape")
    row = doc["estimates"][0]
    timers = ("ms", "additional_ms", "load_ms", "near_load_ms", "replay_load_ms", "controls_ms")
    _need(all(frozen._finite(row[k]) for k in timers) and row["ms"] == row["f4_ms"]+row["additional_ms"]
          and row["load_ms"] == row["f4_load_ms"]+row["near_load_ms"]
          and (row["attempted"] or row["additional_ms"] == row["near_load_ms"] == 0.),
          "inconsistent time split")
    _need(row["proof_sha"] == _sha(_encode(row["near_proof"])) and set(row["controls"]) == set(_CONTROLS)
          and row["controls"]["keep_near"]["proof_sha"] == row["proof_sha"], "inconsistent evidence")
    return _encode([doc["identity"], {k: v for k, v in row.items() if k not in timers}])


def run(sensor, lateral, f4, out, *, verify=False, sealed_sha=None):
    """Write or reproduce an entire sealed stream. No outcome counts leave the runner."""
    cv2.setNumThreads(1)
    for root in (sensor, lateral, f4):
        _need(root.resolve() != out.resolve() and root.resolve() not in out.resolve().parents
              and out.resolve() not in root.resolve().parents, "separate destination")
    _need(not out.is_symlink() and (verify == (sealed_sha is not None)), "verify needs the output seal")
    folders, names = frozen._freeze(sensor, lateral, f4)
    settings = _settings()
    if verify:
        _need(_stream(out, names, settings) == sealed_sha, "wrong output seal")
    docs = {}
    for folder, name in zip(folders, names):
        doc = _station(folder, lateral, f4/name)
        expected = _stable(doc)
        if verify or (out/name).exists():
            _need(not (out/name).is_symlink(), "linked result")
            old = _read(out/name)
            _need(_stable(old) == expected, "changed output")
            doc = old
        docs[name] = doc
    _need(frozen._freeze(sensor, lateral, f4) == (folders, names), "changed source inventory")
    if not verify:
        _publish(out, docs, settings)
    raw = _stream(out, names, settings)
    _need(not verify or raw == sealed_sha, "changed output seal")
    return dict(settings, raw_sha=raw)


def main(argv=None):
    parser = argparse.ArgumentParser()
    for name in ("sensor", "lateral", "f4", "out"):
        parser.add_argument(name, type=Path)
    parser.add_argument("--verify", action="store_true")
    parser.add_argument("--sealed-sha")
    args = parser.parse_args(argv)
    try:
        result = run(**vars(args))
    except Exception:
        parser.exit(1, "blind F16 stream verification failed\n")
    print(json.dumps(result, sort_keys=True, allow_nan=False))


if __name__ == "__main__":
    main()
