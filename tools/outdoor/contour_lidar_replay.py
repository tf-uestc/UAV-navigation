"""Seal or re-run F17C against all fixed D receipts. No reference or label I/O."""
import argparse
from dataclasses import asdict, replace
import json
from pathlib import Path
from time import perf_counter

import cv2
import numpy as np

from navigation_core.outdoor import _contour_cut, contour_lidar, single
from navigation_core.outdoor.contracts import Estimate, TargetView
from . import triview_replay as frozen
from .range_contrast_replay import _plain, _publish, _stream
from .single_replay import _encode, _estimate, _need, _read, _sha


_CHECKS = ("no_rgb", "flat_rgb", "no_scan", "stale_scan", "one_beam")


def _settings():
    return dict(modes=["F17C"], receipt="consensus.json", base="F4", negative=True,
                f4_sha=frozen._F4_STREAM, secondary_sha=frozen._SIDE_STREAM,
                secondary_count=2*frozen._COUNT, sensor_sha=frozen._SENSOR, q2_sha=frozen._Q2,
                count=frozen._COUNT, sweeps=5*frozen._COUNT, contour_controls=list(_CHECKS))


def _direct(view):
    """Recreate the original directions and first recorded rows independently."""
    cam, scan = view.camera, view.scans[-1]
    xyz = (scan.points_enu-cam.origin) @ cam.optical_to_enu
    ray = xyz-(scan.origin-cam.origin) @ cam.optical_to_enu
    distance = np.linalg.norm(ray, axis=1)
    rows = np.flatnonzero((distance >= .14999) & (distance <= 70.05))
    keys = np.rint(2048.*ray[rows]/distance[rows, None]).astype(int)
    direct = {}
    for row, key in zip(rows, map(tuple, keys)):
        if key not in direct or distance[row] < distance[direct[key]]:
            direct[key] = row
    physical = np.asarray(list(direct.values()), int)
    with np.errstate(invalid="ignore", divide="ignore"):
        pixels = xyz[:, :2]/xyz[:, 2:]*cam.K.diagonal()[:2]+cam.K[:2, 2]
    optical = physical[xyz[physical, 2] > .01]
    selected = {}
    for row in optical:
        u, v = pixels[row]
        key = (int(np.floor(u)), int(np.floor(v)))
        selected[key] = min(selected.get(key, (np.inf,)), (xyz[row, 2], v, u, row))
    visible = {value[-1] for value in selected.values()}
    directions = scan.points_enu[physical]-scan.origin
    directions /= np.linalg.norm(directions, axis=1)[:, None]
    return visible, pixels, pixels[optical], directions, xyz[:, 2]


def _edges(view, rec, outline, visible, pixels, context, directions, depth, grid, xy):
    """Check different physical endpoints, local jumps, intervening rays and RGB."""
    cam, scan = view.camera, view.scans[-1]
    recorded, cells, sectors, fronts = set(), set(), set(), []
    unit = scan.points_enu-scan.origin
    radius = np.linalg.norm(unit, axis=1)
    unit /= np.maximum(radius, 1.e-8)[:, None]
    for e in rec["edges"]:
        a, b = e["rows"]
        k = e["neighbour"]
        _need(all(type(i) is int and i in visible for i in (a, b, k)) and
              a in rec["patch_rows"] and k in rec["patch_rows"] and k != a
              and b not in rec["front_rows"], "not a current first beam pair")
        pair = [a, b]
        group = {tuple(c) for c in grid[pair]}
        _need(not recorded.intersection(pair) and len(group) == 2 and
              not cells.intersection(group) and e["cells"] == grid[pair].tolist(), "repeated contact")
        cells.update(group)
        recorded.update(pair)
        fronts.append(xy[a])
        order = int(np.argmax(abs(xy[b])))
        sector = 2*order+int(xy[b, order] >= 0.)
        _need(sector == e["sector"], "contact sector")
        sectors.add(sector)
        pos = pixels[pair]
        _need(np.allclose(e["pixel"], pos, rtol=0., atol=1.e-7) and
              np.allclose(e["z"], depth[pair], rtol=0., atol=1.e-7) and
              np.allclose(e["beam_m"], radius[pair], rtol=0., atol=1.e-7), "contact projection")
        u, v = np.floor(pos+.5).astype(int).T
        _need((u >= 1).all() and (u < cam.width-1).all() and (v >= 1).all() and
              (v < cam.height-1).all() and outline.front[v[0], u[0]] and
              outline.rear[v[1], u[1]], "offscreen or cropped contact")
        rim = outline.crossing(*pos)
        _need(rim is not None and np.allclose(e["rim"], rim[0], rtol=0., atol=1.e-7)
              and abs(rim[1]-e["delta_bgr"]) < 1.e-7, "wrong colour transition")
        diff = pos[1]-pos[0]
        diameter = float(diff @ diff)
        d2 = np.sum((context-pos.mean(axis=0))**2, axis=1)
        _need(d2.min() >= .25*diameter-1.e-6*max(1., diameter), "intervening camera direction")
        arc = float(np.linalg.norm(unit[b]-unit[a]))
        d2 = np.sum((directions-.5*(unit[a]+unit[b]))**2, axis=1)
        _need(arc <= .10 and d2.min() >= .25*arc**2-1.e-10, "intervening laser direction")
        angle = float(np.linalg.norm(cam.rays(pos[0])-cam.rays(pos[1])))
        rise = max(0., float((depth[a]-depth[k])*np.linalg.norm(diff)/np.linalg.norm(pos[0]-pixels[k])))
        _need(angle <= .096 and depth[b]-depth[a] > .07+(.03+1.85*angle)*depth[a]
              and radius[b]-radius[a] > .07+(.03+1.85*arc)*radius[a]
              and abs(rise-e["rise_m"]) < 1.e-7
              and depth[b]-depth[a] > .065+.03*depth[a]+1.6*rise, "unsupported rise")
    _need(len(recorded) >= 6 and len(sectors) >= 2 and
          np.linalg.norm(np.ptp(fronts, axis=0)) >= .55 and min(rec["rim_coverage"]) >= .55,
          "unsupported outline")


def _physical(view, image, value, rec):
    cam, scan = view.camera, view.scans[-1]
    _need(rec["decision"] == "accepted" and value.source == "lidar" and
          rec["modality"] == value.reason == "contour_laser" and value.center_enu is None,
          "wrong sensor")
    _need(rec["stamp_ns"] == cam.stamp_ns and rec["scan_ns"] == scan.stamp_ns
          and 0 <= rec["age_ns"] == cam.stamp_ns-scan.stamp_ns <= 200_000_000, "stale scan")
    lo, hi = np.asarray(view.box).reshape(2, 2)*np.asarray([cam.width/1000., cam.height/1000.])
    middle, half = .5*(lo+hi), .5*(hi-lo)
    checked = {}
    outline = _contour_cut.segment(image, middle, half, checked)
    _need(_encode(checked) == _encode(rec["outline"]), "changed silhouette")
    visible, pixels, context, directions, depth = _direct(view)
    xy = (pixels-middle)/half
    grid = np.zeros_like(xy, dtype=int)
    ids = list(visible)
    grid[ids] = np.floor((xy[ids]+1.)*6.).astype(int)
    _edges(view, rec, outline, visible, pixels, context, directions, depth, grid, xy)
    members = rec["representatives"]
    _need(len(members) == len(set(members)) == value.support >= 5 and
          all(type(i) is int and i in visible and i in rec["patch_rows"]
              and i in rec["core_rows"] for i in members), "missing support")
    uv = pixels[members]
    u, v = np.floor(uv+.5).astype(int).T
    cells = 12*grid[members, 1]+grid[members, 0]
    _need((uv >= lo).all() and (uv < hi).all() and outline.core[v, u].all()
          and cells.tolist() == rec["cells"] and len(set(cells)) == len(members), "support location")
    distances = np.linalg.norm(scan.points_enu[members].astype(float)-cam.origin, axis=1)
    _need(abs(np.median(distances)-rec["median_m"]) < 1.e-8, "median range")
    short = rec["shortlist"]
    _need(len(short) == len(set(short)) == min(7, len(members)) and set(short) <= set(members),
          "wrong shortlist")
    sight = [i for i in short if not single._occluded(view, scan.points_enu[i], {})]
    _need(len(sight) >= max(3., .60*len(short)) and sight == rec["visible"] and
          cv2.contourArea(cv2.convexHull(pixels[sight].astype(np.float32))) >= 1.,
          "hidden shortlist")
    row = rec["selected_row"]
    local = rec["endpoint_check"]
    _need(local["row"] == row and local["opposed"] == []
          and all(row not in rec[key][side] for key in ("alternating", "withheld")
                  for side in ("near", "rear"))
          and (local["residual_m"] is None or abs(local["residual_m"]) <= .05+.012*depth[row]),
          "local contradiction at selected return")
    _need(row == sight[0] and np.array_equal(scan.points_enu[row], value.surface_enu) and
          np.array_equal(rec["endpoint_enu"], value.surface_enu)
          and rec["slant_m"] == value.range_m(cam)
          and np.array_equal(cam.origin, rec["camera_origin"]) and
          np.array_equal(scan.origin, rec["laser_origin"]), "unmeasured endpoint")
    beam = scan.points_enu[row]-scan.origin
    length = np.linalg.norm(beam)
    _need(np.allclose(pixels[row], rec["pixel"], atol=1.e-7, rtol=0.)
          and abs(length-rec["beam_m"]) < 1.e-8 and
          np.allclose(beam/length, rec["direction_enu"], rtol=0., atol=1.e-9), "wrong ray")


def _controls(value, view, image):
    result = {}
    for name in _CHECKS:
        packet, photo = view, image
        if view is not None and value.surface_enu is None:
            scan = view.scans[-1]
            if name == "no_rgb":
                photo = None
            elif name == "flat_rgb":
                photo = np.full_like(image, 127)
            elif name == "no_scan":
                packet = replace(view, scans=())
            elif name == "stale_scan":
                packet = replace(view, camera=replace(view.camera, stamp_ns=view.camera.stamp_ns+200_000_001))
            elif name == "one_beam":
                one = np.repeat(scan.points_enu[:1], 50, axis=0)
                packet = replace(view, scans=(replace(scan, points_enu=one),))
        rec = {}
        probe = contour_lidar.supplement(value, packet, photo, evidence=rec)
        _need(probe == value, "control changed original measurement")
        result[name] = dict(estimate=asdict(probe), valid=probe.surface_enu is not None,
                            changed_vs_base=False, decision=rec["decision"], proof_sha=_sha(_encode(rec)))
    return result


def _station(folder, lateral, f4):
    start = perf_counter()
    # Reproduce F4's provenance, including both later exposures. Neither
    # side is an argument to the contour method or its controls.
    identity, cam, view, image, _, base, _ = frozen._samples(folder, lateral, f4)
    value = Estimate(**_estimate(base))
    active = view is not None and value.surface_enu is None
    current = None if view is None else TargetView(cam, view.box, view.scans[-1:])
    pins = {k: _sha(_plain(folder/k)) for k in ("sensor.json", "image.png", "lidar.npz", "consensus.json")}
    pins["F4"] = _sha(_plain(f4))
    proof = {}
    begin = perf_counter()
    actual = contour_lidar.supplement(value, current, image, evidence=proof)
    end = perf_counter()
    elapsed = (end-begin)*1.e3 if active else 0.
    if actual != value:
        _need(active and actual.surface_enu is not None, "altered original")
        _physical(current, image, actual, proof)
    controls_start = perf_counter()
    checks = _controls(value, current, image)
    control_ms = (perf_counter()-controls_start)*1.e3
    row = dict(base, base="F4", mode="F17C", base_estimate=_estimate(base), attempted=active,
               selected="F4" if value == actual else "F17C", f4_ms=base["ms"],
               f4_load_ms=base["load_ms"], additional_ms=elapsed, ms=base["ms"]+elapsed,
               replay_load_ms=(begin-start)*1.e3, controls_ms=control_ms,
               physical_check_ms=(controls_start-end)*1.e3, controls=checks,
               pins=pins, contour_proof=proof, proof_sha=_sha(_encode(proof)))
    if value != actual:
        row.update(asdict(actual), range_m=actual.range_m(cam))
    return dict(identity=identity, estimates=[row])


def _stable(doc):
    _need(set(doc) == {"identity", "estimates"} and len(doc["estimates"]) == 1, "wrong row count")
    row = doc["estimates"][0]
    timers = ("ms", "additional_ms", "controls_ms", "replay_load_ms", "physical_check_ms")
    _need(all(frozen._finite(row[k]) for k in timers) and row["ms"] == row["f4_ms"]+row["additional_ms"]
          and row["load_ms"] == row["f4_load_ms"] and (row["attempted"] or row["additional_ms"] == 0.),
          "time accounting")
    _need(row["proof_sha"] == _sha(_encode(row["contour_proof"])) and set(row["controls"]) == set(_CHECKS),
          "unverified proof")
    return _encode([doc["identity"], {k: v for k, v in row.items() if k not in timers}])


def run(sensor, lateral, f4, out, *, verify=False, sealed_sha=None):
    """Reproduce all source seals before and after creating an in-memory stream."""
    cv2.setNumThreads(1)
    for root in (sensor, lateral, f4):
        _need(root.resolve() != out.resolve() and root.resolve() not in out.resolve().parents and
              out.resolve() not in root.resolve().parents, "separate destination")
    _need(not out.is_symlink() and (verify == (sealed_sha is not None)), "verify requires the output seal")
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
            prior = _read(out/name)
            _need(_stable(prior) == expected, "changed output")
            doc = prior
        docs[name] = doc
    _need(frozen._freeze(sensor, lateral, f4) == (folders, names), "changed inputs")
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
        parser.exit(1, "blind F17C stream verification failed\n")
    print(json.dumps(result, sort_keys=True, allow_nan=False))


if __name__ == "__main__":
    main()
