"""D-only three-camera replay. Read frozen sensor and F4 artifacts, never references."""
import argparse
from collections import Counter
from dataclasses import asdict
import json
import math
from pathlib import Path
from time import perf_counter

import cv2
import numpy as np

from navigation_core.outdoor import single, triview
from navigation_core.outdoor.contracts import Estimate, TargetView
from . import consensus, sensors
from .beam_replay import sensor_manifest
from .range_contrast_replay import (_COMMON, _F4_STREAM, _SIDE_STREAM, _blind_receipts,
                                    _plain, _publish, _secondary, _stream)
from .single_replay import _CONTROLS, _encode, _estimate, _need, _read, _sha


_COUNT = 228
_SENSOR = "3cb17671fb29f608f516616114e5dcc32f19b1d26e57f592c5b44aec3be41dfc"
_Q2 = "14ad7835053d0c93c6aab091f7f0d82eb9d49837f3f0209875871cbbd935859a"


def _freeze(sensor, lateral, f4):
    folders = sorted(p.parent for p in sensor.glob("*/sensor.json"))
    names = [folder.name+".json" for folder in folders]
    _need(len(folders) == _COUNT, "not full development inventory")
    expected = dict(modes=["F4", "F4N"], base=None, negative=True, receipt="consensus.json",
                    secondary_sha=_SIDE_STREAM, secondary_count=2*_COUNT)
    _need(_stream(f4, names, expected) == _F4_STREAM, "F4 raw stream")
    _blind_receipts(sensor, folders, _Q2)
    _secondary(lateral, folders, _SIDE_STREAM)
    # depth.npz is only hashed by the inventory checker. No depth decoder
    # or range-map path exists in the measurement function.
    _need(sensor_manifest(folders) == _SENSOR, "central sensor stream")
    return folders, names


def _votes(folder, box):
    result = []
    for index, name in enumerate(consensus.ORDER):
        receipt = _read(folder/name)
        b = receipt["box"]
        cut = False
        if index >= 2 and b is not None:
            cut = any(abs(edge-loc) <= 12 and px not in (0, 512)
                      for loc, edge, px in zip(b, (0, 0, 1000, 1000), consensus.WINDOWS[index-2]))
            b = consensus.global_box(b, index-2)
        overlap = consensus.overlap(b, box) if b is not None and box is not None else 0.
        result.append(triview.Vote(index, receipt["ledger_id"], receipt["digest"],
                                   receipt["status"], overlap, cut))
    return result


def _finite(value):
    return type(value) in (int, float) and math.isfinite(value) and value >= 0.


def _samples(folder, lateral, frozen):
    metadata = _read(folder/"sensor.json")
    q2 = _read(folder/"consensus.json")
    cam, scans = sensors.read_observation(folder)
    _need(len(scans) == 5 and all(len(s.points_enu) > 0 for s in scans), "expected five real sweeps")
    others, inputs = sensors.stereo_observations(folder, cam, lateral)
    _need(len(inputs) == 2 and inputs[0]["stamp_ns"] != inputs[1]["stamp_ns"], "missing side")
    data = _plain(folder/"image.png")
    bgr = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
    _need(bgr is not None and bgr.shape == (cam.height, cam.width, 3), "central RGB")
    identity = _sha(_plain(folder/"sensor.json")+_plain(folder/"consensus.json"))
    doc = _read(frozen)
    _need(set(doc) == {"identity", "estimates"} and doc["identity"] == identity,
          "unpaired F4 identity")
    rows = doc["estimates"]
    _need([r["mode"] for r in rows] == ["F4", "F4N"], "F4 method order")
    box = q2["box"]
    sample = dict(id=folder.name, receipt="consensus.json", box=box, detector=q2["status"],
                  camera=metadata["camera"], digest=q2["digest"], ledger_id=q2["ledger_id"],
                  model_cny=q2["cost_cny"], model_s=q2["elapsed_s"], eye=cam.origin.tolist(),
                  nscans=5, stamp_ns=cam.stamp_ns, age_ms=(cam.stamp_ns-scans[-1].stamp_ns)*1.e-6)
    for row in rows:
        _need(_encode({k: row[k] for k in _COMMON}) == _encode(sample), "F4 central fields")
        _need(_encode(inputs) == _encode(row["side_inputs"]), "F4 side fields")
        _need(_finite(row["ms"]) and _finite(row["load_ms"]), "F4 times")
        measured = Estimate(**_estimate(row))
        _need(measured.surface_enu is None or box is not None, "measurement without box")
        actual = measured.range_m(cam)
        _need(row["range_m"] is None if actual is None else
              math.isclose(actual, row["range_m"], rel_tol=0., abs_tol=1.e-10), "F4 slant")
    base, near = rows
    if box is not None:
        _need(_encode(near["base_estimate"]) == _encode(_estimate(base))
              and set(near["controls"]) == set(_CONTROLS[:5])
              and all(rec["valid"] == (base["surface_enu"] is not None)
                      for rec in near["controls"].values()), "F4 negative control pairing")
    view = None if box is None else TargetView(cam, box, scans)
    return identity, cam, view, bgr, others, base, _votes(folder, box)


def _physical(view, others, value, detail):
    """Check the winning point without using the solver's inverse-depth code."""
    p = detail["selected"]
    cam = view.camera
    uv, z = cam.project(value.surface_enu)
    xy = p["pixel"]
    _need(len(xy) == 2 and all(type(k) is int for k in xy) and np.linalg.norm(uv-xy) < 1.e-6
          and z > .01 and abs(z-p["z"]) < 1.e-7 and np.array_equal(value.surface_enu, p["point"]),
          "wrong central ray")
    lo, hi = np.asarray(view.box).reshape(2, 2)*[cam.width/1000., cam.height/1000.]
    _need(np.all((uv >= lo) & (uv < hi)), "endpoint outside Q2")
    _need(np.array_equal(cam.origin, p["origin"]) and np.allclose(cam.rays(xy), p["direction"],
          rtol=0., atol=1.e-12), "misregistered origin")
    _need(p["index"] in detail["members"] and p["index"] == detail["visible"][0] and
          value.support == len(set(detail["members"])) == len(detail["members"]) >= 8,
          "wrong support")
    _need(not single._occluded(view, value.surface_enu, {}), "occluded endpoint")
    _need(p["kind"] in ("triple", "left", "right"), "unknown measurement")
    for name, (side, _) in zip(("left", "right"), others):
        pixel, z = side.project(value.surface_enu)
        _need(z > .01, "behind a side camera")
        if p["kind"] in ("triple", name):
            hit = p[name]
            sign = 1 if name == "left" else -1
            _need(np.linalg.norm(pixel-[hit["x"], xy[1]]) <= 1.+1.e-8 and
                  np.all((pixel >= 3.-1.e-8) & (pixel <= [side.width-4.+1.e-8, side.height-4.+1.e-8]))
                  and (hit["x"]-xy[0])*sign >= 1.5, "invalid measured side")
        else:
            _need(name not in p and (pixel[0] < -5. or pixel[0] > side.width+4.), "false absence")
    for name in ("left", "right", "across"):
        if name not in p:
            continue
        check = p[name]
        source = p["left"]["x"] if name == "across" else xy[0]
        _need(check["peak"] >= .78 and check["reverse"] >= .78 and
              check["peak"]-check["rival"] >= .04 and check["reverse"]-check["reverse_rival"] >= .04
              and check["cycle"] == abs(check["reverse_x"]-source) <= .65, "ambiguous correspondence")
    if p["kind"] == "triple":
        _need(abs(p["across"]["x"]-p["right"]["x"]) <= .9 and value.source == "rgb_triangle",
              "open long baseline")
    else:
        _need(value.source == "rgb_split" and "across" not in p, "missing wing")
        _need(any(r["decision"] == "selected" and r.get("seam") in ("lidar", "triple")
                  for r in detail["regions"]), "unverified seam")


def _station(folder, lateral, frozen, totals):
    begin = perf_counter()
    identity, cam, view, bgr, others, original, votes = _samples(folder, lateral, frozen)
    base = Estimate(**_estimate(original))
    pins = {name: _sha(_plain(folder/name)) for name in ("sensor.json", "image.png", "lidar.npz",
                                                        "consensus.json")}
    pins["F4"] = _sha(_plain(frozen))
    proof, ends = {}, {}
    start = perf_counter()
    values = triview.compare(base, view, bgr, others, votes=votes, evidence=proof,
                             stage=lambda name: ends.update({name: perf_counter()}))
    finish = perf_counter()
    keep = base.surface_enu is not None
    totals["F4"] += int(keep)
    totals["box"] += int(view is not None)
    totals["searched"] += int("match" in proof)
    totals["decision_"+proof["decision"]] += 1
    rows = []
    for mode in triview.MODES:
        value = values[mode]
        measured = value.surface_enu is not None
        if keep:
            _need(value == base or (mode == "F15" and not measured), "altered F4")
        elif measured:
            _need(view is not None and proof["decision"] in ("F15T", "F15C"), "unsupported addition")
            _physical(view, others, value, proof[proof["decision"]])
        attempted = view is not None and (not keep or mode == "F15")
        elapsed = (ends.get(mode, finish)-start)*1.e3 if attempted else 0.
        taken = "F4" if value == base else (proof["decision"] if measured else "veto")
        totals[mode] += int(measured)
        totals[mode+"_added"] += int(measured and not keep)
        totals[mode+"_lost"] += int(keep and not measured)
        detail = dict(proof)
        if keep and mode != "F15":
            detail = dict(decision="keep_base")
        elif mode == "F15T" and "F15C" in detail:
            detail.pop("F15C")
            detail["decision"] = "unverified"
        row = dict(original, mode=mode, base="F4", base_estimate=_estimate(original),
                   f4_ms=original["ms"], additional_ms=elapsed, ms=original["ms"]+elapsed,
                   trio_load_ms=(start-begin)*1.e3, pins=pins, selected=taken, attempted=attempted,
                   evidence=detail, votes=[asdict(v) for v in votes])
        row.update(asdict(value), range_m=original["range_m"] if value == base else value.range_m(cam))
        rows.append(row)
    return dict(identity=identity, estimates=rows)


def _stable(doc):
    result = []
    for row in doc["estimates"]:
        _need(all(_finite(row[k]) for k in ("ms", "additional_ms", "trio_load_ms")) and
              row["ms"] == row["f4_ms"]+row["additional_ms"] and
              (row["attempted"] or row["additional_ms"] == 0.), "time accounting")
        result.append({k: v for k, v in row.items() if k not in ("ms", "additional_ms", "trio_load_ms")})
    _need(set(doc) == {"identity", "estimates"}, "document format")
    return _encode([doc["identity"], result])


def run(sensor, lateral, f4, out, *, verify=False, sealed_sha=None):
    """The raw D anchors and 228-station denominator are not command-line options."""
    cv2.setNumThreads(1)
    for root in (sensor, lateral, f4):
        _need(root.resolve() != out.resolve() and root.resolve() not in out.resolve().parents and
              out.resolve() not in root.resolve().parents, "separate destination required")
    _need(not out.is_symlink() and (verify or sealed_sha is None), "unexpected output mode")
    folders, names = _freeze(sensor, lateral, f4)
    settings = dict(modes=list(triview.MODES), base="F4", negative=False, receipt="consensus.json",
                    f4_sha=_F4_STREAM, secondary_sha=_SIDE_STREAM, secondary_count=2*_COUNT,
                    sensor_sha=_SENSOR, q2_sha=_Q2, count=_COUNT, sweeps=5*_COUNT)
    if verify:
        previous = _stream(out, names, settings)
        _need(sealed_sha is None or previous == sealed_sha, "output stream seal")
    totals, docs = Counter(), {}
    for folder, name in zip(folders, names):
        doc = _station(folder, lateral, f4/name, totals)
        expected = _stable(doc)
        if verify or (out/name).exists():
            actual = _read(out/name)
            _need(_stable(actual) == expected, "triview replay mismatch")
            doc = actual
        docs[name] = doc
    _need(_freeze(sensor, lateral, f4) == (folders, names), "changed source inventory")
    if not verify:
        _publish(out, docs, settings)
    raw = _stream(out, names, settings)
    if verify:
        _need(raw == previous, "changed output stream")
    return dict(count=_COUNT, totals=dict(totals), raw_sha=raw, modes=settings["modes"])


def main(argv=None):
    parser = argparse.ArgumentParser()
    for name in ("sensor", "lateral", "f4", "out"):
        parser.add_argument(name, type=Path)
    parser.add_argument("--verify", action="store_true")
    parser.add_argument("--sealed-sha")
    print(json.dumps(run(**vars(parser.parse_args(argv))), sort_keys=True, allow_nan=False))


if __name__ == "__main__":
    main()
