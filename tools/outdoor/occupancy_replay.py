"""F14 on sealed central packets, then optional fill of F4 abstentions (F4B).

The optimizer runs on the camera calibration, detector box and the current
physical laser scan alone. Inventory seals include the unopened auxiliary
measurements. The second step joins frozen estimates, never a score file.
"""
import argparse
from collections import Counter
from dataclasses import asdict
from hashlib import sha256
import math
from pathlib import Path
import time

import cv2
import numpy as np

from navigation_core.outdoor import occupancy
from navigation_core.outdoor.contracts import Estimate
from navigation_core.storage import write_json
from . import consensus, sensors
from .beam_replay import sensor_manifest
from .single_replay import _CONTROLS, _encode, _estimate, _need, _read, _sha


def _meta(folder, det, cam, scans):
    meta = _read(folder/"sensor.json")
    _need(det["query"] == meta["query"], "different query")
    return dict(id=folder.name, receipt="consensus.json", box=det["box"], detector=det["status"],
                camera=meta["camera"], digest=det["digest"], ledger_id=det["ledger_id"],
                model_s=det["elapsed_s"], model_cny=det["cost_cny"], nscans=len(scans),
                stamp_ns=cam.stamp_ns, eye=cam.origin.tolist(),
                age_ms=(cam.stamp_ns-scans[-1].stamp_ns)*1.e-6 if scans else None)


def _measure(folder):
    started = time.perf_counter()
    det = _read(folder/"consensus.json")
    cam, scans = sensors.read_observation(folder)
    meta = _meta(folder, det, cam, scans)
    view = None if det["box"] is None else sensors.view_for(cam,scans[-1:],det["box"])
    ready = time.perf_counter()
    proof = {}
    if view is None:
        val = Estimate(None, None, "detector", 0., 0, det["status"])
    else:
        val = occupancy.estimate(view, evidence=proof)
    return dict(meta, mode="F14", **asdict(val), proof=proof, range_m=val.range_m(cam),
                load_ms=(ready-started)*1.e3, ms=(time.perf_counter()-ready)*1.e3, depth_error=None)


def _check(row):
    _need(all(type(row[t]) in (int,float) and math.isfinite(row[t]) and row[t] >= 0.
              for t in ("ms","load_ms")), "invalid time")
    e = Estimate(**_estimate(row))
    if e.surface_enu is None:
        _need(row["range_m"] is None,"false range")
    else:
        _need(row["box"] is not None and math.isclose(math.dist(row["eye"],e.surface_enu),
                                                       row["range_m"],abs_tol=1.e-7), "wrong range")


def _merge(base, backup, laser, pins):
    # f4_sha binds *both* the original estimate and F4N controls. The
    # control branch does not affect selection, including on an abstention.
    for r in (base, backup, laser):
        _check(r)
        for key in ("id","receipt","box","detector","camera","digest","ledger_id","model_s",
                    "model_cny","nscans","stamp_ns","eye","age_ms"):
            _need(_encode(r[key]) == _encode(laser[key]),"different sensor/detector")
    _need([r["mode"] for r in (base,backup,laser)] == ["F4","F4N","F14"], "unexpected pair")
    _need(_encode(base["side_inputs"]) == _encode(backup["side_inputs"]) and
          len(base["side_inputs"]) == 2, "different exposure")
    if base["box"] is not None:
        _need(_encode(backup["base_estimate"]) == _encode(_estimate(base)), "different measurement")
        _need(set(backup["controls"]) == set(_CONTROLS[:5]) and
              all(c["valid"] == (base["surface_enu"] is not None) for c in backup["controls"].values()),
              "F4N controls")
    attempt = base["surface_enu"] is None and base["box"] is not None
    take = attempt and laser["surface_enu"] is not None
    ms = laser["ms"] if attempt else 0.
    out = dict(base, mode="F4B", f4_ms=base["ms"], additional_ms=ms, ms=base["ms"]+ms,
               source_mode="F14" if take else "F4", attempted=attempt, pins=pins,
               base_estimate=_estimate(base), f4n_controls=backup.get("controls"))
    if take:
        out.update(_estimate(laser), range_m=laser["range_m"])
    if attempt:
        out["proof"] = laser["proof"]
    _check(out)
    return out


def _verify_representation(folder, laser):
    if laser["surface_enu"] is None:
        return
    # Recompute cell assignment and row medians from the entire measured
    # membership. A genuine selected row alone is not enough.
    cam, scans = sensors.read_observation(folder)
    proof = laser["proof"]
    obs = proof["observed"]
    idx = proof["selected"]
    _need(all(type(k) is int and 0 <= k < len(scans[-1].points_enu) for k in obs) and
          len(set(obs)) == len(obs) and idx in proof["rows"], "bad row ownership")
    p = scans[-1].points_enu[obs]
    uv,z = cam.project(p)
    lo,hi = np.array(laser["box"]).reshape(2,2)*[cam.width/1000.,cam.height/1000.]
    _need(np.all(z > 0.) and np.all((uv >= lo) & (uv < hi)), "outside detection")
    bins = np.floor(12.*(uv-lo)/(hi-lo)).astype(int).clip(0,11)
    groups = {}
    for j, (x,y) in enumerate(bins):
        groups.setdefault(int(12*y+x), []).append(j)
    distances = np.linalg.norm(p-cam.origin,axis=1)
    reps = []
    for c in sorted(groups):
        ordered = sorted(groups[c],key=lambda k:(distances[k],uv[k,1],uv[k,0]))
        reps.append(ordered[(len(ordered)-1)//2])
    _need([obs[k] for k in reps] == proof["rows"] and len(reps) == laser["support"] and
          float(np.median(distances[reps])) == proof["median"], "mismatched representatives")
    _need(np.array_equal(laser["surface_enu"],scans[-1].points_enu[idx]) and
          scans[-1].stamp_ns == proof["stamp"] and 0 <= cam.stamp_ns-proof["stamp"] <= 200000000,
          "unmeasured or stale point")


def _folders(root, n, sweeps, sensor_sha, q2_sha):
    items = sorted(p.parent for p in root.glob("*/sensor.json"))
    _need(type(n) is int and len(items) == n > 0 and type(sweeps) is int and
          0 <= sweeps <= 5*n and sensor_manifest(items) == sensor_sha, "wrong physical manifest")
    listing = "".join(_sha((f/"consensus.json").read_bytes())+"  sensor/"+f.name+
                      "/consensus.json\n" for f in items)
    _need(_sha(listing.encode()) == q2_sha, "wrong Q2 manifest")
    return items


def _fresh(dest, sources):
    for p in sources:
        _need(dest.resolve() != p.resolve() and p.resolve() not in dest.resolve().parents,
              "separate outputs required")
    dest.mkdir(parents=True, exist_ok=True)


def _put(dest, data, *, cached=False):
    if dest.exists():
        existing = _read(dest)
        if cached:
            row, = existing["estimates"]
            _check(row)
            data["estimates"][0].update(ms=row["ms"], load_ms=row["load_ms"])
        _need(_encode(existing) == _encode(data), "stale result")
    else:
        write_json(dest, data)
    return dest.read_bytes()


def _inventory(where, items):
    _need(sorted(p.name for p in where.iterdir()) == sorted(["settings.json"]+
          [f.name+".json" for f in items]), "extra or missing decision files")
    raw = sha256()
    for f in items:
        name = where/(f.name+".json")
        _need(not name.is_symlink(), "linked decision")
        raw.update(name.read_bytes())
    return raw.hexdigest()

def run(sensor, laser, *, count, sweeps, sensor_sha, q2_sha, f4=None, f4_sha=None, side_sha=None,
        laser_sha=None, out=None):
    items = _folders(sensor,count,sweeps,sensor_sha,q2_sha)
    join = f4 is not None
    _need(join == (out is not None) == (laser_sha is not None) == (side_sha is not None) ==
          (f4_sha is not None), "supply the frozen pair and all external pins")
    cv2.setNumThreads(1)
    _fresh(laser,[sensor])
    settings = dict(modes=["F14"], receipt="consensus.json", negative=False, base=None,
                    sensor_sha=sensor_sha, q2_sha=q2_sha)
    if join:
        _need(_inventory(laser, items) == laser_sha, "changed F14 stream")
        _need(_read(laser/"settings.json") == settings, "wrong F14 settings")
        _need(_inventory(f4,items) == f4_sha, "changed F4 stream")
        frozen = dict(modes=["F4","F4N"], receipt="consensus.json", negative=True, base=None,
                      secondary_sha=side_sha, secondary_count=2*count)
        _need(_encode(_read(f4/"settings.json")) == _encode(frozen), "different F4 settings")
        _fresh(out,[laser, f4, sensor])
        merged = dict(frozen,modes=["F4B"],base="F4",q2_sha=q2_sha,
                      f4_sha=f4_sha,laser_sha=laser_sha,sensor_sha=sensor_sha)
        _put(out/"settings.json",merged)
    else:
        _put(laser/"settings.json",settings)
    counts, decisions = Counter(), Counter()
    stream = sha256()
    physical = sha256()
    for folder in items:
        name = folder.name+".json"
        _need(_encode(_read(folder/"consensus.json")) == _encode(consensus.aggregate(folder)),
              "Q2 replay mismatch")
        identity = _sha((folder/"sensor.json").read_bytes()+(folder/"consensus.json").read_bytes())
        for p in ("sensor.json","lidar.npz","consensus.json"):
            physical.update((folder/p).read_bytes())
        sample = _measure(folder)
        _check(sample)
        _verify_representation(folder,sample)
        counts["sweeps"] += sample["nscans"]
        counts["frames"] += 1
        counts["returns"] += int(sample["surface_enu"] is not None)
        decisions[sample["reason"] or "measured"] += 1
        row = {k:v for k,v in sample.items() if k not in ("ms","load_ms")}
        stream.update(_encode(row)+b"\n")
        record = dict(identity=identity,estimates=[sample])
        if join:
            _need((laser/name).is_file(), "missing frozen F14")
        raw = _put(laser/name,record,cached=True)
        if join:
            base_record = _read(f4/name)
            _need(identity == base_record["identity"], "different primary exposure")
            base, backup = base_record["estimates"]
            combined = _merge(base,backup,sample,dict(laser_sha=_sha(raw),
                              f4_sha=_sha((f4/name).read_bytes())))
            _put(out/name,dict(identity=identity,estimates=[combined]))
            counts["attempts"] += int(combined["attempted"])
            counts["new"] += int(combined["source_mode"]=="F14")
            counts["paired_returns"] += int(combined["surface_enu"] is not None)
    _need(counts["sweeps"] == sweeps and _folders(sensor,count,sweeps,sensor_sha,q2_sha) == items,
          "wrong sweep count or late file change")
    result = dict(physical_sha=physical.hexdigest(), sensor_sha=sensor_sha, q2_sha=q2_sha,
                  counts=dict(counts), decisions=dict(decisions), stream_sha=stream.hexdigest(),
                  laser_sha=_inventory(laser,items))
    if join:
        _need(result["laser_sha"] == laser_sha and _inventory(f4,items) == f4_sha,
              "changed sources")
        result.update(f4_sha=f4_sha,side_sha=side_sha,augmented_sha=_inventory(out,items))
    return result


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("sensor",type=Path)
    p.add_argument("laser",type=Path)
    for n in ("count","sweeps"):
        p.add_argument("--"+n,type=int,required=True)
    for n in ("q2-sha","sensor-sha","laser-sha","f4-sha","side-sha"):
        p.add_argument("--"+n,required=n in ("q2-sha","sensor-sha"))
    p.add_argument("--f4",type=Path)
    p.add_argument("--out",type=Path)
    print(_encode(run(**vars(p.parse_args()))).decode())
