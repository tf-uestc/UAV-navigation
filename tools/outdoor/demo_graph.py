"""Produce a range/position chart for an already audited demonstration.

The RGB background is a decoded demonstration frame, not a second detection
input. Points are the last scan only, projected from the recorded attitude;
no frame interpolation, synthetic ranges or motion estimates are introduced.
"""
import argparse
import hashlib
import json
from pathlib import Path

import cv2
import numpy as np

from . import flight_figure, plot_tables
from .flight_figure import require


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def read(path):
    return json.loads(path.read_bytes())


def picture(path, count, indices):
    movie = cv2.VideoCapture(str(path))
    require(movie.isOpened(), "could not open the real camera video")
    chosen = {}
    try:
        for i in range(count):
            ok, bgr = movie.read()
            require(ok and bgr.shape == (512, 512, 3), "bad camera stream")
            if i in indices:
                success, buf = cv2.imencode(".png", bgr)
                require(success, "lossless frame encoding")
                chosen[i] = buf.tobytes()
        require(not movie.read()[0] and set(chosen) == set(indices), "frame count")
    finally:
        movie.release()
    return chosen


def entry(records, name, which=None):
    values = [v for v in records if v["event"] == name and (not which or v["phase"] == which)]
    require(len(values) == 1, "missing or repeated " + name)
    return values[0]


def rotation(value):
    r = np.array(value, dtype=float)
    require(r.shape == (3, 3) and np.allclose(r.T@r, np.eye(3), atol=2e-6)
            and np.linalg.det(r) > .99999, "expected a proper rotation")
    return r


def project(events, folder, phase, check):
    required = entry(events, "demo_surface", phase)
    record = read(folder/(phase+"-measurement.json"))
    receipt = read(folder/(phase+"-detection.json"))
    point_file = folder/(phase+"-lidar.npz")
    require(check["exposure_checked"] and check["box"] == receipt["box"]
            and check["index"] == record["frame"]["index"] and check["range_m"] == required["range_m"]
            and check["refusal"] == required["reason"] and record["raw_sha"] == sha(point_file)
            and len(record["scans"]) == check["matched_packets"] == check["scans"], "unbound observation")
    index = len(record["scans"]) - 1
    scan = record["scans"][index]
    mark = entry(events, "registered")
    rot = rotation(mark["transform"])
    attitude = rotation(scan["attitude"])
    source = rot @ (np.asarray(scan["body"]) + attitude[:, 2]*record["mount_z"]) + mark["translation"]
    require(np.allclose(source, scan["origin_enu"], rtol=0, atol=1e-6), "bad extrinsic")
    delta = (record["sim_ns"] - scan["time_ns"])/1e6
    require(0 <= delta <= 200 and delta == check["latest_ms"], "clock")
    with np.load(point_file, allow_pickle=False) as raw:
        points = raw["scan"+str(index)]
    require(points.shape == (scan["n"], 3) and np.isfinite(points).all(), "scan size")
    world = (np.asarray(scan["origin_enu"])+points @ (rot @ attitude).T).astype(np.float32)
    optical = (world - record["camera_origin"]) @ rotation(record["optical_to_enu"])
    keep = ((optical[:, 2] > 0) & (np.abs(optical[:, 0]) < optical[:, 2]) &
            (np.abs(optical[:, 1]) < optical[:, 2]))
    ids = np.flatnonzero(keep)
    x = optical[ids]
    uv = (x[:, :2]/x[:, 2:]+1.)*500
    meters = np.linalg.norm(x, axis=1)
    box = np.array(check["box"])
    inside = np.all((uv >= box[:2]) & (uv <= box[2:]), axis=1)
    selected = None
    if check["selected_return"]:
        pos, = np.flatnonzero(ids == check["point_index"])
        require(inside[pos] and np.allclose(uv[pos], check["pixel_permil"], atol=.001)
                and abs(meters[pos] - check["range_m"]) < 1.e-5
                and np.allclose(world[ids[pos]], required["surface_enu"], atol=1.e-5, rtol=0),
                "selected point not from the observed scan")
        selected = int(pos)
    else:
        require(required["surface_enu"] is None and check["range_m"] is None, "invented selection")
    return dict(index=check["index"], age_ms=delta, box=check["box"], selected=selected,
                points=np.round(np.column_stack([uv, meters]), 2).tolist(), visible=len(uv),
                n_inside=int(inside.sum()), n_scan=len(points), support=required["support"],
                range_m=check["range_m"], refusal=check["refusal"], scan_sha=record["raw_sha"])


def build(run, packets, folder, out):
    audit = read(folder/"audit.json")
    desc = read(folder/"video.json")
    require(audit["full_frames"] and audit["ledger_verified"] and audit["n"] == desc["frames"],
            "need an audited demo")
    for k in ("events", "trajectory", "frames"):
        require(sha(run/(k+".jsonl")) == audit[k+"_sha"], "timeline source mismatch")
    film = folder/"approach-raw.mp4"
    digest = sha(film)
    require([v["sha256"] for v in desc["outputs"] if v["file"] == film.name] == [digest],
            "raw video mismatch")
    r, s, a, events, track = flight_figure.load(run)
    meta, data = flight_figure.analyse(r, s, a, events, track)
    require(meta["run_id"] == desc["run"] and meta["kind"] == "video", "different flight")
    graph = plot_tables.timeline(meta, data, track)
    start = entry(events, "flight_begin")
    stop = entry(events, "flight_end")
    frames = [json.loads(line) for line in (run/"frames.jsonl").read_bytes().splitlines()]
    poses = {k:project(events, packets, k, audit[k]) for k in ("start","finish")}
    stills = picture(film, audit["n"], [p["index"] for p in poses.values()])
    zero = frames[0]["mono_ns"]
    table = dict(run=desc["run"], score_sha=meta["score_sha"], movie_sha=digest, graph=graph,
                 segment_wall_s=[(x["mono_ns"]-zero)/1e9 for x in (start, stop)],
                 time_map=[[(frame["mono_ns"]-zero)/1.e9,(frame["sim_ns"]-start["sim_ns"])/1.e9]
                           for frame in frames],
                 view=poses, switches=meta["switch_count"], cruise_stops=meta["cruise_stops"],
                 path_m=meta["path_m"], approach_m=audit["start"]["approach_m"],
                 collision=meta["collision"], passed=meta["passed"])
    out.mkdir(exist_ok=True,parents=True)
    for k, v in poses.items():
        image = stills[v["index"]]
        v["frame_sha"] = hashlib.sha256(image).hexdigest()
        (out/(k+".png")).write_bytes(image)
    (out/"projection.json").write_bytes(flight_figure.bundle.canonical(table))
    print({k:(x["index"],x["visible"],x["n_inside"],x["range_m"]) for k,x in poses.items()})
    print("chart",sha(out/"projection.json"))


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    for arg in ("run","packets","folder","out"):
        p.add_argument(arg,type=Path)
    build(**vars(p.parse_args()))
