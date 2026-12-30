"""Optional read-only D/full07 parity check. No service, wallet or ground truth."""
import argparse
from dataclasses import asdict
from hashlib import sha256
import json
from pathlib import Path

import cv2
import numpy as np

from adapters.airsim.exposure import exposure
from navigation_core.outdoor.contracts import CameraModel
from navigation_core.outdoor.exposure import CaptureClock, Detection
from tools.outdoor import grounding, sensors
from tools.outdoor.fixture_journal import LEGACY_D
from tools.outdoor.single_replay import _encode, _need, _read, _sha, sensor_manifest


MODES = ("R1", "R2", "R3", "R4", "R5", "R7")


def _station(folder, old):
    receipt = folder/"detector.json"
    meta = _read(folder/"sensor.json")
    det = _read(receipt)
    _need(old["identity"] == _sha((folder/"sensor.json").read_bytes()+receipt.read_bytes()),
          "changed input identity")
    # The original Q0 job used decoded JPEG, not the lossless PNG or a resized image.
    pixels = cv2.imdecode(np.frombuffer((folder/"rgb.jpg").read_bytes(), np.uint8), cv2.IMREAD_COLOR)
    query = grounding.envelope(grounding.API, grounding.payload_for(pixels, meta["query"]))
    _need(query == det["digest"] and det["query"] == meta["query"]
          and det["prompt_sha256"] == _sha(grounding.PROMPT.encode())
          and _encode((det["box"], det["status"])) == _encode(grounding.parse(det["reply"])),
          "unbound Q0 reply")
    camera, scans = sensors.read_observation(folder)
    clock = CaptureClock("archive-D", camera.stamp_ns, 0, 0, 0, meta["last_ns"],
                         max(1, meta["last_ns"]-meta["first_ns"]), None)
    ts = meta["depth_ns"]
    native = {}
    if type(ts) is int and meta["first_ns"] <= ts <= meta["last_ns"] and abs(ts-camera.stamp_ns) <= 20_000_000:
        depth_cam = CameraModel(ts, 256, 256, sensors.K256, camera.origin, camera.optical_to_enu, camera.name)
        native = dict(native_camera=depth_cam, slant_m=sensors.native_depth(folder), depth_registered=True)
    frame = exposure(camera, meta["first_body_enu"], meta["first_flu_to_enu"], pixels,
                     clock=clock, scans=scans, **native)
    reply = Detection(frame.exposure_sha, det["digest"], det["box"], det["status"])
    baseline = [r for r in old["estimates"] if r["mode"] in MODES]
    _need(tuple(r["mode"] for r in baseline) == MODES, "missing or reordered baseline")
    for row in baseline:
        estimate = frame.measure(reply, request_sha=query, mode=row["mode"])
        new = dict(asdict(estimate), mode=row["mode"], id=folder.name,
                   range_m=estimate.range_m(camera), receipt=receipt.name,
                   camera=meta["camera"], box=det["box"], detector=det["status"],
                   digest=query, ledger_id=det["ledger_id"], nscans=len(scans),
                   age_ms=(camera.stamp_ns-scans[-1].stamp_ns)*1e-6 if scans else None,
                   stamp_ns=camera.stamp_ns, eye=camera.origin.tolist())
        yield _encode({k: row[k] for k in new}), _encode(new)


def verify(sensor: Path, predictions: Path, sensor_sha: str):
    _need(sensor.parent == predictions.parent and sensor.parent.name == "D"
          and sensor.name == "sensor" and predictions.name == "full07"
          and not any(p.is_symlink() for p in (sensor.parent, sensor, predictions)),
          "D/sensor and D/full07 required")
    _need({p.name for p in sensor.iterdir() if p.is_dir()} == LEGACY_D
          and {p.name for p in predictions.glob("*.json")} ==
          {k+".json" for k in LEGACY_D} | {"settings.json"}, "incomplete D roster")
    folders = [sensor/key for key in sorted(LEGACY_D)]
    _need(sensor_manifest(folders) == sensor_sha, "changed sensor bundle")
    for path in list(predictions.glob("*.json")) + [p/"detector.json" for p in folders]:
        _need(path.is_file() and not path.is_symlink(), "missing or linked record")
    config = _read(predictions/"settings.json")
    _need(config["receipt"] == "detector.json" and config["base"] == "R3" and config["negative"] is True
          and tuple(m for m in config["modes"] if m in MODES) == MODES, "unexpected baseline")
    old, new = sha256(), sha256()
    for folder in folders:
        for a, b in _station(folder, _read(predictions/(folder.name+".json"))):
            _need(a == b, "exposure replay mismatch")
            old.update(a+b"\n")
            new.update(b+b"\n")
    return dict(stations=len(folders), rows=len(folders)*len(MODES), sensor_sha=sensor_sha,
                old_sha=old.hexdigest(), new_sha=new.hexdigest())


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("sensor", type=Path)
    parser.add_argument("predictions", type=Path)
    parser.add_argument("--sensor-sha", required=True)
    args = parser.parse_args()
    print(json.dumps(verify(args.sensor, args.predictions, args.sensor_sha), sort_keys=True))
