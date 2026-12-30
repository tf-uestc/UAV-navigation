"""Offline Q3 replay for fixed central and lateral sensor roots. No model calls."""
import argparse
from hashlib import sha256
import json
import math
from pathlib import Path

import cv2
import numpy as np

from adapters.airsim.geometry import optical
from adapters.airsim.sim import CAMERAS
from navigation_core.outdoor.association import select
from navigation_core.outdoor.contracts import CameraModel
from navigation_core.storage import write_json
from .consensus import aggregate as consensus
from .grounding import API, envelope, parse, payload_for
from .sensors import K512, stereo_observations


VERSION = "calibrated-association-1"
SIDE_FIELDS = ("side", "image_sha256", "exposure_sha", "input_size")


def _read(path):
    raw = path.read_bytes()
    return json.loads(raw), sha256(raw).hexdigest()


def _central(folder):
    m, meta_sha = _read(folder / "sensor.json")
    raw = (folder / "image.png").read_bytes()
    bgr = cv2.imdecode(np.frombuffer(raw, dtype=np.uint8), cv2.IMREAD_COLOR)
    pos = np.array(m["first_body_enu"], float)
    att = np.array(m["first_flu_to_enu"], float)
    if (type(m["camera"]) != int or m["camera"] not in range(len(CAMERAS)) or
            not 0 < m["first_ns"] <= m["time_ns"] <= m["last_ns"] or
            not np.linalg.norm(np.array(m["last_body_enu"]) - pos) <= .012 or
            not np.linalg.norm(np.array(m["last_flu_to_enu"]) - att) <= .002 or
            bgr is None or bgr.shape != (512, 512, 3)):
        raise ValueError("invalid stationary primary exposure")
    eye, axes = optical(pos, att, m["camera"])
    cam = CameraModel(m["time_ns"], 512, 512, K512, eye, axes, CAMERAS[m["camera"]][0])
    return cam, bgr, meta_sha, sha256(raw).hexdigest()


def _record(rec, unique, digests):
    if (type(rec["ledger_id"]) != int or rec["ledger_id"] < 1 or
            type(rec["digest"]) != str or len(rec["digest"]) != 64 or
            (rec["box"], rec["status"]) != parse(rec["reply"]) or
            not 0 <= rec["cost_cny"] < math.inf or not 0 <= rec["elapsed_s"] < math.inf):
        raise ValueError("invalid raw detector receipt")
    if (unique.setdefault(rec["ledger_id"], rec) != rec or
            digests.setdefault(rec["digest"], rec) != rec):
        raise ValueError("conflicting ledger or digest reuse")


def aggregate(folder, lateral):
    """Verify and associate one three-exposure set. Does not write files."""
    cam, image, central_sha, exposure_sha = _central(folder)
    q2, digest = _read(folder / "consensus.json")
    # Q2's digest protects the component list. Replay the frozen voting function
    # as well so a changed central box or support list cannot silently pass.
    if q2 != consensus(folder):
        raise ValueError("central consensus changed")
    components = [dict(path="consensus.json", sha256=digest, digest=q2["digest"],
                       status=q2["status"], selected=q2["selected"], support=q2["support"],
                       vote=q2["vote"], components=q2["components"])]
    central = {"Q2": q2}
    unique, digests = {}, {}
    for part in q2["components"]:
        rec, sha = _read(folder / part["path"])
        if sha != part["sha256"]:
            raise ValueError("central receipt changed")
        _record(rec, unique, digests)
        if part["path"] in ("detector.json", "scale2.json"):
            key = "Q0" if part["path"] == "detector.json" else "Q1"
            central[key] = rec

    views, provenance = stereo_observations(folder, cam, lateral)
    if len(views) != 2 or len(provenance) != 2:
        raise ValueError("incomplete lateral acquisition")
    others = []
    for (other, bgr), info in zip(views, provenance):
        sign = info["side"]
        relative = folder.name + ("-l" if sign == -1 else "-r") + "/detector-scale2.json"
        rec, sha = _read(lateral / relative)
        if (rec["side"] != sign or rec["input_size"] != [1024, 1024] or
                rec["exposure_sha"] != exposure_sha or rec["image_sha256"] != info["png_sha"]):
            raise ValueError("lateral receipt exposure mismatch")
        # Recreate the exact side detector input and its local digest only.
        enlarged = cv2.resize(bgr, (1024, 1024), interpolation=cv2.INTER_CUBIC)
        payload = payload_for(enlarged, q2["query"])
        if rec["digest"] != envelope(API, payload) or rec["model"] != payload["model"]:
            raise ValueError("lateral request digest mismatch")
        _record({k: v for k, v in rec.items() if k not in SIDE_FIELDS}, unique, digests)
        components.append(dict(path=relative, sha256=sha, digest=rec["digest"],
                               status=rec["status"], ledger_id=rec["ledger_id"], **info))
        others.append((other, bgr, rec))

    result = select(cam, image, central, others)
    result.update(kind=VERSION, query=q2["query"], model=q2["model"],
                  prompt_sha256=q2["prompt_sha256"], central_sha=central_sha,
                  exposure_sha=exposure_sha, components=components, ledger_id=list(unique),
                  calls=len(unique), cost_cny=sum(round(r["cost_cny"] * 1e7)
                                                 for r in unique.values()) / 1e7,
                  elapsed_s=sum(r["elapsed_s"] for r in unique.values()))
    body = json.dumps(result, allow_nan=False, sort_keys=True, separators=(",", ":")).encode()
    return dict(result, digest=sha256(body).hexdigest())


def run(sensor, lateral):
    files = sorted(sensor.glob("*/sensor.json"))
    if not files:
        raise ValueError("no central exposures")
    cv2.setNumThreads(1)
    seen, sources = set(), {}
    for packet in files:
        result = aggregate(packet.parent, lateral)
        path = packet.parent / "association.json"
        if path.exists():
            if json.loads(path.read_bytes()) != result:
                raise ValueError("frozen association changed")
        else:
            write_json(path, result)
        seen.update(result["ledger_id"])
        key = result["source"] if result["box"] is not None else "no_consensus"
        sources[key] = sources.get(key, 0) + 1
    print("cases", len(files), "unique underlying receipts", len(seen), "sources", sources)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("sensor", type=Path)
    parser.add_argument("lateral", type=Path)
    run(**vars(parser.parse_args()))
