"""Synchronize the first acquired panorama without exposing the scene to the policy."""
import json
import os
import time
from pathlib import Path


def first_panorama(folder, frames):
    root = os.environ.get("PHASE2_OBSERVATION_BARRIER")
    if not root:
        return
    root = Path(root)
    ready, ack = root/"panorama-ready.json", root/"panorama-ack"
    if ack.is_file():
        return
    observation = dict(frames=str(folder), min_stamp=min(f["stamp"] for f in frames),
                       max_stamp=max(f["stamp"] for f in frames))
    pending = ready.with_suffix(".tmp")
    pending.write_text(json.dumps(observation))
    pending.replace(ready)
    until = time.monotonic() + 15
    while time.monotonic() < until:
        if ack.is_file():
            return
        time.sleep(.05)
    raise RuntimeError("Initial panorama acknowledgement missing")
