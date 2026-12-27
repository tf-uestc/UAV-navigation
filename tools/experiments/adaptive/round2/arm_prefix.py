"""ARM confirmation. Run from a local export, with no simulator or network."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import platform
import tempfile
import time
from unittest.mock import patch

import cv2
import numpy as np

from benchmarks.replay.dataset import catalog, read, save
from benchmarks.replay.prefix import probe
from tools.experiments.adaptive.reference_grid import row_distance


def replay(ep):
    start = time.monotonic()
    with tempfile.TemporaryDirectory(dir=".") as tmp:
        root = Path(os.path.relpath(tmp))
        row = probe(ep, root, "B10")
        plan = read(root/row["last_step"]/"adaptive.json") if row["last_step"] else {}
    log = plan.get("robust", {})
    selection = log["candidates"][log["selected"]] if log else None
    return dict(row=row, selected=selection, seconds=time.monotonic()-start)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("index", type=Path)
    p.add_argument("out", type=Path)
    p.add_argument("--source", required=True)
    a = p.parse_args()
    if a.out.exists():
        raise ValueError("new output required")
    cv2.setNumThreads(1)
    episodes = list(catalog(None, None, index=a.index))
    if len(episodes) != 51 or any(e.group != "A4" for e in episodes):
        raise ValueError("full A4 batch required")
    with patch.object(cv2, "distanceTransform", row_distance):
        data = []
        for ep in episodes:
            if (a.out.parent/"pause").exists():
                raise RuntimeError("paused")
            data.append(replay(ep))
            print(ep.key, len(data), flush=True)
    save(a.out, dict(source=a.source, machine=platform.machine(), cv=cv2.__version__,
                     numpy=np.__version__, raster="row_distance", results=data))
    print(hashlib.sha256(a.out.read_bytes()).hexdigest())


if __name__ == "__main__":
    main()
