"""An independent paired batch. The original H11 simulator is unmodified."""
import argparse
import gzip
from hashlib import sha256
import json
from pathlib import Path
import platform
import tempfile
import time
from unittest.mock import patch

import cv2
import numpy as np

from . import synthetic as sim
from navigation_core.exploration.footprint import FootprintRecovery

DEV = 2026122831
START = 2026122900


def simulate(seed, family, arm, noisy, work):
    agent = sim.controller("B9") if arm=="B9" else FootprintRecovery(sim.preview)
    with patch.object(sim,"controller",return_value=agent):
        row = sim.simulate(seed,family,arm,noisy,work)
    return dict(row,vetoes=getattr(agent,"vetoes",0))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("out",type=Path)
    p.add_argument("--source",required=True)
    p.add_argument("--resume",action="store_true")
    args = p.parse_args()
    args.out.mkdir(exist_ok=True,parents=True)
    cv2.setNumThreads(1)
    meta = dict(source=args.source,machine=platform.machine(),cv=cv2.__version__,numpy=np.__version__,
                simulator=sha256(Path(sim.__file__).read_bytes()).hexdigest())
    data,elapsed = [],0.
    for i in range(-1,48):
        if (args.out.parent/"pause").exists() or (args.out/"pause").exists():
            raise RuntimeError("paused")
        seed = DEV if i==-1 else START+i
        family = "aisles" if i==-1 else sim.FAMILIES[i//16]
        path = args.out/("%d.json"%seed)
        if path.exists():
            item = json.loads(path.read_bytes())
            if not args.resume or item["meta"]!=meta:
                raise ValueError("incompatible resume")
        else:
            tick = time.monotonic()
            rows = []
            for condition in ((False,) if i==-1 else (False,True)):
                for arm in ("B9","B12"):
                    with tempfile.TemporaryDirectory(dir=args.out) as tmp:
                        rows.append(simulate(seed,family,arm,condition,Path(tmp)))
            if i==-1 and not rows[0]["contact"]:
                raise ValueError("development incident did not reproduce")
            if len({(r["scene"],r["hidden"],r["initial"]) for r in rows})!=1:
                raise ValueError("mismatched conditions")
            item=dict(meta=meta,rows=rows,elapsed=time.monotonic()-tick)
            tmp=path.with_suffix(".part")
            tmp.write_text(json.dumps(item))
            tmp.replace(path)
        data.extend(item["rows"])
        elapsed+=item["elapsed"]
        print(i+1,seed,round(elapsed,2),flush=True)
    dest=args.out/"edge.json.gz"
    with gzip.open(dest,"xt",encoding="ascii") as f:
        json.dump(dict(meta=meta,elapsed=elapsed,rows=data),f,separators=(",",":"))
    print(sha256(dest.read_bytes()).hexdigest(),dest.stat().st_size)


if __name__=="__main__":
    main()
