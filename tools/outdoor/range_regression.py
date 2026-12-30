"""Replay D non-timing decisions in place. Never reads the ground truth or contacts a service."""
import argparse
from collections import Counter
from hashlib import sha256
import json
from pathlib import Path

from . import infer, single_replay as checks

PRIMARY = ("R0","R1","R2","R3","R4","R5","R7")
CAPTURES = (("D","full07",228,"detector.json",PRIMARY),
            ("D6","second",197,"detector.json",("R3",)),
            ("D","combined",228,"consensus.json",PRIMARY))


def stable(row):
    # Include decisions, raw endpoint, metadata, negative controls, source and model charges.
    return {k:v for k,v in row.items() if k not in ("ms","load_ms")}


def compare(parent, group, source, count, receipt, modes):
    target = parent/group/source
    setting = checks._read(target/"settings.json")
    base = "R3" if "R7" in modes else None
    checks._need(setting["receipt"] == receipt and setting["base"] == base and
                 setting["negative"] is bool(base) and
                 tuple(n for n in setting["modes"] if n in PRIMARY) == modes, "wrong baseline")
    stations = sorted(path.parent for path in (parent/group/"sensor").glob("*/sensor.json"))
    actual = sorted(f.stem for f in target.glob("*.json") if f.name != "settings.json")
    checks._need(len(stations)==count and [p.name for p in stations]==actual, "incomplete baseline")
    seen = Counter()
    prior, now = sha256(), sha256()
    for folder in stations:
        doc = checks._read(target/(folder.name+".json"))
        checks._need(doc["identity"] == checks._sha((folder/"sensor.json").read_bytes()+
                     (folder/receipt).read_bytes()), "changed identity")
        old = [r for r in doc["estimates"] if r["mode"] in PRIMARY]
        checks._need(tuple(r["mode"] for r in old)==modes, "changed method order")
        new = infer.infer(folder, list(modes), base=base, negative=bool(base), receipt=receipt)
        checks._need(len(new)==len(old), "incorrect estimate count")
        for earlier, replay in zip(old,new):
            a, b = checks._encode(stable(earlier)), checks._encode(stable(replay))
            prior.update(a+b"\n")
            now.update(b+b"\n")
            if a!=b:
                x,y = stable(earlier),stable(replay)
                diff = sorted(k for k in set(x)|set(y) if k not in x or k not in y or
                              checks._encode(x[k]) != checks._encode(y[k]))
                raise ValueError("changed historical decision %s %s %s %s" %
                                 (source, folder.name, earlier["mode"], diff))
            seen[earlier["mode"]] += 1
    checks._need(prior.digest()==now.digest() and all(seen[m]==count for m in modes), "replay mismatch")
    return dict(source=source, group=group, stations=count, counts=dict(seen),
                old_sha=prior.hexdigest(), new_sha=now.hexdigest())


if __name__=="__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs",type=Path)
    args=parser.parse_args()
    print(json.dumps([compare(args.runs,*row) for row in CAPTURES], sort_keys=True, allow_nan=False))
