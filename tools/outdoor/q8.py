"""Frozen offline Q8 from the exact six per-station Q2 receipts. No API calls."""
import argparse
from collections import Counter
from hashlib import sha256
import json
from pathlib import Path

from navigation_core.outdoor import extent
from navigation_core.storage import write_json
from . import consensus


def digest(raw):
    return sha256(raw).hexdigest()


def aggregate(folder):
    raw = (folder/"consensus.json").read_bytes()
    old = json.loads(raw)
    if old != consensus.aggregate(folder):
        raise ValueError("original Q2 receipts changed")
    inputs = [(folder/name).read_bytes() for name in consensus.ORDER]
    for raw_input, name, proof in zip(inputs,consensus.ORDER,old["components"]):
        if proof["path"] != name or proof["sha256"] != digest(raw_input):
            raise ValueError("different component archive")
    outcome = extent.rerank(old["box"],old["selected"],[json.loads(x) for x in inputs])
    use = outcome["selected"]
    group = outcome["evidence"].get(use)
    value = dict(old, kind=extent.VERSION, original_sha=digest(raw),
                 original_digest=old["digest"], original_selected=old["selected"], **outcome)
    value["status"] = old["status"] if outcome["box"] is None else "ok"
    value["support"] = (group["strong"]+group["weak"]) if group else old["support"]
    value["vote"] = group["score"] if group else None
    value.pop("digest")
    value["digest"] = digest(json.dumps(value,sort_keys=True,separators=(",",":"),
                                        allow_nan=False).encode())
    return value


def run(sensor, consensus_sha, verify=False):
    if sensor.name != "sensor":
        raise ValueError("expected sensor input directory")
    folders = [p.parent for p in sorted(sensor.glob("*/sensor.json"))]
    frames = [aggregate(f) for f in folders]
    lines = "".join(f"{row['original_sha']}  sensor/{f.name}/consensus.json\n"
                    for row,f in zip(frames,folders))
    if not frames or digest(lines.encode()) != consensus_sha:
        raise ValueError("unregistered source stream")
    result = sha256()
    for f,row in zip(folders,frames):
        file = f/"q8.json"
        if not file.exists() and not verify:
            write_json(file,row)
        raw = file.read_bytes()
        if json.loads(raw) != row:
            raise ValueError("archived Q8 output changed")
        result.update(raw)
    return dict(count=len(frames),source=consensus_sha,output_sha=result.hexdigest(),
                decisions=Counter(row["change"] for row in frames),
                method_cny=sum(round(row["cost_cny"]*1e7) for row in frames)/1e7,
                method_s=sum(row["elapsed_s"] for row in frames),
                additional_bills=0)


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("sensor",type=Path)
    cli.add_argument("--consensus-sha",required=True)
    cli.add_argument("--verify",action="store_true")
    print(json.dumps(run(**vars(cli.parse_args())),sort_keys=True))
