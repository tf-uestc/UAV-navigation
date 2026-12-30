"""Evaluation-only exclusion polygons for previous development video flights.

Use the commanded leg and the measured approach including aborted recordings.
Nothing in this tool is imported by a controller or a detector.
"""
import argparse
from hashlib import sha256
import json
from pathlib import Path
import math


def canonical(obj):
    return json.dumps(obj, sort_keys=True, ensure_ascii=True, allow_nan=False,
                      separators=(",",":")).encode("ascii")


def point(v):
    if not isinstance(v, list) or len(v) != 3 or not all(type(x) in (float,int) and math.isfinite(x) for x in v):
        raise ValueError("invalid coordinates")
    return v


def geometry(directory):
    files = {}
    def read(name):
        raw = (directory/name).read_bytes()
        files[name] = sha256(raw).hexdigest()
        return raw
    command = json.loads(read("route.json"))
    meta = json.loads(read("attempt.json"))
    if (command.get("kind") != "video" or command.get("split") != "D" or
            meta.get("run_id") != directory.name or meta.get("route_id") != command.get("id") or
            not meta.get("ended_ns") or command["vertices"]):
        raise ValueError("expected a closed development recording")
    start = point(command["start_enu"])
    rows = [json.loads(j) for j in read("events.jsonl").splitlines()]
    launches = [j["vertices"] for j in rows if j["event"]=="flight_begin"]
    if len(launches)>1 or (not launches and meta.get("complete")):
        raise ValueError("ambiguous video flight")
    planned = [point(x) for x in launches[0]] if launches else []
    output = [dict(id=directory.name+"-requested", kind="exclusion", split="D",
                   start_enu=start, vertices=planned or [start])]
    track = directory/"trajectory.jsonl"
    if track.is_file():
        measured=[]
        for record in read(track.name).splitlines():
            n,e,d = point(json.loads(record)["ned"])
            measured.append([e,n,-d])
        if not measured:
            raise ValueError("empty track")
        output.append(dict(id=directory.name+"-measured", kind="exclusion", split="D",
                           start_enu=start, vertices=measured))
    elif launches:
        raise ValueError("a flown recording needs its measured trajectory")
    return output, files


def run(dirs, out):
    if not dirs or len({d.name for d in dirs}) != len(dirs):
        raise ValueError("expected unique recording names")
    rows=[]
    hashes={}
    for path in sorted(dirs, key=lambda d:d.name):
        values, hashes[path.name] = geometry(path)
        rows.extend(values)
    payload=canonical(rows)
    result=dict(inputs=hashes, sequences=len(rows),
                vertices=sum(len(r["vertices"]) for r in rows),
                manifest_sha=sha256(payload).hexdigest())
    out.mkdir(parents=True,exist_ok=False)
    (out/"manifest.json").write_bytes(payload)
    (out/"bindings.json").write_bytes(canonical(result))
    return result


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("dirs", type=Path, nargs="+")
    parser.add_argument("--out", type=Path, required=True)
    print(json.dumps(run(**vars(parser.parse_args())), sort_keys=True))
