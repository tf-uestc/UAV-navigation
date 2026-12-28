"""Collect a compact audit record from non-scored AirSim smoke trials."""
import hashlib
import json
import math
from pathlib import Path
import sys


def record(folder):
    a, = folder.glob("CabinLake/ego-px4_sitl/B0/legacy/smoke/*/attempt-*")
    facts = json.loads((a.parent/"result.json").read_bytes())
    rows = [json.loads(x) for x in (a/"events.jsonl").read_bytes().splitlines()]
    trace = [json.loads(x) for x in (a/"trajectory.jsonl").read_bytes().splitlines()]
    processes = [json.loads(x) for x in (a/"processes.jsonl").read_bytes().splitlines()]
    ids = json.loads((a/"ports.json").read_bytes())
    bs = [x for x in rows if x["event"]=="spline"]
    milestones = [x for x in rows if x["event"] in ("ground","armed","registered","stationary","spawn_check",
        "map_reset","plan","stream_summary","depth_summary","tracking","finished","survey","planner_status")]
    angles = [x["origin"][3] for x in milestones if x["event"]=="survey"]
    assert facts["stage"]=="smoke" and not facts["scored"] and facts["model_calls"]==0
    assert facts["samples"]==len(trace) and not any(x["collision"] for x in trace)
    assert {"planner","ue","px4","mavros"} <= {x["role"] for x in processes}
    gap = max(y["s"]-x["s"] for x,y in zip(trace,trace[1:]))
    assert gap <= .4 and bs and facts["start_error_m"] <= .5 and facts["yaw_error_deg"] <= 3.
    files=["events.jsonl","trajectory.jsonl","ports.json","processes.jsonl","settings.json"]
    t0=int(a.name.split("-")[1])/1e9
    return dict(id=folder.name, episode=int(a.parent.name), start=t0, duration=max(x["s"] for x in rows), **ids,
                roles=[dict(role=x["role"],pid=x["pid"]) for x in processes],
                manifest=json.loads((a.parent/"manifest.json").read_bytes())["revision"],
                facts=facts, gap=gap, splines=len(bs), events=milestones, collision=0,
                heading_change=math.degrees(math.remainder(angles[-1]-angles[0],math.tau)),
                files={name:hashlib.sha256((a/name).read_bytes()).hexdigest() for name in files},
                path=[[round(y,4) for y in [x["s"], *x["ned"]]] for x in trace])


def main():
    d,out=map(Path,sys.argv[1:3])
    groups=[]
    for group in sys.argv[3:]:
        rows=[record(d/x) for x in group.split(",")]
        ports=[p for x in rows for p in x["ports"].values()]
        assert len(set(ports))==len(ports)
        overlap=min(r["start"]+r["duration"] for r in rows)-max(r["start"] for r in rows)
        assert overlap>0
        groups.append(dict(workers=len(rows),overlap_s=overlap,runs=rows))
    out.write_text(json.dumps(groups,ensure_ascii=False,separators=(",",":")),encoding="utf8")
    print(out.stat().st_size,hashlib.sha256(out.read_bytes()).hexdigest())


if __name__=="__main__":
    main()
