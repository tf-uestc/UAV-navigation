"""Collect all pre-score diagnostics including failed starts without shipping runtime logs."""
import argparse
import hashlib
import json
from pathlib import Path
import re


def parse(folder, name):
    path=folder/name
    attempts=list(path.glob("CabinLake/*/*/*/smoke/*/attempt-*"))
    if len(attempts)>1:
        raise ValueError("a smoke test cannot contain two attempts")
    a=attempts[0] if attempts else path
    def read(p):
        return json.loads(p.read_bytes()) if p.is_file() else {}
    def rows(p):
        return [json.loads(l) for l in p.read_bytes().splitlines()] if p.is_file() else []
    result=read(a.parent/"result.json" if attempts else a/"probe-result.json")
    config=read(a/"settings.json").get("Vehicles",{}).get("Drone_1",{}).get("Sensors",{})
    e=rows(a/"events.jsonl")
    trace=rows(a/"trajectory.jsonl")
    if result.get("scored") or result.get("model_calls") or any(r["event"]=="model" for r in e):
        raise ValueError("unexpected scored or paid smoke test")
    pps=config.get("ego_lidar",{}).get("PointsPerSecond")
    profile=read(a/"probe.json")
    rev=read(a.parent/"manifest.json").get("revision") if attempts else None
    last=(folder/"logs"/(name+".log")).read_bytes().splitlines()
    msg=last[-1].decode(errors="replace") if last else ""
    ok=bool(result.get("passed",result.get("stage")=="smoke" and result.get("scored") is False))
    reason=None
    if not ok:
        names=("unknown_trajectory","tracking_divergence","goal_too_close","dedicated simulation host",
               "dedicated idle simulator","no valid fresh observation","failed smoke checks",
               "lost loopback simulator link","telemetry disconnected or stale","busy simulator port")
        reason=next((v for v in names if v in msg),"other")
        if (a/"ue.log").is_file() and b"VK_ERROR_DEVICE_LOST" in (a/"ue.log").read_bytes():
            reason="VK_ERROR_DEVICE_LOST"
    history={v["event"]:v for v in e}
    first=history.get("spawn_check",{}).get("s")
    def factor(t):
        if len(t)<2 or t[-1]["s"]<=t[0]["s"]:
            return None
        return (t[-1]["sim_ns"]-t[0]["sim_ns"])/1e9/(t[-1]["s"]-t[0]["s"])
    legs=[]
    if first is not None:
        for row in [v for v in e if v["event"]=="spline"]:
            t=row["s"]-first
            records=[v for v in trace if t<=v["s"]<=t+row["samples"][-1][0]]
            legs.append(dict(samples=len(records),goal=row["goal"],rtf=factor(records)))
    evidence={n:hashlib.sha256((a/n).read_bytes()).hexdigest()
              for n in ("events.jsonl","trajectory.jsonl","settings.json","ports.json","probe-result.json")
              if (a/n).is_file()}
    return dict(run=name,passed=ok,reason=reason,revision=rev,executed=bool(e),scored=False,calls=0,
                lidar=bool(pps) if config else profile.get("lidar"),pps=pps,
                rtf=factor(trace),samples=len(trace),collision=any(r["collision"] for r in trace),
                legs=legs,checks=result.get("checks"),world_return_m=result.get("simulated_return_m"),
                estimate_return_m=result.get("estimated_return_m"),errors_deg=result.get("yaw_errors_deg"),
                gaps=result.get("leg_gaps_m"),hashes=evidence,
                events=[v for v in e if v["event"] in ("depth_summary","lidar_preflight","lidar_ready",
                    "lidar_summary","stream_summary","map_reset","heading_gate","finished","spawn_check")])


def export(base,dest):
    names=sorted(p.stem for p in (base/"logs").glob("*.log")
                 if re.fullmatch(r"s[0-9]{2}|mx[0-9]{2}-[0-2]",p.stem))
    trials=[parse(base,n) for n in names]
    with dest.open("x",encoding="utf8") as handle:
        json.dump(trials,handle,separators=(",",":"),allow_nan=False)
    print(len(trials),dest.stat().st_size,hashlib.sha256(dest.read_bytes()).hexdigest())
    print("passed",[r["run"] for r in trials if r["passed"]])


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("base",type=Path)
    p.add_argument("dest",type=Path)
    args=p.parse_args()
    export(args.base,args.dest)
