"""Read-only classification of incomplete AirSim trials after the scheduler has stopped.

Export only audit fields. No raw simulator text, prompts, pixels or process settings.
"""
from collections import Counter
from contextlib import closing
import argparse
import hashlib
import json
from pathlib import Path
import re
import sqlite3


def inspect(root,attempt):
    k=attempt["id"]
    if not re.fullmatch("[FL][13]-[0-9]{2}",k) or attempt["folder"]!="raw/%s/try-%02d"%(k,attempt["n"]):
        raise ValueError("unexpected interrupted trial path")
    base=root/attempt["folder"]
    if not base.is_dir() or root.resolve() not in base.resolve().parents or any(base.rglob("result.json")):
        raise ValueError("missing or scored attempt")
    markers=("VK_ERROR_DEVICE_LOST","Preflight Fail","VulkanRHI::vkQueueSubmit")
    seen=set()
    for f in base.glob("CabinLake/*/*/*/mission/*/attempt-*/ue.log"):
        with f.open("rb") as source:
            for line in source:
                for tok in markers:
                    if tok.encode() in line:
                        seen.add(tok)
    counts=Counter()
    files=list(base.glob("CabinLake/*/*/*/mission/*/attempt-*/events.jsonl"))
    if len(files)>1:
        raise ValueError("ambiguous attempt")
    if files:
        with files[0].open("rb") as stream:
            for line in stream:
                if line.endswith(b"\n"):
                    counts[json.loads(line)["event"]]+=1
    if "VK_ERROR_DEVICE_LOST" in seen:
        label="vulkan_device_lost"
    else:
        msg=attempt["reason"] or ""
        label=next((key for text,key in (
             ("no valid fresh observation","survey_unavailable"),("stale planning sensor","depth_timeout"),
             ("planning camera failed","depth_failure"),("simulated preflight","preflight"),
             ("planning LiDAR","lidar"),("LiDAR","lidar"),("loopback simulator","link"),
             ("telemetry","telemetry"),("model session","credential_session"),("RPC","rpc"),
             ("MAVROS","odometry"),("clock","clock"),("simulator port","port"),
             ("stationary","stationary"),("unstable_hold","preflight_hold"),("takeoff","takeoff"),
             ("simulator process","process"),("motion","motion"),("trajectory sampler","sampler"),
             ("API","rpc")) if text in msg),"other")
    return dict(id=k,n=attempt["n"],slot=attempt["slot"],category=label,
                elapsed=attempt["duration"],armed=bool(counts["armed"]),scoring=bool(counts["spawn_check"]),
                plans=counts["plan"],requests=counts["model"],finished=bool(counts["finished"]),
                vk_submit="VulkanRHI::vkQueueSubmit" in seen,depth_drops=counts["depth_drop"])


def export(root,out,total=60):
    with closing(sqlite3.connect((root/"state.db").resolve().as_uri()+"?mode=ro",uri=True)) as db:
        db.row_factory=sqlite3.Row
        if db.execute("select count(*) from jobs where state='COMPLETED'").fetchone()[0]!=total:
            raise ValueError("finish the experiment first")
        incomplete=[inspect(root,dict(x)) for x in db.execute(
                     "select * from attempts where state!='COMPLETED' order by began")]
    with out.open("x",encoding="utf8") as f:
        json.dump(incomplete,f,separators=(",",":"),allow_nan=False)
    print(len(incomplete),Counter(x["category"] for x in incomplete))
    print(out.stat().st_size,hashlib.sha256(out.read_bytes()).hexdigest())


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("root",type=Path)
    p.add_argument("dest",type=Path)
    p.add_argument("--total",type=int,choices=(60,72),default=60)
    args=p.parse_args()
    export(args.root,args.dest,args.total)
