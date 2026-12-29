"""Isolated unscored preflight for delayed stabilization and raised launch sites.

The sealed flight program and the scheduler stay unchanged. A small, separately
hashed process entry point runs the very same stationary inspection and waits
on the ground before handing off to the unmodified takeoff and scoring code.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import sqlite3
import sys
import time

from benchmarks.common.scheduler import exclusive
from benchmarks.common.state import Queue, append, read
from benchmarks.uav_on.continuous import revision
from tools.experiments.continuous import full
from tools.experiments.ego_support import surface

HERE=Path(__file__).resolve()
MODULE="tools.experiments.ego_support.ready"
SHA=hashlib.sha256(HERE.read_bytes().replace(b"\r\n",b"\n")).hexdigest()
START=("simulated preflight denied","simulator API not ready","SITL origin did not settle",
       "world start mismatch","start height unavailable","recent contact during setup",
       "simulated takeoff","unexpected change during simulated preflight")
SAFE_RETRY=START+("model session unavailable","lost loopback simulator link","busy simulator port",
    "telemetry disconnected or stale","planning camera failed","missing loopback","stale planning sensor",
    "no valid fresh observation","owned simulator process exited","trajectory sampler stalled",
    "evaluation telemetry failed","RPC","Request timed out","MAVROS odometry missing",
    "SITL lost offboard control","clock mismatch","SITL command stream","did not open the PX4 TCP",
    "no initial sample","SITL arm state lost","missing renderer","no sealed output")


def admission(root,job):
    db=sqlite3.connect((root/"state.db").resolve().as_uri()+"?mode=ro",uri=True)
    try:
        records=list(db.execute("""SELECT a.reason FROM attempts AS a JOIN jobs AS j ON j.id=a.id
            WHERE j.episode=? and a.state='INFRA_ERROR'""",(job["episode"],)))
    finally:
        db.close()
    if any(any(t in (r or "") for t in START) for r, in records):
        return 36
    return 0


def extended(cmd,delay):
    if not delay:
        return cmd
    if Path(cmd[2]).name!="run.py" or cmd[1]!="-u" or delay not in (10,36):
        raise ValueError("unexpected launch")
    return [*cmd[:2],"-m",MODULE,"flight",str(delay),*cmd[3:]]


def controller(args):
    original=full.command
    def cmd(a,job,slot,winner,dest):
        base=original(a,job,slot,winner,dest)
        if not a.execute:
            return base
        site=surface.launch(int(job["episode"]))
        delay=max(admission(a.out,job),10 if site else 0)
        append(a.out/"events.jsonl",event="admission",job=job["id"],slot=slot,
               delay_s=delay,adapter_sha256=SHA,site=site,surface_sha256=surface.SHA)
        return extended(base,delay)
    full.command=cmd
    try:
        return full.main(args)
    finally:
        full.command=original


def worker(args):
    from adapters.airsim import stack
    from benchmarks.uav_on import session
    from run import main
    if args[0] not in ("10","36") or not os.environ.get("UAV_EGO_POOL") or not os.environ.get("UAV_EGO_JOB"):
        raise ValueError("only a dedicated queue worker")
    delay=int(args[0])
    site=surface.launch(int(args[args.index("--episode")+1]))
    if delay==10 and not site:
        raise ValueError("missing elevated launch site")
    base=session.Motion
    original=stack.profile
    class ExtraSettling(base):
        def stationary(self):
            super().stationary()
            if not self.telemetry or not self.planner or self.airborne or self.stack.args.stage!="mission":
                raise ValueError("requires a stationary simulation")
            self.log("startup_extension",seconds=delay,adapter_sha256=SHA)
            for _ in range(delay):
                time.sleep(1.)
                self.check()
                if self.telemetry.link[1].armed:
                    raise RuntimeError("unexpected active session")
            self.log("startup_ready",local=self.local()[0].tolist())
    if site:
        stack.profile=surface.profile(original,site)
        session.Motion=surface.before_registration(ExtraSettling,site)
    else:
        session.Motion=ExtraSettling
    try:
        return main(args[1:])
    finally:
        session.Motion=base
        stack.profile=original


def pre_recording_failure(reason,directory):
    """A scored planning failure never qualifies for administrative recovery."""
    if not reason or not directory.is_dir():
        return False
    if any(directory.rglob("result.json")):
        return False
    if any(x in reason for x in SAFE_RETRY):
        return True
    if not any(x in reason for x in ("NoPlan: unstable_hold","invalid benchmark launch clearance",
            "initial hover","unstable stationary timebase or pose")):
        return False
    if any(directory.rglob("trajectory.jsonl")) or any(directory.rglob("cloud-*.json")):
        return False
    for path in directory.rglob("events.jsonl"):
        if any(json.loads(r)["event"] in ("spawn_check","model","finished") for r in path.read_bytes().splitlines()):
            return False
    return True


def recover(root,retry,release,cap):
    """Administrative operation while stopped. Never overwrite a scored or rejected flight."""
    if not (root/"state.db").is_file() or not (root/"wallet.db").is_file():
        raise FileNotFoundError("missing run or ledger")
    with exclusive(root):
        q=Queue(root)
        try:
            cfg=read(root/"manifest.json")
            if cfg.get("phases") in ([60],[72]):
                if cfg["phases"]==[72]:
                    from tools.experiments.ego_phase4 import cohort
                else:
                    from tools.experiments.ego_phase3 import cohort
                cohort.check_carry(root/"wallet.db")
                expected=cohort.jobs()
            else:
                expected=full.jobs()
            if cfg["revision"]!=revision() or cfg["jobs"]!=expected:
                raise ValueError("code or schedule changed")
            status=full.Wallet(root/"wallet.db").status()
            if status["unknown"] or status["pending"] or status["remaining_units"]<full.RESERVE:
                raise ValueError("inspect outstanding invoices first")
            jobs={j["id"]:j for j in q.jobs()}
            if any(x["state"]=="RUNNING" for x in jobs.values()):
                raise ValueError("active run")
            if not set(retry+release)<=set(jobs):
                raise ValueError("unrecognized job")
            for key in retry:
                j=jobs[key]
                directory=root/j["folder"]
                if (j["state"] not in ("INFRA_ERROR","BLOCKED") or
                    j["success"] is not None or not pre_recording_failure(j["reason"],directory)):
                    raise ValueError("ineligible retry "+key)
            with q.atomic():
                for key in retry:
                    q.db.execute("update jobs set state='RETRYING',retry_after=0 where id=?",(key,))
                for key in release:
                    q.db.execute("update jobs set retry_after=0 where id=? and state in ('PENDING','RETRYING')",(key,))
                if cap:
                    q.db.execute("update config set capacity=?",(cap,))
            append(root/"events.jsonl",event="ops_recover",retry=retry,release=release,cap=cap,
                   adapter_sha256=SHA,prior={k:jobs[k]["reason"] for k in retry})
            print("preflight",len(retry),len(release),cap,SHA)
        finally:
            q.close()


def main(args):
    if args[0]=="controller":
        return controller(args[1:])
    if args[0]=="flight":
        return worker(args[1:])
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("action",choices=["recover"])
    p.add_argument("root",type=Path)
    p.add_argument("--retry",nargs="*",default=[])
    p.add_argument("--release",nargs="*",default=[])
    p.add_argument("--cap",type=int,choices=(1,2,3))
    a=p.parse_args(args)
    recover(a.root.resolve(),a.retry,a.release,a.cap)


if __name__=="__main__":
    raise SystemExit(main(sys.argv[1:]))
