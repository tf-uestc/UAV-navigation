"""Admission-only refinement for a saturated three-slot simulator host.

This file is deliberately outside the sealed flight package. Its run loop is
the original controller with three audited changes: record both launcher hashes,
avoid counting cooling local ports as failed trials, and ignore repeat CPU
pressure while excess workers are finishing.
GPU temperature, memory pressure, infrastructure safeguards and billing never
inherit that exception. The source equivalence test protects every other line.
"""
from collections import deque
import hashlib
import json
from pathlib import Path
import shutil
import socket
import sys
import time

from adapters.airsim.instances import ports
from tools.experiments.ego_support import ready
from tools.experiments.continuous import full
from tools.experiments.continuous.full import (append, Wallet, RESERVE, end, freeze, get, launch,
    progress, resource_sample, cpu, stop)

SHA=hashlib.sha256(Path(__file__).read_bytes().replace(b"\r\n",b"\n")).hexdigest()


def saturated(cpu_pct,active,cap):
    # Do not demote 2 to 1 based on a workload still running three processes.
    return active<=cap and cpu_pct>=99


def busy(slot):
    """Check the same local addresses as the simulator before charging an attempt."""
    for name,p in ports(slot).items():
        kind=socket.SOCK_STREAM if name in ("rpc","sim_tcp","ros") else socket.SOCK_DGRAM
        with socket.socket(type=kind) as probe:
            if kind==socket.SOCK_STREAM:
                probe.setsockopt(socket.SOL_SOCKET,socket.SO_REUSEADDR,1)
            try:
                probe.bind(("127.0.0.1",p))
            except OSError:
                return name
    return None


class PortGate:
    def __init__(self):
        self.since={}

    def candidates(self,cap,active,now,events):
        for slot in range(cap):
            if slot in active:
                continue
            blocked=busy(slot)
            if blocked is not None:
                if slot not in self.since:
                    self.since[slot]=now
                    append(events,event="port_wait",slot=slot,service=blocked)
                continue
            if slot in self.since:
                append(events,event="port_free",slot=slot,wait_s=now-self.since.pop(slot))
            yield slot

    def stalled(self,cap,now):
        return all(now-self.since.get(i,now)>180 for i in range(cap))


def run(a,config,q):
    rev=config["revision"]
    cap=min(q.init(config,a.resume) or a.workers,a.workers)
    plans={r["id"]:r for r in config["jobs"]}
    events=q.root/"events.jsonl"
    gate=PortGate()
    wallet=Wallet(a.wallet)
    running={}
    errors=deque(maxlen=6)
    cold=next_obs=pressure=stable=0
    changed_at=time.time()
    winner=None
    desired=min(a.limit,153)
    draining=None
    stats={}
    old_time,old_cpu=time.monotonic(),cpu()
    if (q.root/"winner.json").exists():
        winner=freeze(q)
        desired=a.limit
    for job in q.jobs():
        if job["state"]=="RUNNING":
            job.update(plans[job["id"]])
            state,cause=end(q,job,winner,rev)
            append(events,event="recover",id=job["id"],state=state,reason=cause)
    append(events,event="start",capacity=cap,limit=a.limit,revision=rev,
           dispatcher_sha256=SHA,adapter_sha256=ready.SHA)
    try:
        while True:
            now=time.time()
            for slot,(job,proc) in list(running.items()):
                if proc.poll() is None:
                    if now-job["began"]>1180:
                        stop(proc)
                    elif now-job["heartbeat"]>5:
                        q.beat(job)
                        job["heartbeat"]=now
                    continue
                state,cause=end(q,job,winner,rev)
                append(events,event="finish",job=job["id"],n=job["n"],slot=slot,state=state,reason=cause)
                del running[slot]
                errors.append(state!="COMPLETED")
                stable=stable+1 if state=="COMPLETED" else 0
                if state=="BLOCKED":
                    draining="inspection required"
                if sum(errors)>=2 and state!="COMPLETED":
                    if cap>1:
                        cap-=1
                        changed_at=now
                        q.db.execute("update config set capacity=?",(cap,))
                        append(events,event="decrease",capacity=cap,reason="repeated infrastructure failure")
                    else:
                        draining="infrastructure inspection"
                    errors.clear()
                next_obs=0
            rows=q.jobs()
            waiting=[r for r in rows[:desired] if r["state"] in ("PENDING","RETRYING")]
            if not running and not waiting:
                if any(r["state"]!="COMPLETED" for r in rows[:desired]):
                    draining="incomplete attempts"
                elif desired==153 and winner is None:
                    winner=freeze(q)
                    desired=a.limit
                    if desired>153:
                        continue
                if not draining:
                    break
            meter=wallet.status()
            if (q.root/"drain").exists() or now+1190 >= a.deadline:
                draining="drain requested or time limit"
            if meter["remaining_units"]<RESERVE or meter["unknown"]:
                draining="budget or billing stop"
            if shutil.disk_usage(q.root).free<2*1024**3:
                draining="disk reserve"
            if not draining and waiting and len(running)<cap and now>=cold:
                try:
                    get(a.socket,wait=1)
                except RuntimeError:
                    if not running:
                        draining="model session unavailable"
                else:
                    for slot in gate.candidates(cap,running,now,events):
                        if slot in running:
                            continue
                        job=q.claim(slot,cap,desired)
                        if job:
                            job.update(plans[job["id"]])
                            proc=launch(a,job,slot,winner)
                            running[slot]=(job,proc)
                            append(events,event="claim",slot=slot,job=job["id"],n=job["n"],pid=proc.pid)
                            cold=now+4
                            next_obs=0
                        break
                    if not running and gate.stalled(cap,now):
                        draining="local simulator sockets still busy"
            if now>=next_obs:
                stats=resource_sample()
                stamp,usage=time.monotonic(),cpu()
                stats.update(cpu_pct=round(100*(usage-old_cpu)/max(.01,stamp-old_time)/a.cores,2))
                old_time,old_cpu=stamp,usage
                high=(stats.get("temp_c",0)>=85 or stats.get("total_mib",1e9)-stats.get("vram_mib",0)<512
                      or saturated(stats["cpu_pct"],len(running),cap))
                pressure=pressure+1 if high else 0
                if pressure>=6 and cap>1:
                    cap-=1
                    pressure=0
                    stable=0
                    changed_at=now
                    q.db.execute("update config set capacity=?",(cap,))
                    append(events,event="decrease",capacity=cap,reason="sustained resource pressure")
                elif (cap<a.workers and stable>=4 and now-changed_at>300 and not draining and
                      stats.get("temp_c",99)<80 and stats.get("gpu_pct",100)<86 and
                      stats.get("total_mib",0)-stats.get("vram_mib",0)>2400 and stats["cpu_pct"]<82):
                    cap+=1
                    changed_at=now
                    stable=0
                    errors.clear()
                    q.db.execute("update config set capacity=?",(cap,))
                    append(events,event="increase",capacity=cap,reason="four completions and resource headroom")
                s=progress(q,wallet,running,cap,winner,stats)
                append(q.root/"samples.jsonl",**s)
                next_obs=now+12
            if draining and not running:
                break
            time.sleep(.7)
        s=progress(q,wallet,running,cap,winner,stats)
        append(events,event="end",reason=draining or "finished",states=s["states"])
        print(json.dumps(s))
        return 2 if draining else 0
    finally:
        for _,proc in running.values():
            stop(proc)


def main(args):
    original=full.run
    full.run=run
    try:
        return ready.controller(args)
    finally:
        full.run=original


if __name__=="__main__":
    raise SystemExit(main(sys.argv[1:]))
