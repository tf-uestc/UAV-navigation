"""EGO-only queue. Phase 2 is locked until the 153 paired B0 outcomes are sealed."""
import argparse
from collections import Counter, deque
import csv
import hashlib
import json
import math
import os
from pathlib import Path
import shutil
import sys
import time

from adapters.airsim.instances import ports
from benchmarks.common.monitor import cpu, resource_sample
from benchmarks.common.scheduler import exclusive
from benchmarks.common.state import Queue, append, read, save
from benchmarks.common.worker import start, stop
from benchmarks.uav_on.continuous import revision, SPEC, planning_sensors, check_fusion
from benchmarks.uav_on.continuous_score import bounded
from benchmarks.uav_on.dataset import read_tasks
from benchmarks.uav_on.wallet import Wallet, MODEL, RESERVE
from .temporary import get

ROOT = Path(__file__).resolve().parents[3]
MODES = dict(A4="legacy", P1="P1-v3", P3="P3-v3")
RULE = ["higher bounded SR", "fewer collisions", "higher bounded SPL",
        "lower API spend", "fewer calls", "A4 then P1 then P3"]


def jobs():
    path = Path(__file__).with_name("ego-plan.csv")
    with path.open(encoding="utf-8-sig", newline="") as f:
        records = list(csv.DictReader(f))
    result = []
    for i,r in enumerate(records):
        phase = 1 if i < 153 else 2
        prompt,b,ep = r["prompt"], r["variant"], r["episode"]
        if not (int(r["index"]) == i+1 and r["scene"] == "CabinLake" and r["views"] == "official4"
                and r["motion"] == "ego" and r["controller"] == "px4_sitl" and int(r["seed"]) == 42
                and int(r["phase"]) == phase and all(float(r[x])==SPEC["budget"][y] for x,y in
                (("wall_s","wall_s"),("distance_m","distance_m"),("max_surveys","surveys"),("max_calls","calls")))):
            raise ValueError("unexpected batch design")
        if phase==1 and prompt in MODES and b=="B0":
            arm=prompt
        elif phase==2 and prompt=="winner_phase_1" and b in ("B1","B9"):
            arm=b
        else:
            raise ValueError("unapproved treatment")
        result.append(dict(id="%s-%02d"%(arm,int(ep)), policy=arm, episode=ep, phase=phase, variant=b))
    if len(result)!=255 or {(r["policy"],r["episode"]) for r in result} != {
            (a,str(i)) for a in [*MODES,"B1","B9"] for i in range(51)}:
        raise ValueError("duplicate or missing paired jobs")
    return result


def select(rows):
    primary = [r for r in rows if r["policy"] in MODES]
    if (len(primary) != 153 or any(r["state"]!="COMPLETED" for r in primary)
            or len({(r["policy"],r["episode"]) for r in primary})!=153):
        raise ValueError("cannot select before 153 completions")
    scores={}
    for p in MODES:
        data=[json.loads(r["result"]) for r in primary if r["policy"]==p]
        if {str(d["episode_id"]) for d in data} != {str(i) for i in range(51)}:
            raise ValueError("incomplete paired arm")
        scores[p]=dict(success=sum(d["bounded_sr"] for d in data),
                       collisions=sum(d["collision"] for d in data),
                       spl=math.fsum(d["bounded_spl"] for d in data)/51,
                       cost_cny=round(math.fsum(d["cost_cny"] for d in data),7),
                       calls=sum(d["vlm_calls"] for d in data))
    def order(p):
        s=scores[p]
        return (-s["success"],s["collisions"],-s["spl"],s["cost_cny"],s["calls"],p)
    return dict(rule=RULE,scores=scores,winner=min(MODES,key=order),
                source=hashlib.sha256("".join(r["result"] for r in primary).encode()).hexdigest())


def proposal(job, winner):
    if job["phase"] in (3,4):
        if job["phase"]==4:
            from tools.experiments.ego_phase4.cohort import assert_job
        else:
            from tools.experiments.ego_phase3.cohort import assert_job
        assert_job(job)
        return MODES[job["prompt"]]
    return MODES[job["policy"] if job["phase"]==1 else winner]


def command(args, job, slot, winner, dest):
    lidar=job["lidar"] if job["phase"] in (3,4) else getattr(args,"lidar",False)
    return [sys.executable,"-u",str(ROOT/"run.py"),"--platform","airsim","--scene","CabinLake",
            "--episode",job["episode"],"--mode","official4","--policy","A","--seed","42",
            "--motion","ego","--controller","px4_sitl","--stage","mission","--variant",job["variant"],
            "--proposal-mode",proposal(job,winner),"--call-limit","32","--model",MODEL,"--port",str(ports(slot)["rpc"]),
            "--data",str(args.data),"--upstream",str(args.upstream),"--ue-bin",str(args.ue_bin),
            "--ue-user","uavsim","--sitl-build",str(args.sitl_build),"--out",str(dest),
            *(["--lidar"] if lidar else [])]


def result_at(dest, job, winner):
    path = dest/"CabinLake/ego-px4_sitl"/job["variant"]/proposal(job,winner)/"mission"/job["episode"]
    return path/"result.json"


def verified(dest, job, winner, rev, sensors):
    path=result_at(dest,job,winner)
    if not path.is_file():
        return None
    manifest=read(path.parent/"manifest.json")
    expected=proposal(job,winner)
    row=read(path)
    if manifest.get("planning_sensors") != sensors or row.get("lidar") is not ("lidar" in sensors):
        raise ValueError("wrong sensor profile for this batch")
    if (manifest["revision"]!=rev or manifest["proposal"]!=expected or manifest["variant"]!=job["variant"]
            or row["episode_id"]!=job["episode"] or row["protocol"]!=SPEC["protocol"]
            or row["samples"]<1 or row["cost_cny"] is None or not row["complete_sampling"]
            or manifest["model"]!=MODEL or row["vlm_calls"]>32 or row["sr"] not in (0,1)):
        raise ValueError("invalid sealed result")
    attempts=list(path.parent.glob("attempt-*"))
    if len(attempts)!=1:
        raise ValueError("unexpected attempts in slot")
    a=attempts[0]
    events=[json.loads(s) for s in (a/"events.jsonl").read_text().splitlines()]
    check_fusion(events, "lidar" in sensors)
    if job["phase"] in (3,4):
        if ("lidar" in sensors)!=job["lidar"] or ("lidar_summary" in row)!=job["lidar"]:
            raise ValueError("crossed sensor assignment")
        if job["lidar"] and row["lidar_summary"]!=next(x for x in events if x["event"]=="lidar_summary"):
            raise ValueError("inconsistent fused scan total")
        gate,=[e for e in events if e["event"]=="heading_gate"]
        registered,=[e for e in events if e["event"]=="registered"]
        if (abs(gate["residual_deg"])>3.0 or registered["transform"]!=[[1,0,0],[0,1,0],[0,0,1]]):
            raise ValueError("wrong map registration")
    if not {"stationary","armed","registered","spawn_check","map_reset","finished"} <= {x["event"] for x in events}:
        raise ValueError("missing SITL milestone")
    if sum(x["event"]=="model" for x in events)!=row["vlm_calls"]:
        raise ValueError("receipt count mismatch")
    files=[path,path.parent/"manifest.json",a/"trajectory.jsonl",a/"events.jsonl",a/"ports.json",
           *sorted(a.glob("step-*/*.json"))]
    hashes={p.relative_to(dest).as_posix():hashlib.sha256(p.read_bytes()).hexdigest() for p in files}
    if (dest/"checksums.json").exists() and read(dest/"checksums.json")!=hashes:
        raise ValueError("altered evidence")
    save(dest/"checksums.json",hashes)
    row.update(bounded(row), arm=job["policy"], proposal=expected, variant=job["variant"],
               id=job["id"], start_error_m=next(e["start_error_m"] for e in events if e["event"]=="spawn_check"))
    row["evidence"]=hashlib.sha256((dest/"checksums.json").read_bytes()).hexdigest()
    return row


def progress(q,wallet,running,cap,winner,stats):
    rows=q.jobs()
    scores={}
    for p in sorted({r["policy"] for r in rows}):
        data=[json.loads(r["result"]) for r in rows if r["policy"]==p and r["state"]=="COMPLETED"]
        scores[p]=dict(n=len(data),success=sum(x["bounded_sr"] for x in data),
                       collision=sum(x["collision"] for x in data))
    s=dict(utc=time.time(), workers=cap,states=dict(Counter(r["state"] for r in rows)),winner=winner,
           active={str(k):[v[0]["id"],round(time.time()-v[0]["began"])] for k,v in running.items()},
           arms=scores,wallet=wallet.status(),resources=stats)
    save(q.root/"progress.json",s)
    save(q.root/"scores.json",[json.loads(r["result"]) for r in rows if r["state"]=="COMPLETED"])
    return s


def launch(a, job, slot, winner):
    dest=a.out/job["folder"]
    dest.mkdir(parents=True)
    save(dest/"job.json",job)
    cmd=command(a,job,slot,winner,dest)
    env=dict(os.environ,UAV_EGO_SLOT=str(slot),UAV_EGO_POOL=str(a.out),UAV_EGO_JOB=job["id"],
             UAV_EGO_WALLET=str(a.wallet),UAV_EGO_SOCKET=str(a.socket),UAV_EGO_DEADLINE=str(a.deadline),
             OPENBLAS_NUM_THREADS="1",OMP_NUM_THREADS="1",PYTHONUNBUFFERED="1")
    for key in ("VLM_API_KEY","UAV_ON_KEY_FILE","DASHSCOPE_API_KEY"):
        env.pop(key,None)
    return start(cmd,dest/"console.log",env=env)


def end(q,job,winner,rev):
    dest=q.root/job["folder"]
    sensors=read(q.root/"manifest.json")["planning_sensors"]
    if job["phase"] in (3,4):
        sensors=sensors[job["policy"]]
    row=verified(dest,job,winner,rev,sensors)
    if row is not None:
        return q.finish(job,result=row),row["reason"]
    log=dest/"console.log"
    if log.exists():
        with log.open("rb") as f:
            f.seek(max(0,log.stat().st_size-4096))
            text=f.read().decode(errors="replace").strip().splitlines()
    else:
        text=[]
    last=text[-1][:210] if text else "no sealed output"
    retry=not any(x in last for x in ("audit the ledger","budget exhausted","model session unavailable",
                                       "price envelope","deadline reached","unaudited","oversize model"))
    return q.finish(job,error=last,retryable=retry,delay=job["n"]*10),last


def freeze(q):
    choice=select(q.jobs())
    target=q.root/"winner.json"
    if target.is_file():
        if read(target)!=choice:
            raise ValueError("phase 1 selection changed")
    else:
        save(target,choice)
        append(q.root/"events.jsonl",event="freeze",winner=choice["winner"])
    return choice["winner"]


def manifest(a):
    if {str(x["episode_id"]) for x in read_tasks(a.data,"CabinLake")}!={str(i) for i in range(51)}:
        raise ValueError("wrong validation scene")
    phase3,phase4=getattr(a,"phase3",False),getattr(a,"phase4",False)
    if phase3 and phase4:
        raise ValueError("choose one cohort")
    if phase3 or phase4:
        if phase4:
            from tools.experiments.ego_phase4 import cohort
            total=72
        else:
            from tools.experiments.ego_phase3 import cohort
            total=60
        if a.limit!=total or a.lidar or (a.out/"winner.json").exists():
            raise ValueError("use the full follow-up matrix and per-row sensors")
        if a.execute:
            cohort.check_carry(a.wallet)
        return dict(protocol=SPEC,model=MODEL,revision=revision(),jobs=cohort.jobs(),phases=[total],
                    scene="CabinLake",views="official4",scheduler="dynamic",wallet=str(a.wallet),
                    modes={arm:MODES[p] for arm,(p,_) in cohort.ARMS.items()},
                    planning_sensors=cohort.profiles(),prior_charges=cohort.PRIOR,
                    cohort_sha256=hashlib.sha256(Path(cohort.__file__).read_bytes().replace(b"\r\n",b"\n")).hexdigest())
    return dict(protocol=SPEC,model=MODEL,revision=revision(),jobs=jobs(),criterion=RULE,
                phases=[153,102],scene="CabinLake",views="official4",scheduler="dynamic",
                wallet=str(a.wallet),modes=MODES,planning_sensors=planning_sensors(a))


def run(a,config,q):
    rev=config["revision"]
    cap=min(q.init(config,a.resume) or a.workers,a.workers)
    plans={r["id"]:r for r in config["jobs"]}
    events=q.root/"events.jsonl"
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
    append(events,event="start",capacity=cap,limit=a.limit,revision=rev)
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
                    for slot in range(cap):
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
            if now>=next_obs:
                stats=resource_sample()
                stamp,usage=time.monotonic(),cpu()
                stats.update(cpu_pct=round(100*(usage-old_cpu)/max(.01,stamp-old_time)/a.cores,2))
                old_time,old_cpu=stamp,usage
                high=(stats.get("temp_c",0)>=85 or stats.get("total_mib",1e9)-stats.get("vram_mib",0)<512
                      or stats["cpu_pct"]>=99)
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


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__)
    for k in ("data","upstream","sitl-build","ue-bin","out","wallet","socket"):
        p.add_argument("--"+k,type=Path,required=True)
    p.add_argument("--deadline",type=int,required=True,help="UTC Unix seconds, including shutdown margin")
    p.add_argument("--workers",type=int,default=3,choices=(1,2,3))
    p.add_argument("--lidar",action="store_true",help="use depth + LiDAR on every EGO worker")
    p.add_argument("--phase4",action="store_true",help="fixed remaining 36 x 2, requires --limit 72")
    p.add_argument("--phase3",action="store_true",help="fixed paired 15 x 4 follow-up, requires --limit 60")
    p.add_argument("--cores",type=int,default=12)
    p.add_argument("--schedule",default="dynamic",choices=["dynamic"])
    p.add_argument("--limit",type=int,default=255)
    p.add_argument("--resume",action="store_true")
    p.add_argument("--execute",action="store_true")
    a=p.parse_args(argv)
    if not 1<=a.limit<=255 or a.cores<1:
        p.error("unauthorized size")
    for key in ("out","wallet","socket","data","upstream","sitl_build","ue_bin"):
        setattr(a,key,getattr(a,key).resolve())
    cfg=manifest(a)
    if not a.execute:
        print(json.dumps(dict(total=len(cfg["jobs"]),phases=cfg["phases"],limit=a.limit,
                              planning_sensors=cfg["planning_sensors"],
                              slots=[ports(i) for i in range(a.workers)],revision=cfg["revision"],
                              example=command(a,cfg["jobs"][0],0,None,a.out))))
        return 0
    if sys.platform!="linux" or not time.time()+1190 < a.deadline <= time.time()+48*3600:
        p.error("Linux and a valid compute window required")
    if a.wallet.parent!=a.out:
        p.error("use the run-wide wallet inside the output directory")
    if (a.out/"state.db").exists() and not a.wallet.exists():
        raise RuntimeError("recover the existing ledger first")
    with exclusive(a.out):
        q=Queue(a.out)
        try:
            return run(a,cfg,q)
        finally:
            q.close()


if __name__=="__main__":
    raise SystemExit(main())
