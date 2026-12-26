"""Read sealed trial records, reconstruct official exports and audit observability."""
import argparse
import csv
import hashlib
import gzip
import json
import math
from pathlib import Path
import re
import subprocess
import sqlite3
import sys

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0,str(REPO))
from benchmarks.common.state import read, save, lines
from benchmarks.common.results import table, verified, checksum
from benchmarks.uav_on.evaluator import evaluate, export, summarize
from benchmarks.uav_on.dataset import cohort_ids, distance_to_goal, instruction, read_tasks


def require(condition, detail):
    if not condition:
        raise ValueError(str(detail))


def records(path):
    with path.open(encoding="utf-8-sig",newline="") as f:
        return list(csv.DictReader(f))


def official(script,root,rows,dest):
    stdout = subprocess.check_output([sys.executable,"-X","utf8",str(script),"--base_root",str(root)],
                                     encoding="utf8")
    dest.write_text(stdout,encoding="utf8")
    require(int(re.search(r"Total Tasks\s*:\s*(\d+)",stdout)[1])==len(rows),"score count")
    stats=summarize(rows)
    for k,pattern,factor in [("sr",r"\(SR\): ([\d.]+)",100),("osr",r"\(OSR\): ([\d.]+)",100),
                             ("dts",r"All\s+: ([\d.]+)",1),("spl",r"Failure\): ([\d.]+)",100)]:
        require(abs(float(re.search(pattern,stdout)[1])-stats[k]*factor)<.0051,(k,stats))
    return stats


def relative_heading(task):
    x,y,z=task["start_pose"]["start_position"]
    poses=task["pose"]
    if isinstance(poses[0],(float,int)):
        poses=[poses]
    tx,ty,_=min(poses,key=lambda p:math.dist(p,(x,y,z)))
    i,j,k,w=task["start_pose"]["start_quaternionr"]
    theta=math.atan2(2*(w*k+i*j),1-2*(j*j+k*k))
    return (math.degrees(math.atan2(ty-y,tx-x)-theta)+180)%360-180


def checks(folder,job,task,policy,prompts,scans,model,pano=True):
    tag=job["id"]
    result=verified(folder,job)
    require(task==read(folder/"task.json"),tag+" annotation")
    trace=read(folder/"actions.json")
    physical=list(lines(folder/"physical.jsonl"))
    require(len(physical)==len(trace) and physical[0]["error"]<=.5,tag+" reset")
    for act,t in zip(trace[1:],physical[1:]):
        require(act["action"]==t["action"] and act["collision"]==t["hit"] and act["ned"]==t["command"],tag+" trace")
    row,log=evaluate(task,trace,result["reason"])
    require(all(result[k]==v for k,v in row.items()),tag+" score")
    bills=list(lines(folder/"billing.jsonl"))
    require(len(bills)==result["vlm_calls"]<=32,tag+" calls")
    sent_prompts=[]
    for i,b in enumerate(bills,1):
        path=folder/"calls"/("%03d"%i)
        with gzip.open(str(path)+".request.json.gz") as f:
            payload=json.load(f)
        require("headers" not in payload and "Authorization" not in payload,tag+" authorization")
        require(payload["model"]==model and payload["max_tokens"] in (450,650) and
                payload.get("reasoning_effort")=="none" and not payload["stream"],tag+" inference")
        for msg in payload["messages"]:
            if msg["role"]=="user" and isinstance(msg["content"],list):
                sent_prompts.extend(t["text"] for t in msg["content"] if t.get("type")=="text")
        if b["status"]==200:
            require(path.with_suffix(".response.json").is_file(),tag+" response")
    first=None
    confirmed=proposed=0
    previous=""
    rear={r["stamp"]:r for r in lines(folder/"rear.jsonl")} if pano else {}
    cameras=[0,1,2,3,1] if pano else [0,1,2,3]
    sweep=6 if pano else 0
    if not pano:
        require(not (folder/"rear.jsonl").exists(),tag+" unexpected rear capture")
    last=-1
    count=nfeedback=0
    for view in sorted(folder.glob("step-*/views.json"),key=lambda p:p.parent.name):
        step=view.parent
        v=read(view)
        meta=read(step/"scan.json")
        frames=v["frames"]
        captures=meta["captures"]
        require([c["camera"] for c in captures]==cameras and len(frames)==len(cameras),tag+" frame order")
        require(meta["end"]==v["origin"] and v["task"]["subject"]==instruction(task),tag+" origin")
        start=captures[0]["action_index"]
        end=captures[-1]["action_index"]
        require(end-start==sweep and all(a["action"]=="rotl" for a in trace[start+1:end+1]),tag+" turns")
        stamps=[fr["stamp"] for fr in frames]
        require(min(stamps)>last and (not pano or stamps[4]>max(stamps[:4])),tag+" duplicate")
        last=max(stamps)
        for k,fr in enumerate(frames):
            require(fr["id"]=="view%d"%k and fr["depth_type"]=="range",tag+" frame identity")
            for ext in (".jpg",".npz",".png"):
                require((step/(fr["id"]+ext)).stat().st_size>0,tag+" pixels")
        err=(math.degrees(math.pi/2-rear[last]["yaw_ned"]-frames[4]["pose"][3])+180)%360-180 if pano else None
        count+=1
        decision=read(step/"decision.json") if (step/"decision.json").exists() else {}
        proposal=decision.get("decision",{}).get("target")
        if not proposal:
            for receipt in sorted(step.glob("cloud-*.json")):
                try:
                    answer=json.loads(read(receipt).get("reply",""))
                    proposal=(answer[0] if isinstance(answer,list) else answer).get("target")
                except (ValueError,AttributeError,IndexError,TypeError):
                    continue
        recog=read(step/"recognition.json")["response"] if (step/"recognition.json").exists() else {}
        ctx=read(step/"context.json") if (step/"context.json").exists() else {}
        sent=recog.get("next_prompt","")
        received=ctx.get("received_next_prompt","")
        if received:
            require(policy=="D" and received==previous and any(received in s for s in sent_prompts) and
                    any(received in read(p)["prompt"] for p in step.glob("verify-*.json")),tag+" prompt chain")
            nfeedback+=1
        if policy=="D" and recog:
            require(bool(sent),tag+" empty next_prompt")
        if sent or received:
            prompts.append(dict(id=tag,step=step.name,received=received,generated=sent))
        if sent:
            previous=sent
        primary=proposal.get("view") if isinstance(proposal,dict) else None
        verification=(recog.get("target") or {}).get("view")
        if first is None:
            first=primary if primary in range(len(cameras)) else verification
        proposed+=int(primary is not None)
        confirmed+=int(bool(decision.get("target")))
        scans.append(dict(id=tag,step=step.name,rear_error_deg=err,before=start,after=end,
                          review=int(step.name.endswith("review")),proposal_view=primary,verify_view=verification,
                          confirmed=int(bool(decision.get("target")))))
    require(count==result["observations"],tag+" count")
    theta=relative_heading(task)
    distances=[distance_to_goal(i["ned"],task["pose"]) for i in trace]
    inside=min(distances)<=20
    sizes=task["size"]
    usage=[b.get("usage") or {} for b in bills]
    diagnostics=dict(name=task["true_name"],size=sizes.split("(")[0],angle=round(theta,3),
                     direction="front" if abs(theta)<=45 else "rear" if abs(theta)>135 else "side",
                     distance_bin="0-20" if distances[0]<=20 else "20-40" if distances[0]<=40 else
                                  "40-60" if distances[0]<=60 else "60+",
                     closest=min(distances),entered=int(inside),first_view=first,
                     rear_first=int(first==4),sightings=proposed,confirmed=confirmed,
                     feedback=nfeedback,scan_steps=count*sweep,other_turns=result["turns"]-count*sweep,
                     max_position_error=max(x["error"] for x in physical),
                     max_yaw_error=max(abs(x["yaw_error"]) for x in physical),
                     input_tokens=sum(x.get("prompt_tokens",0) for x in usage),
                     output_tokens=sum(x.get("completion_tokens",0) for x in usage),
                     cached=sum((x.get("prompt_tokens_details") or {}).get("cached_tokens",0) for x in usage),
                     cause="success" if result["sr"] else "wrong_stop" if result["reason"]=="stop" else result["reason"])
    return dict(result,**diagnostics),log


def audit(root, data, script, dest, partial=False, supplement=False):
    dest.mkdir(parents=True,exist_ok=True)
    cfg=read(root/"manifest.json")
    mode = "official4" if supplement else "panoramic90"
    expected = set(cohort_ids("cabinlake31")) if supplement else {str(i) for i in range(51)}
    total = 2*len(expected)
    require(cfg["mode"]==mode and cfg["scene"]=="CabinLake" and cfg["seed"]==42
            and cfg["max_actions"]==150 and cfg["call_limit"]==32 and cfg["policies"]==["A","D"],"protocol")
    tasks={str(t["episode_id"]):t for t in read_tasks(data,"CabinLake")}
    rows,scans,prompts=[],[],[]
    ids=set()
    plan={j["id"]:j for j in cfg["jobs"]}
    require(len(plan)==len(cfg["jobs"])==total and len(tasks)==51 and set(cfg["episodes"])==expected
            and len(cfg["episodes"])==len(expected),"task list")
    ordered=[tasks[k] for k in cfg["episodes"]]
    require(hashlib.sha256(json.dumps(ordered,sort_keys=True).encode()).hexdigest()==cfg["tasks_sha256"],
            "input cohort changed")
    if not partial:
        with sqlite3.connect((root/"state.db").resolve().as_uri()+"?mode=ro",uri=True) as db:
            require(db.execute("pragma integrity_check").fetchone()==("ok",),"SQLite integrity")
            state=db.execute("select id, state, success, result from jobs").fetchall()
            require(len(state)==total and all(s=="COMPLETED" and v==json.loads(r)["sr"]
                    for _,s,v,r in state),"unfinished queue")
            active=db.execute("select id from attempts where state='COMPLETED'").fetchall()
            require(len(active)==total and {i[0] for i in active}==set(plan),"duplicate attempt")
            stored={key:json.loads(r) for key,_,_,r in state}
    for line in records(root/"trials.csv"):
        p,ep=line["policy"],line["episode_id"]
        key=line["id"]
        folder=root/line["folder"]
        job=read(folder/"job.json")
        require(all(plan[key][k]==job[k] for k in ("id","episode","policy")) and
                job["episode"]==ep and job["policy"]==p and (p,ep) not in ids,key)
        ids.add((p,ep))
        row,logs=checks(folder,job,tasks[ep],p,prompts,scans,cfg["model"],not supplement)
        if not partial:
            require(all(row[k]==v for k,v in stored[key].items()),key+" database result")
        require(int(line["sr"])==row["sr"] and row["episode_id"]==ep,key+" csv")
        row.update(id=key,policy=p,slot=int(line["slot"]),attempt=int(line["attempt"]),folder=line["folder"],
                   began=float(line["began"]),ended=float(line["ended"]))
        rows.append(row)
        export(dest/"official"/p,"CabinLake",tasks[ep],row,logs)
    if not partial:
        require(ids=={(p,i) for p in "AD" for i in expected},"incomplete")
    table(dest/"episodes.csv",rows)
    table(dest/"scans.csv",scans)
    table(dest/"prompts.csv",prompts)
    stats={"git":cfg["git"],"scorer_sha256":checksum(script),"count":len(rows),
           "annotation_sha256":checksum(data/"valset/CabinLake.json"),"model":cfg["model"]}
    for p in "AD":
        group=[r for r in rows if r["policy"]==p]
        if group:
            stats[p]=official(script,dest/"official"/p,group,dest/(p+"-official.txt"))
    save(dest/"audit.json",stats)
    print(json.dumps(stats,indent=2))
    return rows


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("root",type=Path)
    parser.add_argument("dest",type=Path)
    parser.add_argument("--data",type=Path,default=REPO/"outside/UAV-ON-data")
    parser.add_argument("--scorer",type=Path,default=REPO/"outside/UAV_ON/utils/classify_metric.py")
    parser.add_argument("--partial",action="store_true")
    parser.add_argument("--supplement",action="store_true")
    args=parser.parse_args()
    audit(args.root,args.data,args.scorer,args.dest,args.partial,args.supplement)
