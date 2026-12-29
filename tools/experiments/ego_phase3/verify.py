"""Independent, offline replay of the 15 x 4 follow-up. No simulator or network access."""
from collections import Counter
from pathlib import Path
import csv
import json
import lzma

from benchmarks.common.state import digest
from benchmarks.uav_on.continuous import check_fusion, SPEC, revision
from benchmarks.uav_on.dataset import instruction, read_tasks
from benchmarks.uav_on.wallet import CAP, MODEL, RESERVE
from navigation_core.perception import prompt_decision as treatment
from tools.experiments.continuous.full import MODES
from tools.experiments.ego_report.aggregate import timeline
from tools.experiments.ego_report.audit import (bill, check_score, close, interrupted_bills, lines,
                                                query, read, require, sha, sources)
from tools.experiments.ego_report.evidence import file_hash
from . import cohort


FLIGHT="03aa6ecf3fe9084b2671af54e66a92b4df82b27f7240211aca3423153cd8234c"
COMMISSION="009eaac2da577f987d209ea84282ecbe708695354cc001175d1f906d3c40bb4e"
HISTORY={"trials.csv":"50c5f25dfd65e73dfac7fbd315cac39591e3b1a597e8144e212d938d914ad9a4",
         "dataset.json":"27eb1c2545635762ea250b665d44ad6366a5f2b1cee757b894aa456d3025f15a"}


def check_prior(earlier,protocol):
    for name,h in HISTORY.items():
        require(file_hash(earlier/name)==h,"earlier results changed: "+name)
    chosen=cohort.selection(earlier/"trials.csv")
    for name,expected in (("selection",chosen),("queue",cohort.jobs())):
        with (protocol/(name+".csv")).open(encoding="utf-8-sig",newline="") as f:
            require(list(csv.DictReader(f))==[{k:str(v) for k,v in row.items()} for row in expected],
                    "frozen protocol changed")
    old=read(earlier/"dataset.json")
    prior=[r for r in old["rows"] if r["episode"] in cohort.TASKS and r["arm"] in ("P1","P3")]
    require(len(prior)==30 and len({r["job_id"] for r in prior})==30,"missing historical trial")
    return chosen,old,prior


def check_smoke(archive):
    require(file_hash(archive)==COMMISSION,"commissioning package changed")
    record=json.loads(lzma.decompress(archive.read_bytes()))
    evidence={r["run"]:r for r in record["diagnostics"]}
    require(len(evidence)==len(record["diagnostics"])==38 and
            all(not r["scored"] and not r["calls"] for r in evidence.values()),"diagnostic cohort")
    for key in ("s11","s12","s13","s14"):
        d=evidence[key]
        require(d["passed"] and all(d["checks"].values()) and not d["collision"] and
                len(d["gaps"])==6 and max(d["gaps"])<=.25 and d["world_return_m"]<=.5 and
                max(map(abs,d["errors_deg"]))<=3,"closed-loop test")
        check_fusion(d["events"],key!="s12")
    require(evidence["s14"]["pps"]==37500,"wrong scan density in final probe")
    require([g["workers"] for g in record["groups"]]==[1,2,3,3],"commissioning counts")
    for group in record["groups"]:
        runs=group["runs"]
        ports=[v for x in runs for v in x["ports"].values()]
        require(len(ports)==len(set(ports)) and group["overlap_s"]>0 and
                group["workers"]==len(runs),"non-isolated smoke trial")
        for x in runs:
            v=evidence[x["id"]]
            require(x["facts"]["samples"]==len(x["path"])==v["samples"] and not v["collision"]
                    and v["passed"] and x["gap"]<=.4 and x["splines"]>=2
                    and abs(abs(x["heading_change"])-90.)<=4.,"invalid smoke trajectory")
            require({"ue","px4","mavros","planner"}<={i["role"] for i in x["roles"]},"missing role")
            if len(runs)>1:
                require(x["manifest"]==FLIGHT and v["pps"] in (None,37500),"wrong commissioning code")
            check_fusion(v["events"],bool(v["pps"]))
    return record["diagnostics"]


def verify_manifest(manifest, design=cohort, flight=FLIGHT):
    prog=Path(design.__file__).read_bytes().replace(b"\r\n",b"\n")
    expected=dict(protocol=SPEC,model=MODEL,revision=flight,jobs=design.jobs(),phases=[len(design.jobs())],
                  scene="CabinLake",views="official4",scheduler="dynamic",
                  modes={k:MODES[p] for k,(p,_) in design.ARMS.items()},
                  planning_sensors=design.profiles(),prior_charges=design.PRIOR,cohort_sha256=sha(prog))
    require(revision()==flight,"checkout does not match sealed flight")
    require({k:v for k,v in manifest.items() if k!="wallet"}==expected,"protocol mismatch")


def verify_batch(root,annotations,design=cohort,flight=FLIGHT):
    db=root/"state.db"
    manifest=read(root/"manifest.json")
    verify_manifest(manifest,design,flight)
    cfg,=query(db,"select * from config")
    require(cfg["fingerprint"]==digest(manifest),"configuration fingerprint")
    jobs=query(db,"select * from jobs order by seq")
    attempts=query(db,"select * from attempts order by began")
    expect=design.jobs()
    require(len(jobs)==len(expect)==len(design.TASKS)*len(design.ARMS) and all(r["state"]=="COMPLETED" and r["seq"]==i and
            all(r[k]==expect[i][k] for k in ("id","policy","episode")) for i,r in enumerate(jobs)),
            "incomplete matrix or order changed")
    receipts=[json.loads(j["result"]) for j in jobs]
    require(receipts==read(root/"scores.json") and not (root/"winner.json").exists(),"unsealed scores")
    progress=read(root/"progress.json")
    history=lines(root/"events.jsonl")
    require(progress["states"]=={"COMPLETED":len(expect)} and not progress["active"] and
            history[-1]["event"]=="end" and history[-1]["reason"]=="finished","controller did not end")
    completed={r["id"]:r for r in attempts if r["state"]=="COMPLETED"}
    require(Counter(r["id"] for r in attempts if r["state"]=="COMPLETED")==
            Counter(j["id"] for j in jobs),"duplicate score")
    for j in jobs:
        rows=[a for a in attempts if a["id"]==j["id"]]
        require(rows[-1]==completed[j["id"]] and len(rows)==j["n"] and
                all(rows[-1][k]==j[k] for k in ("folder","n","began","ended","slot")) and
                all(a["ended"]<=b["began"] for a,b in zip(rows,rows[1:])),"unmatched attempt")
    for slot in range(3):
        bursts=[a for a in attempts if a["slot"]==slot]
        require(all(a["ended"]<=b["began"] for a,b in zip(bursts,bursts[1:])),"overlapping slot")
    for a in attempts:
        require(a["id"] in completed and 0<=a["slot"]<a["concurrency"]<=3 and
                close(a["ended"]-a["began"],a["duration"]),"invalid attempt")
    by_n,intervals=timeline(attempts)
    require(by_n[3]>0,"three-way execution never reached")
    for a in attempts:
        seconds=sum(max(0,min(b,a["ended"])-max(start,a["began"])) for start,b,k in intervals if k==3)
        a["three_share"]=seconds/a["duration"]
    ledger=root/"wallet.db"
    design.check_carry(ledger)
    prior=design.PRIOR
    entries=query(ledger,"select * from spend where id>%d order by id"%prior["calls"])
    units=sum(x["units"] for x in entries)
    require(all(x["status"]=="billed" and 0<x["units"]<=RESERVE and
                x["units"]==8*x["prompt"]+27*x["completion"]-7*x["cached"] for x in entries),
            "unsettled charge")
    require(len({x["request_id"] for x in entries})==len(entries),"duplicate invoice")
    total=units+prior["units"]
    wallet=progress["wallet"]
    require(0<total<=CAP and wallet["requests"]==len(entries)+prior["calls"] and
            not wallet["pending"] and not wallet["unknown"] and
            wallet["remaining_units"]==CAP-total,"wallet reconciliation")
    extra=interrupted_bills(root,attempts,entries,annotations)
    samples=lines(root/"samples.jsonl")
    meta=dict(flight=flight,manifest=digest(manifest),jobs=len(jobs),attempts=len(attempts),
              completed=len(expect),previous_calls=prior["calls"],previous_cny=prior["units"]/1e7,
              requests=len(entries),actual_cny=units/1e7,total_cny=total/1e7,total_calls=wallet["requests"],
              extra_calls=extra,began=attempts[0]["began"],ended=max(x["ended"] for x in attempts),
              seconds_by_concurrency={str(i):by_n.get(i,0.) for i in range(4)},
              max_vram_mib=max(x["resources"].get("vram_mib",0) for x in samples),
              max_temp_c=max(x["resources"].get("temp_c",0) for x in samples),
              admission_events=dict(Counter(x["event"] for x in history)),
              interruptions=dict(Counter(x["reason"] for x in attempts if x["state"]!="COMPLETED")))
    return dict(zip((j["id"] for j in jobs),receipts)),completed,attempts,entries,meta


def check_sensors(job,manifest,result,events,design=cohort):
    enabled=job["lidar"]
    require(manifest.get("planning_sensors")==design.profiles()[job["policy"]] and
            result.get("lidar") is enabled and ("lidar_summary" in result)==enabled,"crossed treatment")
    check_fusion(events,enabled)
    gate,=[e for e in events if e["event"]=="heading_gate"]
    reg,=[e for e in events if e["event"]=="registered"]
    depth,=[e for e in events if e["event"]=="depth_summary"]
    require(abs(gate["residual_deg"])<=3 and reg["transform"]==[[1,0,0],[0,1,0],[0,0,1]] and
            depth["accepted"]>=18,"invalid heading or depth")
    summary={}
    if enabled:
        summary,=[v for v in events if v["event"]=="lidar_summary"]
        require(summary==result["lidar_summary"],"wrong LiDAR receipt")
    for p in (v for v in events if v["event"]=="plan" and v["ok"]):
        d=p["request_m"]
        require(d>=.2 and close(p["brake_m"],min(.18,d-.075)),"unexpected braking condition")
    ends=[v for v in events if v["event"]=="settled_leg"]
    for v in ends:
        require(0<=v["gap_m"]<=.25 and (v["gap_m"]<=.18 or v["used_hysteresis"]),
                "unverified waypoint settlement")
    return dict(heading_residual_deg=gate["residual_deg"],published=summary.get("published",0),
                fused=summary.get("fused",0),points_fused=summary.get("points_fused",0),
                fusion_maps=summary.get("maps",0),scan_rejects=summary.get("rejected",{}),
                short_plans=sum(v["event"]=="plan" and v["ok"] and v["request_m"]<.36 for v in events),
                skipped=sum(v["event"]=="request_skipped" for v in events),
                follow_ends=len(ends),settled_wide=sum(v["used_hysteresis"] for v in ends),
                max_settled_gap_m=max((v["gap_m"] for v in ends),default=None),
                rejected_limits=sum(v["event"]=="spline_limits" and bool(v["exceeded"]) for v in events))


def replay_prompts(a,task,style,strict=True):
    """Rebuild all proposal text from allowed inputs, including the reason for correction."""
    subject=instruction({k:task[k] for k in ("true_name","size","description")})
    requests=corrections=0
    for folder in sorted(a.glob("step-*")):
        policy=folder/"continuous.json"
        if policy.exists():
            require(read(policy)["variant"]=="B0","unplanned fallback strategy")
        receipts=sorted(folder.glob("cloud-*.json"))
        if not receipts:
            continue
        v=read(folder/"views.json")
        require(v["task"]["subject"]==subject and not v["task"]["landmark"] and
                [r["id"] for r in v["frames"]]==["view%d"%i for i in range(4)],"unexpected inputs")
        choices=[{k:x[k] for k in ("id","x","y","bearing","path_m","gain")}
                 for x in read(folder/"choices.json")]
        ids={x["id"] for x in choices}
        require(len(ids)==len(choices) and 1<=len(receipts)<=2,"unexpected candidates or retries")
        context=dict(subject=subject,location=v["origin"][:2],candidates=choices)
        fault=None
        for i,f in enumerate(receipts,1):
            rec=read(f)
            require((i==1 or fault is not None) and f.name=="cloud-%d.json"%i and
                    rec["mode"]=="A" and rec["experiment"]==style+"-v3" and
                    rec["prompt"]==treatment.prompt(context,style,"v3",fault),"proposal text mismatch")
            requests+=1
            corrections+=int(i>1)
            raw=treatment.unpack(rec["reply"])
            require(rec.get("require_landmarks",True) is strict,"wrong contract version")
            fault=treatment.validate(raw,ids,style,require_landmarks=strict)
            require(rec.get("invalid")==fault,"wrong correction diagnosis")
    return dict(rebuilt_prompts=requests,rebuilt_repairs=corrections)


def trials(root,annotations,official=None,ledger=None,*,design=cohort,flight=FLIGHT,strict=True):
    require(revision()==flight,"wrong local source revision")
    planned={r["id"]:r for r in design.jobs()}
    available={}
    for f in (root/"raw").glob("*/try-*/checksums.json"):
        job=read(f.parent/"job.json")
        key=job["id"]
        require(key in planned and key not in available and f.parent==root/job["folder"] and
                all(job[k]==v for k,v in planned[key].items()),"incorrect pairing")
        design.assert_job(job)
        available[key]=job
    if official is not None:
        require(set(official)==set(available)==set(planned),"missing trial evidence")
    for key in planned:
        if key not in available:
            continue
        j=available[key]
        path=root/j["folder"]
        receipt=official[key] if official is not None else dict(id=key,evidence=file_hash(path/"checksums.json"))
        for _ in sources(root,(key,j["folder"],receipt)):
            pass
        a,=path.glob("CabinLake/ego-px4_sitl/B0/*/mission/*/attempt-*")
        t=annotations[j["episode"]]
        ev,tr=lines(a/"events.jsonl"),lines(a/"trajectory.jsonl")
        result=read(a.parent/"result.json")
        row=check_score(a,t,j,MODES[j["prompt"]],flight,tr,ev)
        row.update(check_sensors(j,read(a.parent/"manifest.json"),result,ev,design))
        row.update(bill(a,row,ev,ledger,t))
        row.update(replay_prompts(a,t,j["prompt"],strict))
        require(row["rebuilt_prompts"]==row["proposal_calls"],key+" missing proposal")
        if official is not None:
            require(all(receipt[k]==v for k,v in result.items()) and
                    receipt["bounded_sr"]==row["sr"] and close(receipt["bounded_spl"],row["spl"]) and
                    receipt["proposal"]==row["proposal"] and receipt["arm"]==j["policy"],
                    "different score or policy in database")
        yield row,t,a,ev,tr


def scene(dataset):
    data={str(t["episode_id"]):t for t in read_tasks(dataset,"CabinLake")}
    require(set(data)=={str(i)for i in range(51)},"wrong scene")
    return data
