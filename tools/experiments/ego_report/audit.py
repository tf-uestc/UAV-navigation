"""Offline-only independent checks of trajectory scores, payments and the stage boundary."""
import argparse
from collections import Counter
from contextlib import closing
import csv
import json
import math
from pathlib import Path
import re

from adapters.airsim.instances import ports
from benchmarks.uav_on.continuous import SPEC, revision
from benchmarks.uav_on.continuous_score import RADIUS
from benchmarks.uav_on.dataset import instruction, read_tasks
from benchmarks.uav_on.wallet import CAP, RESERVE, MODEL
from tools.experiments.continuous.full import jobs, select, MODES
from tools.experiments.ego_support.surface import launch

from .evidence import read, sha, sqlite_view, sources, safe


def lines(f):
    return [json.loads(x) for x in f.read_bytes().splitlines() if x.strip()]


def write_csv(path, rows):
    fields=list(dict.fromkeys(k for r in rows for k in r))
    with path.open("w", newline="", encoding="utf-8-sig") as f:
        out=csv.DictWriter(f,fieldnames=fields)
        out.writeheader()
        for row in rows:
            clean={}
            for k,v in row.items():
                if isinstance(v,(dict,list,tuple)):
                    v=json.dumps(v, ensure_ascii=False, separators=(",",":"))
                if isinstance(v,str) and v[:1] in ("=","+","@","\t","\r","-"):
                    v="'"+v
                clean[k]=v
            out.writerow(clean)


def require(cond, name):
    if not cond:
        raise ValueError(name)


def close(a,b):
    return math.isclose(a,b,rel_tol=1e-8,abs_tol=1e-7)


def goals(task):
    x=task["pose"]
    return [x] if isinstance(x[0],(float,int)) else x


def enu(p):
    return [p[1],p[0],-p[2]]


def closest(p,targets):
    return min(math.dist(p,x) for x in targets)


def session_start(events, trace):
    # Recording starts after spawn_check. The journal writes 'finished' just after
    # the last sample. Use it for approximate diagram alignment, not for scoring.
    return next(r["s"] for r in events if r["event"]=="finished")-trace[-1]["s"]


def verify_setup(events,episode,start_z):
    """Reproduce the pre-recording checks under the same site rules in all arms."""
    site=launch(int(episode))
    heading=bool(site and site.get("level"))
    hover=bool(heading or (site and (site["north"] or site["east"])))
    expected=["stationary","setup_clearance"]
    if site:
        expected.append("startup_surface")
    expected.extend(["ground","armed"])
    if heading:
        expected.append("initial_heading")
    if hover:
        expected.append("initial_hover")
    expected.extend(["registered","ascent_contact","spawn_check"])
    keys=set(expected)|{"startup_surface","initial_heading","initial_hover"}
    evidence=[r for r in events if r["event"] in keys]
    require([r["event"] for r in evidence]==expected and
            all(x["s"]<=y["s"] for x,y in zip(evidence,evidence[1:])), "preflight order")
    ev={r["event"]:r for r in evidence}
    require(ev["stationary"]["mavros"] and not ev["stationary"]["armed"], "stationary gate")
    setup=ev.get("startup_surface",{})
    if site:
        require({k:v for k,v in setup.items() if k not in ("s","event","surface_sha256")}==site
                and re.fullmatch("[a-f0-9]{64}",setup["surface_sha256"]), "changed launch site")
    if heading:
        require(abs(ev["initial_heading"]["rotation_deg"])<=30. and
                0.<=ev["initial_heading"]["shift_m"]<=.75, "initial attitude")
    climb=ev["setup_clearance"]["climb_m"]
    require(.8<climb<80., "initial clearance")
    contact=ev["ascent_contact"]
    age=height=None
    if contact["collided"]:
        # The simulator can return an old contact very near the ground.
        # Reconstruct its height using the recorded climb and benchmark start.
        age=(contact["sim"]-contact["stamp"])/1e9
        height=abs(contact["height_ned"]-(start_z+climb))
        require(contact["stamp"]>0 and age>=2. and height<=.3, "recent or airborne contact")
    return dict(setup_checked=True,setup_site=int(bool(site)),setup_hover=int(hover),
                setup_heading=int(heading),setup_z_ned=setup.get("z"),
                setup_north_m=setup.get("north"),setup_east_m=setup.get("east"),
                setup_sha256=setup.get("surface_sha256"),setup_climb_m=climb,
                setup_contact_age_s=age,setup_contact_offset_m=height)


def check_score(a,task,job,expected,rev,trace,events):
    key=job["id"]
    mf=read(a.parent/"manifest.json")
    slot=read(a/"ports.json")
    row=read(a.parent/"result.json")
    check=lambda ok,name: require(ok,key+" "+name)
    check(mf["task_hash"]==sha(json.dumps(task,sort_keys=True).encode()),"annotation digest")
    check(mf["revision"]==rev and mf["stage"]=="mission" and mf["scene"]=="CabinLake"
          and mf["motion"]=="ego" and mf["controller"]=="px4_sitl" and mf["model"]==MODEL
          and mf["variant"]==job["variant"] and mf["proposal"]==expected and mf["spec"]==SPEC,
          "inconsistent protocol")
    check(slot["slot"]==job["slot"]==slot["system_id"]-1 and slot["ports"]==ports(job["slot"]), "slot ports")
    kinds=Counter(r["event"] for r in events)
    check(all(kinds[n]==1 for n in ("stationary","ground","armed","registered","spawn_check","finished",
                                     "stream_summary","depth_summary")) and kinds["map_reset"]>0, "flight evidence")
    spawn=next(x for x in events if x["event"]=="spawn_check")
    check(spawn["start_error_m"]<=.5 and spawn["yaw_error_deg"]<=3.,"start")
    setup=verify_setup(events,job["episode"],task["start_pose"]["start_position"][2])
    check(len(trace)==row["samples"] and len(trace)>0,"sample count")
    t=[x["s"] for x in trace]
    check(not any(x["collision"] for x in trace[:-1]),"flight after collision")
    check(all(x["sim_ns"]>=y["sim_ns"] and 0<x["s"]-y["s"]<=SPEC["budget"]["max_gap_s"]
              for x,y in zip(trace[1:],trace)),"discontinuous time")
    positions=[x["ned"] for x in trace]
    d=[closest(p,goals(task)) for p in positions]
    gap=max((b-a for a,b in zip(t,t[1:])),default=0.)
    path=math.fsum(map(math.dist,positions[1:],positions[:-1]))
    length=task["info"]["geodesic_distance"]
    hit=any(x["collision"] for x in trace)
    stop=next(x for x in events if x["event"]=="finished")
    reason="collision" if hit else stop["reason"]
    visits=sum(v<=RADIUS and (not j or d[j-1]>RADIUS) for j,v in enumerate(d))
    success=int(reason=="stop" and d[-1]<=RADIUS)
    if reason=="stop":
        decisions=[r["action"]["kind"] for r in events if r["event"]=="decision"]
        check(decisions and decisions[-1]=="stop" and kinds["verified_target"]>=2,"unverified stop")
    plans=[x for x in events if x["event"]=="plan"]
    accepted=sum(x["ok"] for x in plans)
    check(kinds["spline"]>=accepted,"missing spline")
    check(row["episode_id"]==job["episode"]==str(task["episode_id"]) and row["reason"]==reason
          and row["complete_sampling"] and row["protocol"]==SPEC["protocol"],"episode identity")
    fields=dict(sr=success,spl=success*min(1.,length/path) if path else success,
                osr=int(visits>0),dts=d[-1],collision=int(hit),path_m=path,wall_s=t[-1],
                max_gap_s=gap,missed_stops=visits-success,start_inside=int(d[0]<=RADIUS),
                vlm_calls=kinds["model"],surveys=kinds["survey"],plans=kinds["plan"],replans=kinds["replan"])
    if plans:
        fields["plan_sr"]=accepted/len(plans)
    for k,v in fields.items():
        check(close(v,row[k]),"score "+k)
    check(stop["model_calls"]==row["vlm_calls"],"meter")
    cap=SPEC["budget"]
    within=path<=cap["distance_m"] and t[-1]<=cap["wall_s"] and kinds["survey"]<=cap["surveys"] and kinds["model"]<=cap["calls"]
    return dict(job_id=key,folder=job["folder"],arm=job["policy"],episode=int(row["episode_id"]),
                slot=slot["slot"],attempt=job["n"],proposal=expected,verified=True,
                start_error_m=spawn["start_error_m"],yaw_error_deg=spawn["yaw_error_deg"],
                start_m=d[0],closest_m=min(d),first_entry_s=next((s for s,v in zip(t,d) if v<=RADIUS),None),
                task_m=length,raw_sr=success,sr=success*int(within),spl=fields["spl"]*int(within),
                over=int(not within),accepted=accepted,**setup,**{k:v for k,v in row.items() if k not in
                      ("episode_id","sr","spl","resources","protocol")})


def screen_prompt(task, prompt):
    """Supplement the allowlisted input boundary, not a proof of no leakage.

    Rebuild the subject using only the three task-language fields. Check that
    the stored text contains it, and reject literal annotation keys or an
    exact serialized target vector outside that language. Does not inspect
    image content or guess about arbitrary coordinate transformations.
    """
    subject=instruction({k:task[k] for k in ("true_name","size","description")})
    require(subject==instruction(task) and subject in prompt,"instruction does not match allowed text")
    rest=prompt.replace(subject,"")
    require(not re.search(r"\b(?:geodesic_distance|target_pose|goal_pose|ground_truth|episode_id)\b|"
                          r"""["'](?:pose|object_name|start_pose)["']\s*:""",rest,re.I),
            "annotation field in prompt")
    compact="".join(rest.split())
    for target in goals(task):
        for vector in (target,enu(target)):
            value=json.dumps(vector,separators=(",",":"))
            require(value not in compact and "("+value[1:-1]+")" not in compact,"literal target in prompt")


def metered_receipts(a,task):
    receipts=[]
    for prefix in ("cloud-","verify-"):
        for f in a.glob("step-*/"+prefix+"*.json"):
            r=read(f)
            u=r.get("usage")
            if r.get("http")!=200 or not u:
                continue
            screen_prompt(task,r["prompt"])
            require(r["model"]==MODEL and re.fullmatch("[0-9a-f]{64}",r.get("input_sha256",r.get("hash",""))),
                    "unexpected receipt model or payload digest")
            raw=u["prompt_tokens"]
            out=u["completion_tokens"]
            reused=(u.get("prompt_tokens_details") or {}).get("cached_tokens",0)
            require(raw+out==u["total_tokens"] and 0<=reused<=raw, "receipt tokens")
            receipts.append(dict(digest=r.get("input_sha256",r.get("hash")),request_id=r.get("request_id"),
                                 channel=prefix.rstrip("-"),prompt=raw,completion=out,cached=reused,
                                 units=8*raw+27*out-7*reused))
    return receipts


def amounts(rows):
    return Counter(tuple(x[j] for j in ("request_id","digest","prompt","completion","cached","units"))
                   for x in rows)


def interrupted_bills(root,attempts,ledger,annotations):
    """Check all billed retries separately, keeping held reservations unpriced."""
    seen=set()
    n=0
    for record in attempts:
        key=record["id"]
        folder=root/safe(record["folder"])
        for a in folder.glob("CabinLake/*/*/*/mission/*/attempt-*"):
            tag=(key,a.name)
            require(tag not in seen,"duplicate invoice key")
            seen.add(tag)
            if record["state"]=="COMPLETED":
                continue
            task=annotations[str(int(key.split("-")[1]))]
            receipts=metered_receipts(a,task)
            invoices=[r for r in ledger if (r["job"],r["attempt"])==tag and r["status"]=="billed"]
            require(amounts(invoices)==amounts(receipts),key+" interrupted invoice mismatch")
            n+=len(receipts)
    require(all((x["job"],x["attempt"]) in seen for x in ledger if x["status"]=="billed"),
            "unmatched invoice")
    return n


def bill(a,record,events,ledger,task):
    receipts=metered_receipts(a,task)
    key=record["job_id"]
    calls=[r for r in events if r["event"]=="model"]
    units=round(1e7*record["cost_cny"])
    require(record["vlm_calls"]==len(receipts)==len(calls),key+" number of receipts")
    require(units==sum(x["units"] for x in receipts)==sum(round(r["estimated_cny"]*1e7) for r in calls),
            key+" billed spend")
    require(sum(x["prompt"]+x["completion"] for x in receipts)==(record["tokens"] or 0),key+" tokens")
    if ledger is not None:
        invoices=[r for r in ledger if r["job"]==key and r["attempt"]==a.name]
        require(amounts(invoices)==amounts(receipts),key+" invoice disjointness")
    return dict(verified_calls=len(receipts),model_seconds=sum(r["duration"] for r in calls),
                proposal_calls=sum(x["channel"]=="cloud" for x in receipts),
                verifier_calls=sum(x["channel"]=="verify" for x in receipts),
                input_tokens=sum(x["prompt"] for x in receipts),cache_tokens=sum(x["cached"] for x in receipts),
                output_tokens=sum(x["completion"] for x in receipts))


def query(path,sql):
    import sqlite3
    with closing(sqlite_view(path)) as db:
        db.row_factory=sqlite3.Row
        return [dict(x) for x in db.execute(sql)]


def verify_batch(root):
    db=root/"state.db"
    tasks=query(db,"select * from jobs order by seq")
    attempts=query(db,"select * from attempts order by began")
    ledger=query(root/"wallet.db","select * from spend order by id")
    config=read(root/"manifest.json")
    require(config["revision"]==revision() and config["jobs"]==jobs() and config["protocol"]==SPEC,
            "task, code or protocol mismatch")
    require(len(tasks)==255 and all(j["id"]==t["id"] and j["policy"]==t["policy"] and
            j["episode"]==t["episode"] for j,t in zip(jobs(),tasks)), "task matrix")
    completed=[r for r in tasks if r["state"]=="COMPLETED"]
    require(len({x["id"] for x in completed})==len(completed),"completion collision")
    require(Counter(x["id"] for x in attempts if x["state"]=="COMPLETED")==Counter(
        x["id"] for x in completed),"duplicate successful attempts")
    for n in range(3):
        sessions=[r for r in attempts if r["slot"]==n]
        require(all(x["ended"]<=y["began"] for x,y in zip(sessions,sessions[1:])),"simultaneous use of same slot")
    groups=[r for r in attempts if r["id"][:2] in MODES]
    followers=[r for r in attempts if r["id"][:2] in ("B1","B9")]
    if followers:
        require(max(x["ended"] for x in groups)<=min(x["began"] for x in followers),"phase overlap")
    freeze=read(root/"winner.json") if (root/"winner.json").exists() else None
    if followers or freeze:
        require(freeze==select(tasks),"winner mismatch")
    official=[json.loads(r["result"]) for r in completed]
    require(official==read(root/"scores.json"),"output digest")
    require(sum(x["units"] for x in ledger)<=CAP,"wallet limit")
    active=Counter(x["status"] for x in ledger)
    require(all(x["units"]==RESERVE if x["status"]!="billed" else
                x["units"]==8*x["prompt"]+27*x["completion"]-7*x["cached"] for x in ledger),"billing math")
    require(not active["reserved"] or len(tasks)>len(completed),"unsettled request")
    return tasks,attempts,ledger,freeze


def trials(root, dataset, partial=False):
    annotations={str(t["episode_id"]):t for t in read_tasks(dataset,"CabinLake")}
    rev=revision()
    official={}
    winner=None
    ledger=None
    if not partial:
        tasks,attempts,ledger,winner=verify_batch(root)
        interrupted_bills(root,attempts,ledger,annotations)
        official={t["id"]:json.loads(t["result"]) for t in tasks if t["state"]=="COMPLETED"}
    elif (root/"winner.json").exists():
        winner=read(root/"winner.json")
    plan={j["id"]:j for j in jobs()}
    available={}
    for file in sorted((root/"raw").glob("*/try-*/checksums.json")):
        j=read(file.parent/"job.json")
        key=j["id"]
        require(key not in available and key in plan and all(j[k]==v for k,v in plan[key].items()),
                key+" wrong matrix entry")
        available[key]=j
    if not partial:
        require(set(official)==set(available),"missing or extra archived trials")
    for key in plan:
        if key not in available:
            continue
        j=available[key]
        path=root/j["folder"]
        receipt=official.get(key,dict(id=key,evidence=sha((path/"checksums.json").read_bytes())))
        for _ in sources(root,(key,j["folder"],receipt)):
            pass
        a,=path.glob("CabinLake/ego-px4_sitl/*/*/mission/*/attempt-*")
        trace,ev=lines(a/"trajectory.jsonl"),lines(a/"events.jsonl")
        p=key[:2] if j["phase"]==1 else (winner or {}).get("winner")
        if not p and partial:
            p=next(x for x,y in MODES.items() if y==read(a.parent/"manifest.json")["proposal"])
        task=annotations[j["episode"]]
        row=check_score(a,task,j,MODES[p],rev,trace,ev)
        row.update(bill(a,row,ev,ledger,task))
        if not partial:
            stored=read(a.parent/"result.json")
            require(all(receipt[k]==v for k,v in stored.items()),key+" result database mismatch")
            require(row["sr"]==receipt["bounded_sr"] and close(row["spl"],receipt["bounded_spl"]),
                    key+" cap mismatch")
        yield row,task,a,ev,trace


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("root",type=Path)
    p.add_argument("dataset",type=Path)
    p.add_argument("--partial",action="store_true")
    a=p.parse_args()
    rows=[r for r,*_ in trials(a.root,a.dataset,a.partial)]
    print(json.dumps(dict(verified=len(rows),arms=dict(Counter(r["arm"] for r in rows)),
                          samples=sum(r["samples"] for r in rows),
                          max_gap_s=max((r["max_gap_s"] for r in rows),default=None),
                          calls=sum(r["verified_calls"] for r in rows),
                          spend=round(sum(r["cost_cny"] for r in rows),7))))


if __name__=="__main__":
    main()
