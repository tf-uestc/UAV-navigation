"""Post-hoc geometric diagnostics. This file is never imported by a worker."""
import argparse
from collections import Counter
import math
from pathlib import Path
from statistics import mean, median

from audit import read, lines, records, table, save, require, distance_to_goal


def maybe(folder, name):
    path=folder/(name+".json")
    return read(path) if path.is_file() else {}


def circle(theta):
    return (math.degrees(theta)+180)%360-180


def inspect(root,row,scans):
    folder=root/row["folder"]
    trace=read(folder/"actions.json")
    task=read(folder/"task.json")
    goals=task["pose"]
    poses=goals if isinstance(goals[0],list) else [goals]
    actual=list(lines(folder/"physical.jsonl"))
    require(abs(actual[0]["yaw_error"])<=3 and not actual[0]["hit"],row["id"])
    entries=[i for i,c in enumerate(trace) if distance_to_goal(c["ned"],goals)<=20]
    steps=[]
    reviews=[]
    for item in scans:
        step=folder/item["step"]
        d=maybe(step,"decision")
        decision=d.get("decision") or {}
        recog=maybe(step,"recognition").get("response") or {}
        v=read(step/"views.json")
        s=read(step/"scan.json")
        hit=d.get("target") or maybe(step,"identity").get("subject")
        error=None
        if hit:
            error=distance_to_goal([hit["y"],hit["x"],-hit["z"]],goals)
        x,y,z,a=s["start"]
        target=min(poses,key=lambda p:math.dist(p,[y,x,-z]))
        angle=circle(math.atan2(target[0]-y,target[1]-x)-a)
        choices=maybe(step,"choices")
        invalid=[read(p).get("invalid") for p in sorted(step.glob("*.json"))
                 if p.name.startswith(("cloud-","verify-"))]
        recommendation=decision.get("site")
        result=dict(id=row["id"],step=step.name,action_index=item["after"],
                    site_count=len(choices) if isinstance(choices,list) else None,
                    site=recommendation,reason=decision.get("reason",""),status=recog.get("status",""),
                    note=recog.get("evidence",""),invalid=" / ".join(str(k) for k in invalid if k),
                    distance=distance_to_goal([y,x,-z],goals),relative_deg=angle,
                    back_sector=int(abs(angle)>135),projection_m=error,
                    estimate_view=hit["view"] if hit else None,used_target=int(bool(d.get("target"))))
        steps.append(result)
        if int(item["review"]):
            prev=folder/item["step"][:-7]
            old=read(prev/"recognition.json")["response"]
            frames=read(prev/"views.json")["frames"]
            old_id=(old.get("target") or {}).get("view")
            new_id=(recog.get("target") or {}).get("view")
            match=None
            if old_id in (0,1,2,4):
                angle=frames[old_id]["pose"][3]
                match=min((0,1,2,4),key=lambda k:abs(circle(angle-v["frames"][k]["pose"][3])))
            if old_id==3:
                match=3
            reviews.append(dict(id=row["id"],step=step.name,old_view=old_id,
                                aligned_view=match,new_view=new_id,before=old.get("status"),
                                after=recog.get("status"),note=recog.get("evidence","")))
    errors=[r["projection_m"] for r in steps if r["projection_m"] is not None]
    first_entry=entries[0] if entries else None
    details=dict(id=row["id"],start_error=actual[0]["error"],yaw_error=actual[0]["yaw_error"],
                 first_entry=first_entry,final_actual_m=distance_to_goal(actual[-1]["ned"],goals),
                 invalid=next((r["invalid"] for r in steps[::-1] if r["invalid"]),""),
                 no_choices=sum(r["site_count"]==0 for r in steps),
                 stop=int(row["reason"]=="stop"),projections=len(errors),
                 median_projection_m=median(errors) if errors else None,
                 first_seen_back_sector=next((r["back_sector"] for r,item in zip(steps,scans)
                                              if item["proposal_view"] or item["verify_view"]),None))
    return details,steps,reviews


def diagnostic(root,dest):
    rows=records(dest/"episodes.csv")
    scans=records(dest/"scans.csv")
    steps,diagnoses,reviews=[],[],[]
    for row in rows:
        diag,ss,rs=inspect(root,row,[s for s in scans if s["id"]==row["id"]])
        diagnoses.append(diag)
        steps+=ss
        reviews+=rs
    table(dest/"steps.csv",steps)
    table(dest/"diagnoses.csv",diagnoses)
    table(dest/"reviews.csv",reviews)
    estimates=[r["projection_m"] for r in steps if r["projection_m"] is not None]
    yaw=[abs(float(s["rear_error_deg"])) for s in scans]
    model=Counter(b["model"] for r in rows for b in lines(root/r["folder"]/"billing.jsonl") if b["status"]==200)
    summary=dict(models=dict(model),scans=len(yaw),median_yaw=median(yaw),max_yaw=max(yaw),
                 mean_yaw=mean(yaw),max_reset=max(r["start_error"] for r in diagnoses),
                 max_reset_yaw=max(abs(r["yaw_error"]) for r in diagnoses),
                 projections=len(estimates),median_error=median(estimates) if estimates else None,
                 reviews=len(reviews),changed=sum(r["aligned_view"]!=r["old_view"] for r in reviews),
                 review_transitions=dict(Counter(str(r["before"])+" → "+str(r["after"]) for r in reviews)),
                 prompts=sum(bool(r["generated"]) for r in records(dest/"prompts.csv")),
                 receipts=sum(int(r["feedback"]) for r in rows),
                 start_inside=sorted({int(r["episode_id"]) for r in rows if r["start_inside"]=="True"}))
    for arm in "AD":
        members=[r for r in rows if r["policy"]==arm]
        by={d["id"]:d for d in diagnoses}
        rear=[r for r in members if int(r["rear_first"])]
        summary[arm]=dict(n=len(members),rear_first=len(rear),
                          aligned=sum(by[r["id"]]["first_seen_back_sector"]==1 for r in rear),
                          rear_wins=sum(int(r["sr"]) for r in rear),
                          rear_cases=[int(r["episode_id"]) for r in rear],
                          reached_failed=sum(int(r["entered"]) and not int(r["sr"]) for r in members),
                          failed_before_entry=sum(not int(r["entered"]) for r in members),
                          never_confirmed=sum(int(r["confirmed"])==0 for r in members),
                          invalid_site=sum(r["cause"]=="schema_failure" and "unknown site" in by[r["id"]]["invalid"]
                                           for r in members))
    save(dest/"diagnostics.json",summary)
    print(summary)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("root",type=Path)
    p.add_argument("dest",type=Path)
    args=p.parse_args()
    diagnostic(args.root,args.dest)
