"""Export compact, reproducible evidence without copying credentials or bulk ROS logs."""
import argparse
import hashlib
import json
import shutil
from pathlib import Path

from room_grade import load
from room_policy import write_json


def peak(rows,key):
    return max((v.get(key,0) for v in rows),default=0)


def export(root,out):
    out.mkdir(parents=True,exist_ok=True)
    report=dict(baseline=[],pilots=[],visibility={},fixed_observations=[],paired_decisions=[],batches=[])
    for folder in sorted(root.glob("baseline-*")):
        if not folder.is_dir() or folder.name=="baseline-src":
            continue
        data=load(folder/"run/flight.json",{})
        check=load(folder/"independent-grade.json",{})
        report["baseline"].append(dict(id=folder.name,assessment=check,first_view=(folder/"run/views.json").exists(),
            startup_error=not data,takeoff_failure=data.get("failure"),visual=data.get("visual"),
            confirmation=data.get("landing_failure"),on_ground=(folder/"ground.txt").exists()))
    for folder in sorted([*root.glob("pilot-*-*"),*root.glob("repair-*")]):
        if not folder.is_dir():
            continue
        f=load(folder/"run/flight.json",{})
        setup=load(folder/"start.json",{})
        report["pilots"].append(dict(id=folder.name,grade=load(folder/"independent-grade.json",{}),
            outcome=f.get("outcome"),failure=f.get("failure") or setup.get("error"),
            stage=f.get("stage"),steps=[dict(x=i.get("position"),choice=(i.get("choice") or {}).get("id"),
            target=i.get("target_observed"),confirmations=i.get("confirmations"),transit=i.get("transit"))
            for i in f.get("steps",[])],on_ground=(folder/"ground.txt").exists()))
    for folder in sorted(root.glob("final-probe-*")):
        data=load(folder/"visibility.json")
        if data:
            report["visibility"][folder.name]={k:{label:peak(rows,label) for label in rows[0]}
                for k,rows in data["observations"].items()}
    for folder in sorted([*root.glob("final-replay-*-*"),*root.glob("revised-replay-*-*")]):
        if not folder.is_dir():
            continue
        arm,goal=folder.name.split("-")[-2:]
        replay=load(folder/"replay.json",[])
        report["fixed_observations"].append(dict(series=folder.name.split("-")[0],arm=arm,goal=goal,rows=replay,
                                                  recheck=load(folder/"identity-recheck.json")))
        for row in replay:
            if row["location"] not in ("start","junction"):
                continue
            site=folder/row["location"]
            opts=load(site/"choices.json",[])
            pick=next((o for o in opts if o["id"]==row.get("site")),None)
            cold=load(site/"semantic-ranking.json")
            report["paired_decisions"].append(dict(series=folder.name.split("-")[0],arm=arm,goal=goal,view=site.name,choice=pick,
                side_correct=bool(pick and (pick["y"]-1)*(1 if goal=="shelf" else -1)>0),ranking=cold))
    for batch in sorted(root.glob("matrix-*")):
        manifest=load(batch/"manifest.json")
        if not manifest:
            continue
        grades=[]
        for case in manifest["cases"]:
            grade=load(batch/case["id"]/"independent-grade.json")
            if grade:
                grades.append(grade)
        report["batches"].append(dict(batch=batch.name,manifest=manifest,grades=grades))
        if (batch/"flights.csv").exists():
            shutil.copyfile(batch/"flights.csv",out/(batch.name+".csv"))
    report["hidden_junction"]=load(root/"hidden-junction/comparison.json")
    write_json(out/"results.json",report)
    hashes={}
    for pattern in ("*/visibility.json","*/run/flight.json","*/independent-grade.json","*/*/independent-grade.json",
                    "*-replay-*/*/cloud-*.json","*-replay-*/*/verify-*.json","*-replay-*/*/reference-crop-*.json","baseline.commit","*/*/case.json"):
        for item in root.glob(pattern):
            if item.is_file():
                hashes[str(item.relative_to(root))]=hashlib.sha256(item.read_bytes()).hexdigest()
    write_json(out/"evidence-sha256.json",hashes)
    print(len(report["baseline"]),"baseline;",len(report["pilots"]),"pilots;",
          sum(len(x["grades"]) for x in report["batches"]),"formal flights")


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("records",type=Path)
    p.add_argument("out",type=Path)
    a=p.parse_args()
    export(a.records,a.out)
