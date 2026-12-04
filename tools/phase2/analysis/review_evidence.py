"""Independently summarize frozen camera records, ground-truth visibility and paired flights."""
import argparse
import json
import statistics
from pathlib import Path


def data(path,default=None):
    return json.loads(path.read_text()) if path.exists() else default


def review(root):
    geom=data(root/"final-probe-dual/visibility.json",{})
    decisions=[]
    perception=[]
    source_pattern="revised-replay-[AB]-*" if list(root.glob("revised-replay-A-shelf/replay.json")) else "final-replay-[AB]-*"
    for folder in sorted(root.glob(source_pattern)):
        if not folder.is_dir():
            continue
        arm,goal=folder.name.split("-")[-2:]
        rows=data(folder/"replay.json",[])
        rescored=data(folder/"identity-recheck.json",rows)
        for item in rescored:
            perception.append(dict(arm=arm,task=goal,**item))
        for row in rows:
            loc=row["location"]
            direct=max((frame.get(goal,0) for frame in geom.get("observations",{}).get(loc,[])),default=0)
            site=folder/loc
            options=data(site/"choices.json",[])
            chosen=next((o for o in options if o["id"]==row["site"]),{})
            past=data(site/"semantic-ranking.json",{})
            original=past or data(site/"current-ranking.json",{})
            if len(options)<2 or not chosen:
                continue
            reference=(6.92,1+(1 if goal=="shelf" else -1)*3.32)
            import math
            delta=math.dist((chosen["x"],chosen["y"]),reference)
            best=min(math.dist((o["x"],o["y"]),reference) for o in options)
            decisions.append(dict(arm=arm,goal=goal,loc=loc,site=chosen["id"],landmark_pixels=direct,
                nearest_landmark_candidate=abs(delta-best)<.005,correct_side=(chosen["y"]-1)*(1 if goal=="shelf" else -1)>0,
                cloud_site=original.get("cloud_site",row["site"]),scored_memory=bool(past),
                changed=bool(original) and original["cloud_site"]!=chosen["id"]))
    batches=[]
    for batch in sorted(root.glob("matrix-*")):
        manifest=data(batch/"manifest.json",{})
        if not manifest:
            continue
        cases=[]
        for case in manifest["cases"]:
            out=batch/case["id"]
            g=data(out/"independent-grade.json",{})
            if not g:
                continue
            f=data(out/"run/flight.json",{})
            rc=data(out/"case.json",{})
            rows=f.get("steps",[])
            for step in rows:
                for op in step.get("confirmations",[]):
                    if op[1]=="FAILED" and op[2] and not g.get("failure"):
                        g["failed_confirmation"]=op[2]
            g.update(version_ok=rc.get("commit")==manifest["commit"],id=case["id"],pair=case["pair"],
                     elapsed_from_start=round(rc["ended"]-rc["started"],2) if rc else None)
            cases.append(g)
        grouped={}
        for kind in ("single","dual","absent","all"):
            for arm in "AB":
                sel=[c for c in cases if c["arm"]==arm and (kind=="all" or c["kind"]==kind)]
                if not sel:
                    continue
                def med(key):
                    vals=[c[key] for c in sel if c.get(key) is not None]
                    return round(statistics.median(vals),3) if vals else None
                grouped[kind+"-"+arm]=dict(n=len(sel),passed=sum(c["passed"] for c in sel),
                    correct_first=sum(c["first_entry_correct"] is True for c in sel),
                    missing_first=sum(c["first_entry_correct"] is None for c in sel),sites=med("observation_sites"),
                    path_m=med("path_m"),api=med("api_attempts"),flight_seconds=med("seconds"),
                    whole_run_seconds=med("elapsed_from_start"))
        batches.append(dict(name=batch.name,commit=manifest["commit"],expected=len(manifest["cases"]),
                            completed=len(cases),summary=grouped,cases=cases))
    return dict(decisions=decisions,fixed_identity=perception,batches=batches)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("records",type=Path)
    p.add_argument("out",type=Path)
    a=p.parse_args()
    result=review(a.records)
    a.out.write_text(json.dumps(result,ensure_ascii=False,indent=2))
    print(json.dumps({b["name"]:b["summary"] for b in result["batches"]}))
