"""Re-score archived official4 attempts. Merge only after checking both ID sets and traces."""
import argparse
import hashlib
import json
from pathlib import Path

from audit import (REPO, records, read, table, save, evaluate, export, require, checksum, relative_heading,
                   official, cohort_ids, read_tasks)
from stats import averaged, paired, dispatch, HISTORY

ARMS = ("A","D")
DATA = REPO/"outside/UAV-ON-data"
SCORER = REPO/"outside/UAV_ON/utils/classify_metric.py"
KEYS = ("episode_id","name","policy","group","source","angle","size","sr","osr","dts","spl","reason","cause",
        "start_inside","start_m","elapsed_s","steps","turns","path_m","vlm_calls","estimated_cny",
        "tokens_reported","collision","closest","first_view","folder")


def record(row,arm,source):
    r = dict(row,group=arm+"4",policy=arm,source=source)
    r["cause"] = "success" if int(r["sr"]) else "wrong_stop" if r["reason"]=="stop" else r["reason"]
    # Historical reports did not pin the first sighting in their CSV.
    return {k:r.get(k,"") for k in KEYS}


def previous(history, data, out):
    tasks = {str(t["episode_id"]): t for t in read_tasks(data,"CabinLake")}
    frozen = cohort_ids("cabinlake20")
    expected = [tasks[k] for k in frozen]
    digest = hashlib.sha256(json.dumps(expected,sort_keys=True).encode()).hexdigest()
    results, annotations, protocol = [], {}, {}
    for arm in ARMS:
        base=history/"CabinLake"/arm/"official4"
        cfg=read(base/"manifest.json")
        require(cfg["policy"]==arm and cfg["mode"]=="official4" and cfg["episodes"]==frozen and
                cfg["tasks_sha256"]==digest, "historical split or mode")
        protocol[arm]={k:cfg[k] for k in ("seed","max_actions","call_limit","model","revision","scene","source_sha256")}
        rows = [r for r in records(HISTORY) if r["group"]==arm+"4"]
        require([r["episode_id"] for r in rows]==frozen,arm+" historical IDs")
        for row in rows:
            ep=row["episode_id"]
            f=base/"episodes"/ep
            old=read(f/"result.json")
            require(old["attempt"]==row["attempt"] and all(str(v)==row[k] for k,v in old.items()),ep+" record")
            path=f/old["attempt"]/"actions.json"
            trace=read(path)
            score,logs=evaluate(tasks[ep],trace,old["reason"])
            require(all(score[k]==old[k] for k in score),ep+" recomputed result")
            annotations[arm+ep]=checksum(path)
            export(out/"official"/arm,"CabinLake",tasks[ep],score,logs)
            row["angle"]=str(round(relative_heading(tasks[ep]),3))
            row["size"]=tasks[ep]["size"].split("(")[0]
            results.append(record(row,arm,"history20"))
    require(protocol["A"]==protocol["D"],"historical inference mismatch")
    save(out/"provenance.json",dict(protocol=protocol,actions_sha256=annotations,task_sha256=digest,
                                   scorer_sha256=checksum(SCORER)))
    table(out/"episodes.csv",results)
    return results,protocol["A"]


def score_groups(out,rows):
    # Use the same unmodified official scorer as for the panoramic trials.
    stats={}
    for arm in ARMS:
        raw=[r for r in rows if r["policy"]==arm]
        numeric=[{k:float(r[k]) for k in ("sr","osr","dts","spl","path_m","collision","steps","turns",
                                          "elapsed_s","vlm_calls")} for r in raw]
        stats[arm]=official(SCORER,out/"official"/arm,numeric,out/(arm+"-official.txt"))
    save(out/"official.json",stats)
    print("Rescored",len(rows),"trials",[(p,stats[p]["sr"]) for p in ARMS])


def compare(out,all4,pano):
    """Only compare within identical task IDs. Label fresh and mixed-vintage separately."""
    old=set(cohort_ids("cabinlake20"))
    rest=set(cohort_ids("cabinlake31"))
    variants={arm+"4":[r for r in all4 if r["policy"]==arm] for arm in ARMS}
    variants.update({arm+"4-90":[r for r in pano if r["policy"]==arm] for arm in ARMS})
    outside={r["episode_id"] for r in pano if r["start_inside"]=="False"}
    reference={r["episode_id"]:(r["name"],r["size"],float(r["angle"]),float(r["start_m"])) for r in pano}
    for name,rows in variants.items():
        require(len(rows)==51 and {r["episode_id"] for r in rows}==old|rest, name+" incomplete")
        require({r["episode_id"] for r in rows if r["start_inside"]=="False"}==outside,name+" geometry")
        require(all((r["name"],r["size"],float(r["angle"]),float(r["start_m"]))==reference[r["episode_id"]]
                    for r in rows),name+" task mismatch")
    summary,comparisons,tests=[],[],{}
    for split,ids in (("all51",old|rest),("history20",old),("new31",rest),("outside",outside),
                      ("new_outside",rest&outside)):
        for name,rows in variants.items():
            data=[r for r in rows if r["episode_id"] in ids]
            summary.append(dict(split=split,group=name,**averaged(data)))
        for left,right in (("A4","D4"),("A4-90","D4-90"),("A4","A4-90"),("D4","D4-90")):
            data=[dict(r,policy=key) for key,group in zip(ARMS,(left,right))
                  for r in variants[group] if r["episode_id"] in ids]
            pairs,test=paired(data)
            require(test["n"]==len(ids),"unpaired samples")
            delta=test["D_minus_A"]
            counts=test["pairs"]
            comparisons.append(dict(split=split,left=left,right=right,n=len(ids),both=counts["both"],
                                    left_only=counts["A_only"],right_only=counts["D_only"],neither=counts["neither"],
                                    exact_p=test["exact_p"],sr_delta=delta["sr"]["mean"],sr_low=delta["sr"]["lo"],
                                    sr_high=delta["sr"]["hi"]))
            tests[split+" "+left+" vs "+right]=dict(right_minus_left=delta)
            if split=="all51":
                for row in pairs:
                    row.pop("A_folder")
                    row.pop("D_folder")
                table(out/(left+"-vs-"+right+".csv"),[{("left_"+k[2:] if k.startswith("A_") else
                       "right_"+k[2:] if k.startswith("D_") else k):
                       (v.replace("A_only","left_only").replace("D_only","right_only") if k=="pair" else v)
                       for k,v in r.items()} for r in pairs])
    table(out/"comparison.csv",summary)
    table(out/"tests.csv",comparisons)
    save(out/"contrasts.json",tests)


def build(history,root,history_only,price):
    olddir=root/"history20"
    olddir.mkdir(exist_ok=True,parents=True)
    old,protocol=previous(history,DATA,olddir)
    score_groups(olddir,old)
    if history_only:
        return
    server=root/"server"
    metrics=root/"metrics"
    out=root/"combined"
    out.mkdir(exist_ok=True,parents=True)
    main=root.parent/"server"
    for source in (main,server):
        cfg=read(source/"manifest.json")
        require(all(cfg[k]==v for k,v in protocol.items() if k!="source_sha256"),"experiment protocol mismatch")
    for field in ("settings_sha","engine_sha"):
        require(read(main/"manifest.json")[field]==read(server/"manifest.json")[field],"changed simulator")
    fresh=records(metrics/"episodes.csv")
    require(len(fresh)==62 and all(r["episode_id"] in cohort_ids("cabinlake31") for r in fresh),"not supplement")
    for p in ARMS:
        require({r["episode_id"] for r in fresh if r["policy"]==p}==set(cohort_ids("cabinlake31")),p+" IDs")
    rows=old+[record(r,r["policy"],"new31") for r in fresh]
    for r in rows:
        arm,ep=r["policy"],r["episode_id"]
        if r["source"]=="history20":
            directory=history/"CabinLake"/arm/"official4"/"episodes"/ep
            folder=directory/read(directory/"result.json")["attempt"]
        else:
            folder=server/r["folder"]
        task=next(t for t in read_tasks(DATA,"CabinLake") if str(t["episode_id"])==ep)
        score,logs=evaluate(task,read(folder/"actions.json"),r["reason"])
        require(all(str(score[k])==r[k] for k in score),arm+" "+ep+" official replay")
        export(out/"official"/arm,"CabinLake",task,score,logs)
    table(out/"episodes.csv",sorted(rows,key=lambda r:(int(r["episode_id"]),r["policy"])))
    score_groups(out,rows)
    compare(out,rows,records(root.parent/"metrics"/"episodes.csv"))
    schedule,samples=dispatch(server,fresh,price)
    save(metrics/"scheduler.json",schedule)
    table(metrics/"resources.csv",samples)
    table(metrics/"workers.csv",schedule["workers"])


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("history",type=Path,help="read-only twenty directory with historical attempts")
    parser.add_argument("output",type=Path,help="official4 subdirectory of the panoramic archive")
    parser.add_argument("--history-only",action="store_true")
    parser.add_argument("--hourly",default=1.14,type=float)
    args=parser.parse_args()
    build(args.history,args.output,args.history_only,args.hourly)
