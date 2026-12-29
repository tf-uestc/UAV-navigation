"""Build the third-stage dataset on Windows after individual or final archive verification."""
from collections import Counter
from pathlib import Path
import argparse
import json
import math

from tools.experiments.ego_report.aggregate import reduce_path, slim
from tools.experiments.ego_report.audit import (close, enu, goals, lines, read, require, sources, write_csv)
from tools.experiments.ego_report.coverage import load
from tools.experiments.ego_report.evidence import atomic, file_hash
from tools.experiments.ego_report.framecheck import collision_window, measure, stamp_marks
from tools.experiments.ego_report.metrics import decorate

from .cohort import ARMS, PRIOR, TASKS
from .first_view import first_observations, paired_inputs
from .frontier_audit import analyze as inspect_grids
from .measures import ORDER, contrasts, entry_review, factorial, format_review, motion_diagnostics, reliability, summarize
from .verify import (FLIGHT, HISTORY, check_prior, check_smoke, replay_prompts, scene, trials,
                     verify_batch)


def full_history(old):
    """Read the frozen full-scene results once. No new flights and no added charges."""
    table=[]
    labels=(("历史","A4-fixed","离散 A4，原始提示"),
            ("第一阶段","A4","连续 A4，原始提示"),
            ("第一阶段","P1","P1，优化提示与纠错"),
            ("第一阶段","P3","P3，评分与不确定性决策"),
            ("第二阶段","B1","P1 加 B1，拒选回退"),
            ("第二阶段","B9","P1 加 B9，终止前接管"))
    require(old["winner"]=="P1","wrong comparator")
    for period,arm,label in labels:
        trials=[r for r in old["rows"] if r["arm"]==arm]
        g=old["totals"][arm]
        require(g["n"]==len(trials)==51 and {r["episode"] for r in trials}==set(range(51)) and
                g["success"]==sum(x["sr"] for x in trials) and
                g["collisions"]==sum(x["collision"] for x in trials) and
                all(abs(g[m]-sum(x[m] for x in trials)/51)<1e-6 for m in ("sr","spl","osr")),
                "earlier full-scene totals do not match the task records")
        table.append(dict(stage=period,label=label,**{k:g[k] for k in
                          ("arm","n","success","sr","osr","spl","collisions")}))
    return table


def earlier_rows(folder,prior,old,annotations):
    scores={x["id"]:x for x in read(folder/"scores.json")}
    plans=[]
    for row in prior:
        key=row["job_id"]
        source=scores[key]
        for _ in sources(folder,(key,row["folder"],source)):
            pass
        a,=(folder/row["folder"]).glob("CabinLake/ego-px4_sitl/B0/*/mission/*/attempt-*")
        trace=lines(a/"trajectory.jsonl")
        require(row["sr"]==source["bounded_sr"] and close(row["spl"],source["bounded_spl"]) and
                len(trace)==row["samples"] and row["job_id"] in old["tracks"],"historical receipt mismatch")
        plans.extend(motion_diagnostics(row,lines(a/"events.jsonl"),trace))
        row.update(replay_prompts(a,annotations[str(row["episode"])],row["arm"]))
        require(row["rebuilt_prompts"]==row["proposal_calls"],"historical proposal count")
        row.update(period=1,profile="depth",prompt=row["arm"])
    return plans


def live_row(item,coverage,prior):
    row,task,a,ev,tr=item
    k=row["job_id"]
    coords=[enu(t) for t in goals(task)]
    record=prior[row["episode"]]
    require(task["true_name"]==record["name"] and close(row["task_m"],record["task_m"]),"wrong historical task")
    history=decorate(row,task,a,ev,tr,(coverage or {}).get(k,{}),record)
    if coverage is not None:
        require(k in coverage and all(x["step"] in coverage[k] for x in history if x["issued"]),
                k+" missing mask")
    offsets,mapped=measure(ev,tr,coords)
    stamp_marks(history,coords)
    offsets["gap_disagreement"]=int((offsets["estimated_final_gap_m"]<=20)!=(row["dts"]<=20))
    offsets["sync_max_s"]=max((s["sync_s"] for s in history if s["sync_s"] is not None),default=None)
    row.update(offsets)
    row["settling_s"]=sum(e["seconds"] for e in ev if e["event"]=="startup_extension")
    row.update(period=3,profile="depth+lidar" if row["lidar"] else "depth",prompt=ARMS[row["arm"]][0])
    plans=motion_diagnostics(row,ev,tr)
    track=reduce_path(tr,coords,mapped=mapped)
    contact=collision_window(ev,tr)
    return row,plans,track,history,contact


def subgroup(rows,subjects,selection):
    out=[]
    unknown={s["episode"] for s in selection if s["reason"]=="unknown_trajectory"}
    near={int(i) for i,v in subjects.items() if min(math.dist(v["origin"],p) for p in v["target"])<=20}
    for k,ids in {"unknown":unknown,"other_planning":set(TASKS)-unknown,"initial_near":near,
                  "initial_outside":set(TASKS)-near}.items():
        for arm in ORDER:
            r=summarize([x for x in rows if x["episode"] in ids and x["arm"]==arm])
            if r["n"]:
                out.append(dict(subset=k,arm=arm,episodes=sorted(ids),**{m:r[m]for m in (
                    "n","success","sr","osr","spl","entered","collisions","planner_end","unknown_end",
                    "plans_total","unknown_plans_total","timeout_end","limit_end","path_m","wall_s","ids")}))
    return out


def outputs(rows,groups,tests,all_pairs,terms,subsets,steps,plans,attempts,out,contacts):
    failures=[dict(arm=k,category=a,detail=b,n=n) for k in ORDER
              for (a,b),n in Counter((r["failure"],r["detail"]) for r in rows
                                     if r["arm"]==k and not r["sr"]).most_common()]
    sensors=[{k:r.get(k) for k in ("job_id","episode","arm","profile","heading_residual_deg","rms_xy_m",
              "end_error_m","rtf","max_gap_s","depth_frames","dropped","map_resets","published","fused",
              "points_fused","scan_rejects","fusion_maps","attempted_legs","short_plans","skipped",
              "follow_ends","settled_wide","max_settled_gap_m","max_control_gap_s","tracking_faults",
              "unknown_first","unknown_observe","unknown_retry_pass","unknown_retry_fail","rejected_limits")}
              for r in rows if r["period"]==3]
    for name,data in (("trials",rows),("groups",list(groups.values())),("sensors",sensors),
                      ("plans",plans),("observations",steps),("attempts",attempts),
                      ("failures",failures),("subgroups",subsets),("contrasts",tests),
                      ("effects",terms),("pairs",all_pairs),("collisions",contacts)):
        if data:
            write_csv(out/(name+".csv"),data)
    return failures


def build(dest,previous,dataset,partial=False):
    directory=dest/("status" if partial else "summary")
    directory.mkdir(parents=True,exist_ok=True)
    f=dest/"raw"
    selection,old,prior=check_prior(previous/"summary",dest/"protocol")
    historical={x["episode"]:x for x in prior if x["arm"]=="P1"}
    diagnostics=check_smoke(dest/"audit"/"commission.json.xz")
    annotations=scene(dataset)
    official=entries=coverage=None
    ops={}
    if not partial:
        official,completed,attempts,entries,ops=verify_batch(f,annotations)
        coverage=load(dest/"bundles"/"masks.xz")
        require(set(official)==set(coverage),"missing masks or mixed jobs")
        faults=read(dest/"audit"/"interruptions.json")
        other=[a for a in attempts if a["state"]!="COMPLETED"]
        require(len(faults)==len(other) and all(
                (x["id"],x["n"],x["slot"],x["elapsed"])==(a["id"],a["n"],a["slot"],a["duration"])
                for x,a in zip(faults,other)),"different interrupted attempts")
        ops.update(preflight_interruptions=sum(not x["scoring"] for x in faults),
                   interruption_categories=dict(Counter(x["category"] for x in faults)),
                   interrupted_s=sum(x["elapsed"] for x in faults))
    live,plans,steps,tracks,contacts=[],[],[],{},[]
    for item in trials(f,annotations,official,entries):
        row,events,track,history,contact=live_row(item,coverage,historical)
        key=row["job_id"]
        if not partial:
            a=completed[key]
            require(row["folder"]==a["folder"] and row["slot"]==a["slot"] and
                    row["attempt"]==a["n"],"mismatched receipt folder")
            row.update(total_s=a["duration"],three_share=a["three_share"])
        if row["collision"]:
            contacts.append(dict(job_id=key,**contact))
        live.append(row)
        plans.extend(events)
        steps.extend(history)
        tracks[key]=track
    groups={k:summarize([x for x in live if x["arm"]==k]) for k in ARMS}
    sanity=dict(verified=len(live),samples=sum(r["samples"] for r in live),
                calls=sum(x["verified_calls"] for x in live),finished_cny=round(sum(x["cost_cny"] for x in live),7),
                collisions=sum(x["collision"] for x in live),
                lidar_runs=sum(x["lidar"] for x in live),fused=sum(x["fused"] for x in live),
                points=sum(x["points_fused"] for x in live),
                scores={k:[x.get("success",0),x["n"]] for k,x in groups.items()},
                faults=dict(Counter(x["detail"] for x in live if not x["sr"])))
    if partial:
        atomic(directory/"interim.json",dict(sanity=sanity,rows=slim(live)))
        print(json.dumps(sanity))
        return
    require(len(live)==60 and all(g["n"]==15 for g in groups.values()) and
            sanity["lidar_runs"]==30 and sanity["calls"]+ops["extra_calls"]==ops["requests"],
            "missing jobs or charges")
    ops.update(extra_cny=round(ops["actual_cny"]-sanity["finished_cny"],7),
               campaign_start=old["ops"]["start_epoch"],previous_ended=old["ops"]["last_epoch"],
               hours=(ops["ended"]-ops["began"])/3600)
    require(ops["extra_cny"]>=0 and (ops["extra_calls"]>0)==(ops["extra_cny"]>0) and
            ops["began"]>=ops["previous_ended"] and ops["ended"]-ops["campaign_start"]<=48*3600,
            "campaign timing or spend mismatch")
    require(old["ops"]["requests"]==PRIOR["calls"] and
            close(old["ops"]["actual_cny"],PRIOR["units"]/1e7),"wrong parent costs")
    plans+=earlier_rows(previous/"raw",prior,old,annotations)
    references={r["job_id"] for r in prior}
    steps.extend(x for x in old["steps"] if x["job_id"] in references)
    tracks.update({k:old["tracks"][k] for k in references})
    subjects={str(i):old["subjects"][str(i)] for i in TASKS}
    initial=first_observations(steps,subjects,live)
    write_csv(directory/"first_view.csv",initial["trials"])
    write_csv(directory/"first_actions.csv",initial["actions"])
    rows=sorted(prior+live,key=lambda r:(r["episode"],ORDER.index(r["arm"])))
    for r in rows:
        entry_review(r,[s for s in steps if s["job_id"]==r["job_id"]])
    groups={k:summarize([r for r in rows if r["arm"]==k]) for k in ORDER}
    for k in ORDER:
        groups[k].update(format_review([s for s in steps if s["arm"]==k]))
        groups[k]["schema_ends"]=sum(r["detail"]=="schema_failure" for r in rows if r["arm"]==k)
    for k in ARMS:
        groups[k].update(reliability([r for r in live if r["arm"]==k],
                                     [r for r in faults if r["id"].startswith(k+"-")]))
    require(sum(groups[k]["unscored"] for k in ARMS)==len(faults),"missing interrupted jobs")
    grids=inspect_grids(dest/"bundles"/"masks.xz",steps,groups)
    tests,all_pairs=contrasts(rows)
    paired_inputs(rows,{1:previous/"raw",3:f},tests,all_pairs)
    terms=factorial(rows)
    subsets=subgroup(rows,subjects,selection)
    failures=outputs(rows,groups,tests,all_pairs,terms,subsets,steps,plans,attempts,directory,contacts)
    write_csv(directory/"commission.csv",[{k:v for k,v in x.items() if k not in ("hashes","events")}
                                            for x in diagnostics])
    info=dict(**sanity,revision=FLIGHT,history=HISTORY,commissioning=len(diagnostics),
              proposal_texts=sum(r["rebuilt_prompts"] for r in live),
              repeat_texts=sum(r["rebuilt_repairs"] for r in live),
              previous_texts=sum(r["rebuilt_prompts"] for r in prior),
              verification_calls=sum(r["verifier_calls"] for r in live),
              new_ids=sorted(x["job_id"] for x in live),grid_count=sum(len(v) for v in coverage.values()),
              bsplines=sum(x["bsplines"] for x in live),depth_frames=sum(x["depth_frames"] for x in live),
              max_gap_s=max(x["max_gap_s"] for x in live),max_initial_m=max(x["start_error_m"] for x in live),
              max_initial_deg=max(x["yaw_error_deg"] for x in live),beyond_limit=sum(x["over"] for x in live),
              setup_checked=sum(x["setup_checked"] for x in live),unique_tasks=len(subjects),
              evidence=[dict(file=p.name,sha256=file_hash(p),bytes=p.stat().st_size)
                        for p in sorted((dest/"bundles").glob("*")) if p.is_file()])
    packet=dict(rows=rows,steps=steps,tracks=tracks,subjects=subjects,selection=selection,initial=initial,grids=grids,
                rejected=[x for x in plans if not x["ok"]],
                groups=groups,tests=tests,subsets=subsets,effects=terms,ops=ops,verification=info,
                history=full_history(old),
                failures=failures,contacts=contacts,diagnostics=diagnostics)
    atomic(dest/"audit"/"verification.json",slim(dict(info,ops=ops)))
    (directory/"dataset.json").write_text(json.dumps(slim(packet),ensure_ascii=False,separators=(",",":"),
                                                     sort_keys=True,allow_nan=False),encoding="utf8")
    print(json.dumps(sanity))


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("dest",type=Path)
    parser.add_argument("previous",type=Path)
    parser.add_argument("--dataset",type=Path,default=Path("outside/UAV-ON-data"))
    parser.add_argument("--partial",action="store_true")
    args=parser.parse_args()
    build(args.dest,args.previous,args.dataset,args.partial)
