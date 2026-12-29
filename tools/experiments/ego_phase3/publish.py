"""Local + de-identified release of the study, without external JavaScript or imagery."""
import argparse
from pathlib import Path
import json
import shutil
import re

from tools.experiments.ego_report.evidence import file_hash
from tools.experiments.ego_report.audit import require,read,write_csv
from . import figures
from .cases import choose, frame_requests, local_frames
from .explain import synopsis,transitions
from .measures import ORDER
from .report import guide,report
from .verify import FLIGHT


HERE=Path(__file__).resolve().parent
TABLES=("groups","trials","contrasts","pairs","effects","failures","subgroups","sensors","transitions",
        "first_view","first_actions")
PUBLIC_FIELDS=("job_id","period","episode","name","arm","profile","prompt","sr","spl","osr","start_inside",
    "reason","failure","detail","over","collision","task_m","path_m","wall_s","start_m","dts","closest_m",
    "plans","accepted","unknown_plans","unknown_first","unknown_observe","unknown_retry_pass",
    "unknown_retry_fail","timeouts","outside_limits","planner_end","unknown_end","tracking_faults",
    "depth_frames","published","fused","points_fused","short_plans","settled_wide","skipped","rtf",
    "rms_xy_m","end_error_m","odometry_path_m","xy_revisit","surveys","look","score_changed",
    "model_move","score_move","geometric_move","added_m2","vlm_calls","cost_cny","rebuilt_prompts",
    "rebuilt_repairs","max_gap_s","first_entry_s","proposal_calls","verifier_calls","entry_stage",
    "decisions_inside","confirmed_inside","close_checks_inside","stable_approaches_inside",
    "min_predicted_range_inside_m")
STEP_FIELDS=("job_id","episode","step","arm","capture_s","telemetry","n_choices","model_site","scores",
             "source","site","retry","plans","step_distance_m","net_progress_m","verified","issued",
             "first_site","proposal_target","proposal_calls","view","d0_m","predicted_range_m",
             "previous_target_shift_m","invalid_fields","open_neighbors")


def pick(x,fields):
    return {k:x[k] for k in fields if k in x}


def payload(d,photos):
    """Do not export receipts, proprietary prompts, system logs, absolute run paths or credentials."""
    v=pick(d["verification"],["verified","samples","calls","finished_cny","fused","points","max_initial_m",
             "max_initial_deg","max_gap_s","proposal_texts","verification_calls","beyond_limit","revision"])
    ops=pick(d["ops"],["attempts","extra_calls","seconds_by_concurrency","hours","extra_cny","actual_cny",
                       "previous_cny","total_cny"])
    return dict(order=ORDER,labels=figures.ARMS,colors=figures.COLORS,names=figures.NAMES,details=figures.DETAIL,
                cases=choose(d),groups=d["groups"],tests=d["tests"],subsets=d["subsets"],selection=d["selection"],
                history=d["history"],
                initial=d["initial"]["totals"],agreement=d["initial"]["paired"],grids=d["grids"],
                subjects=d["subjects"],tracks=d["tracks"],verification=v,ops=ops,photos=photos,
                rows=[pick(r,PUBLIC_FIELDS) for r in d["rows"]],steps=[pick(s,STEP_FIELDS) for s in d["steps"]],
                rejected=[pick(p,("job_id","time_s","reason","observer_enu")) for p in d["rejected"]],
                **synopsis(d))


def html(pack,output):
    template=(HERE/"viewer.html").read_text(encoding="utf-8")
    js="\n".join((HERE/f).read_text(encoding="utf-8") for f in ("viewer.js","route.js"))
    css=(HERE/"viewer.css").read_text(encoding="utf-8")
    data=json.dumps(pack,ensure_ascii=False,separators=(",",":"),allow_nan=False)
    require(not re.search(r"(?i)</script",js),"invalid inline script")
    data=data.replace("<",r"\u003c").replace(">",r"\u003e").replace("&",r"\u0026")
    for key,value in [("/* STYLE */",css),("/* JS */",js),("<!-- DATA -->",data)]:
        require(template.count(key)==1,"missing placeholder")
        template=template.replace(key,value)
    output.write_text(template,encoding="utf8")


def check_data(root,d):
    v=d["verification"]
    require(v["verified"]==60 and v["lidar_runs"]==30 and v["revision"]==FLIGHT and
            len(d["subjects"])==15 and len(d["rows"])==len(d["tracks"])==90 and
            all(r["job_id"] in d["tracks"] for r in d["rows"]),"incomplete run")
    require(all(g["n"]==15 for g in d["groups"].values()) and len(d["tests"])==8,"paired result missing")
    require(read(root/"audit"/"verification.json")==dict(v,ops=d["ops"]),"audit differs")
    require(all(file_hash(root/"bundles"/x["file"])==x["sha256"] for x in v["evidence"]),"bundle changed")
    require(read(root/"summary/cases.json")==choose(d),"changed case selection")
    egg=[r for r in d["initial"]["trials"] if r["episode"]==25]
    require(len(egg)==4 and all(r["choice"]=="A" and r["highest_gain"] and -5.4<r["chosen_m"]<-5.0 and
            -5.4<r["actual_m"]<-5.0 and any(x["site"]=="C" and 4.8<x["delta_m"]<5.0 for x in r["choices"])
            for r in egg),"initial-view example must match measured outcomes")
    tarp=[r for r in d["initial"]["trials"] if r["episode"]==46]
    require(len(tarp)==4 and all(r["first_site"]==r["model_site"]=="A" and not r["proposal_target"] and
            ((r["verified"] and r["verified_view"]==0 and r["action"]=="approach")
             if r["arm"]=="L1" else (not r["verified"] and r["choice"]=="A")) for r in tarp)
            and [r["arm"] for r in d["rows"] if r["period"]==3 and r["episode"]==46 and r["sr"]]==["L1"]
            and round(next(r["dts"] for r in d["rows"] if r["job_id"]=="L1-46"),2)==10.82,
            "first independent target confirmation does not match the paired example")
    demo={r["arm"]:r for r in d["rows"] if r["episode"]==24}
    trash=max((s for s in d["steps"] if s["job_id"]=="L1-24"),key=lambda s:s["step"])
    require(demo["L1"]["detail"]=="unknown_trajectory" and demo["L1"]["entry_stage"]=="approach_only" and
            trash["approach"] and round(trash["previous_target_shift_m"],2)==.37 and
            round(trash["d0_m"],2)==12.87 and round(trash["predicted_range_m"],2)==12.24 and
            demo["F3"]["entry_stage"]=="no_confirmation" and round(demo["F3"]["closest_m"],2)==11.12,
            "near-target stopping example does not match records")
    decisions={k:sorted((s for s in d["steps"] if s["episode"]==24 and s["arm"]==k),
                        key=lambda x:x["step"]) for k in ("P1","F1")}
    before,after=demo["P1"],demo["F1"]
    require([s["site"] for s in decisions["P1"][:2]]==["A","A"] and
            [s["site"] for s in decisions["F1"]]==["A","D","B","B","B"] and
            decisions["P1"][1]["options"]!=decisions["F1"][1]["options"] and before["sr"] and
            after["detail"]=="distance_limit" and
            [round(v,2) for v in (before["dts"],after["closest_m"],before["rms_xy_m"],after["rms_xy_m"],
                                  after["odometry_path_m"],after["path_m"])]==[12.14,24.30,4.16,.16,200.07,208.06],
            "distance and initial choice example does not match records")
    boat=next(r for r in d["rows"] if r["job_id"]=="L1-02")
    issues=next(s["invalid_fields"] for s in d["steps"] if s["job_id"]=="L1-02" and s["step"]=="step-003")
    require(boat["detail"]=="schema_failure" and round(boat["dts"],2)==5.8 and len(issues)==2 and
            all(v["empty_landmarks_passes"] and v["named_candidate"] and v["has_target"] for v in issues),
            "proposal format example does not match records")


def save(root,public=None):
    local=root/"summary"
    d=read(local/"dataset.json")
    check_data(root,d)
    discussion=(root/"研究判断.md").read_text(encoding="utf8")
    require(len(discussion)>180 and "TODO" not in discussion,"write conclusions based on actual trials")
    images=frame_requests(d,choose(d))
    photos=local_frames(root,images)
    write_csv(local/"transitions.csv",[p for test in d["tests"]
              for p in transitions(d,test["base"],test["arm"])])
    plots=root/"plots"
    plots.mkdir(exist_ok=True)
    figures.comparison(d,plots/"comparison.svg")
    for i in sorted(map(int,d["subjects"])):
        figures.episode(d,i,plots/("case-%02d.svg"%i))
    for release in [False,True] if public else [False]:
        base=public if release else root
        if release:
            require(base.resolve()==(HERE.parents[2]/"docs/ego-phase3").resolve(),"release path")
            for name in ("selection.csv","queue.csv","实验协议.md"):
                require(file_hash(base/name)==file_hash(root/"protocol"/name),"protocol changed")
            (base/"plots").mkdir(exist_ok=True)
            for f in sorted(plots.glob("*.svg")):
                require(re.fullmatch(r"case-\d{2}\.svg|comparison\.svg",f.name),"unexpected graphic")
                shutil.copyfile(f,base/"plots"/f.name)
            (base/"tables").mkdir(exist_ok=True)
            for name in TABLES:
                dst=base/"tables"/(name+".csv")
                if name=="trials":
                    write_csv(dst,[pick(r,PUBLIC_FIELDS) for r in d["rows"]])
                else:
                    shutil.copyfile(local/dst.name,dst)
        target=base/("index.html" if release else "交互式报告.html")
        sections=[]
        for paragraph in discussion.splitlines():
            paragraph=paragraph.strip()
            if not paragraph:
                continue
            if paragraph.startswith("**") and paragraph.endswith("**"):
                sections.append(dict(title=paragraph[2:-2],body=[]))
            else:
                if not sections:
                    sections.append(dict(title="如何选下一轮对照",body=[]))
                sections[-1]["body"].append(paragraph.replace("**",""))
        html(dict(payload(d,[] if release else photos),discussion=sections),target)
        (base/("研究报告.md" if release else "综合研究报告.md")).write_text(report(d,discussion,release),encoding="utf8")
        (base/("README.md" if release else "阅读指南.md")).write_text(guide(d,release),encoding="utf8")
        print("published" if release else "local",target.name,target.stat().st_size,"bytes",file_hash(target))


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("dest",type=Path)
    p.add_argument("--public",type=Path)
    args=p.parse_args()
    save(args.dest,args.public)
