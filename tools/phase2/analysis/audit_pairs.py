"""Cross-check frozen A/B inputs and report paired outcomes from independent Gazebo grades."""
import argparse
from collections import Counter, defaultdict
import hashlib
import json
import math
from pathlib import Path
from statistics import median


def load(path):
    return json.loads(path.read_text(encoding="utf-8"))


def search_request_stats(folder):
    paths=sorted(p for pattern in ("cloud-*.json","verify-*.json","reference-crop-*.json")
                 for p in folder.glob("run/step-*/"+pattern))
    calls=[load(p) for p in paths]
    times=[v["seconds"] for v in calls if isinstance(v.get("seconds"),(int,float))]
    usage=[v["usage"] for v in calls if isinstance(v.get("usage"),dict)]
    return dict(requests=len(calls),timed=len(times),seconds=round(sum(times),3),
                longest_request_s=round(max(times),3) if times else None,
                http_failures=sum(v.get("http")!=200 for v in calls),
                format_repairs=sum(bool(v.get("repair_of")) for v in calls),
                tokens_reported=len(usage),total_tokens=sum(v.get("total_tokens") or 0 for v in usage))


def semantic_use(folder):
    stats = dict(sites=0, sites_sent_history=0, directly_scored=0, historically_scored=0, changed_by_history=[])
    for step in sorted((folder / "run").glob("step-*")):
        request = step / "cloud-1.json"
        if not request.is_file():
            continue
        stats["sites"] += 1
        prompt = load(request).get("prompt","")
        prefix = "Previously observed landmarks "
        if prefix in prompt:
            memory, _ = json.JSONDecoder().raw_decode(prompt.rsplit(prefix,1)[-1])
            stats["sites_sent_history"] += bool(memory)
        if (step / "current-ranking.json").exists():
            stats["directly_scored"] += 1
        path = step / "semantic-ranking.json"
        if path.is_file():
            rank = load(path)
            stats["historically_scored"] += bool(rank["used_history"])
            if rank["used_history"] and rank["cloud_site"] != rank["chosen"]:
                stats["changed_by_history"].append(dict(step=step.name,cloud=rank["cloud_site"],selected=rank["chosen"]))
    return stats


def planner_timeouts(folder):
    trace=folder/"run/trace.jsonl"
    if not trace.is_file():
        return []
    authorizations={}
    last_detection={}
    last_odom=None
    failed={}
    with trace.open(encoding="utf-8") as fp:
        for line in fp:
            stamp,label,v=json.loads(line)
            if label=="odom":
                last_odom=v["position"]
            if label=="detect_result" and v.get("mission_id") and v.get("status")=="SUCCEEDED" and v.get("point"):
                last_detection[v["mission_id"]]=(stamp,list(v["point"]))
            if label!="mission" or not v.get("mission_id"):
                continue
            key=(v["mission_id"],v.get("goal_id"))
            if v.get("phase")=="AUTHORIZE" and last_odom and v.get("goal") and key not in authorizations:
                authorizations[key]=(list(last_odom),v["goal"],stamp,last_detection.get(v["mission_id"]))
            if v.get("phase")=="FAILED" and v.get("reason")=="planning_timeout":
                failed[key]=authorizations.get(key)
    if not failed:
        return []
    import re
    logpath=folder/"launch.log"
    log=logpath.read_text(encoding="utf-8",errors="replace") if logpath.is_file() else ""
    raw=re.sub(r"\x1b\[[0-9;]*[A-Za-z]","",log)
    short_goals=[]
    for value in re.findall(r"\ngoal:\s*([^,\n]+),[^\n]*\nClose to goal",raw):
        try:
            xyz=[float(i) for i in value.split()]
        except ValueError:
            continue
        if len(xyz)==3:
            short_goals.append(xyz)
    reports=[]
    for (mission,goal_id),geometry in failed.items():
        rec=dict(mission=mission,goal_id=goal_id)
        if geometry:
            pos,goal,authorized,measurement=geometry
            if measurement:
                observed,target=measurement
                rec.update(detected_target=target,detection_age_wall_s=round(authorized-observed,4),
                           detected_range_at_authorize_m=round(math.dist(pos[:2],target[:2]),4),
                           planned_range_to_detection_m=round(math.dist(goal[:2],target[:2]),4))
            rec.update(odom_at_authorize=pos,requested_goal=goal,step_m=round(math.dist(pos,goal),4),
                       matching_close_to_goal_lines=sum(math.dist(p,goal)<.03 for p in short_goals))
        reports.append(rec)
    return reports


def physical_hold(folder):
    flight_file=folder/"run/flight.json"
    if not flight_file.is_file():
        return None
    flight=load(flight_file)
    mission=flight.get("terminal_mission")
    if not mission:
        return None
    trace=folder/"run/trace.jsonl"
    truth_file=folder/"truth-trajectory.json"
    if not trace.exists() or not truth_file.exists():
        return dict(aligned=False,reason="missing trace")
    odom=[]
    done=land=None
    with trace.open(encoding="utf-8") as fp:
        for line in fp:
            t,label,msg=json.loads(line)
            if label=="odom":
                odom.append((t,msg["stamp"]))
            if done is None and label=="mission" and msg.get("mission_id")==mission and msg.get("phase")=="DONE":
                done=t
            if done is not None and land is None and label=="flight_command" and msg.get("command")=="LAND":
                land=t
    if done is None or land is None or not odom:
        return dict(aligned=False,reason="missing completion, landing or odometry")
    wall_end=min(done+4.,land)
    boundaries=[min(odom,key=lambda q:abs(q[0]-epoch)) for epoch in (done,wall_end)]
    stamps=[b[1] for b in boundaries]
    path=load(truth_file).get("rows",[])
    if (wall_end-done<3.85 or max(abs(b[0]-e) for b,e in zip(boundaries,(done,wall_end)))>.15 or
            len(path)<2 or stamps[1]<=stamps[0] or stamps[0]<path[0][0] or stamps[1]>path[-1][0]):
        return dict(aligned=False,reason="hold boundary coverage insufficient")
    ticks=[row[0] for row in path]
    if any(b<=a for a,b in zip(ticks,ticks[1:])):
        return dict(aligned=False,reason="non-monotonic Gazebo clock")
    from bisect import bisect_left
    def interpolate(stamp):
        idx=min(max(1,bisect_left(ticks,stamp)),len(ticks)-1)
        a,b=path[idx-1],path[idx]
        frac=(stamp-a[0])/(b[0]-a[0])
        return [a[j]+frac*(b[j]-a[j]) for j in range(1,4)]
    inside=[row for row in path if stamps[0]<row[0]<stamps[1]]
    if len(inside)<4 or max(b-a for a,b in zip([stamps[0]]+[x[0] for x in inside],
                                                  [x[0] for x in inside]+[stamps[1]]))>.50:
        return dict(aligned=False,reason="Gazebo sample gap")
    xyz=[interpolate(stamps[0])]+[q[1:4] for q in inside]+[interpolate(stamps[1])]
    excursion=max(math.dist(pos[:2],xyz[0][:2]) for pos in xyz)
    return dict(aligned=True,wall_seconds=round(wall_end-done,3),sim_seconds=round(stamps[1]-stamps[0],3),
                samples=len(inside),gazebo_xy_excursion_m=round(excursion,4),within_xy_limit=excursion<.20,
                gazebo_height_span_m=round(max(p[2] for p in xyz)-min(p[2] for p in xyz),4),
                mavros_reported_xy_excursion_m=flight.get("hold_max_drift"))


def first_view_pose(folder):
    first=folder/"run/step-00/views.json"
    truth=folder/"truth-trajectory.json"
    if not first.is_file() or not truth.is_file():
        return None
    frames=load(first).get("frames",[])
    rows=load(truth).get("rows",[])
    if not frames or not rows:
        return None
    fr=frames[0]
    closest=min(rows,key=lambda r:abs(r[0]-fr["stamp"]))
    if abs(closest[0]-fr["stamp"])>.30:
        return None
    return closest[1:4],fr["pose"][3]


def audit(batch):
    manifest = load(batch / "manifest.json")
    cases = manifest["cases"]
    errors = []
    pending = []
    groups = defaultdict(list)
    for case in cases:
        groups[(case["kind"], case["pair"])].append(case)
    if len(cases) != 30 or len(groups) != 15:
        errors.append("Expected 30 cases in 15 pairs")
    if len({case["id"] for case in cases}) != len(cases):
        errors.append("Duplicate case IDs")
    for fname, expected in manifest["task_hashes"].items():
        path = batch / "task-specifications" / fname
        if hashlib.sha256(path.read_bytes()).hexdigest() != expected:
            errors.append("Changed shared instruction receipt " + fname)
    graded = {}
    semantic = {}
    search_calls = {}
    truth_holds = {}
    planning_timeouts = {}
    reasons = Counter()
    for case in cases:
        folder = batch / case["id"]
        gradefile = folder / "independent-grade.json"
        if not gradefile.exists():
            pending.append(case["id"])
            continue
        g = load(gradefile)
        graded[case["id"]] = g
        problems = []
        timeouts=planner_timeouts(folder)
        if timeouts:
            planning_timeouts[case["id"]]=timeouts
        truth_hold=physical_hold(folder)
        if truth_hold is not None:
            truth_holds[case["id"]]=truth_hold
        search_calls[case["id"]]=search_request_stats(folder)
        sem = semantic_use(folder)
        semantic[case["id"]] = sem
        if case["arm"] == "A" and (sem["sites_sent_history"] or sem["historically_scored"]):
            problems.append("history in control arm")
        recorded = load(folder / "case.json")
        if recorded.get("commit") != manifest["commit"] or any(recorded.get(k) != v for k, v in case.items()):
            problems.append("case metadata")
        if not (folder / "ground.txt").is_file():
            problems.append("missing ground receipt")
        if not (folder / "commit.txt").is_file() or (folder / "commit.txt").read_text(encoding="utf-8").strip() != manifest["commit"]:
            problems.append("deployed Git commit")
        hashfile = folder / "source-sha256.txt"
        actual = {}
        if hashfile.exists():
            for line in hashfile.read_text(encoding="utf-8").splitlines():
                digest, filename = line.split(maxsplit=1)
                actual[Path(filename).name] = digest
        if actual != manifest["sources"]:
            problems.append("deployed source hashes")
        taskfiles = list((folder / "run").glob("task-*.json"))
        if any((folder / "run").glob("step-*/decision.json")) and len(taskfiles) != 1:
            problems.append("missing or duplicate shared instruction")
        for task in taskfiles:
            rec = load(task)
            if task.name not in manifest["task_hashes"] or rec.get("shared_from") != task.name:
                problems.append("instruction shared provenance")
            elif rec["parsed"] != load(batch / "task-specifications" / task.name)["parsed"]:
                problems.append("parsed instruction differed")
        if g["passed"] != all(g["checks"].values()):
            problems.append("grade consistency")
        if not g["passed"]:
            reasons[g.get("failure") or g["outcome"]] += 1
        if problems:
            errors.append({"id": case["id"], "problems": problems})
    pairs = []
    for (kind, number), pair in groups.items():
        settings = {(c["seed"],c["mirror"],c["task"]) for c in pair}
        if len(pair) != 2 or {c["arm"] for c in pair} != {"A","B"} or len(settings) != 1:
            errors.append({"pair": [kind,number], "problem":"different inputs"})
            continue
        if any(c["id"] not in graded for c in pair):
            continue
        arms = {c["arm"]:graded[c["id"]] for c in pair}
        a, b = arms["A"], arms["B"]
        label = ("both" if a["passed"] else "B_only") if b["passed"] else ("A_only" if a["passed"] else "neither")
        delta = {}
        for key in ("path_m","seconds","api_attempts","observation_sites"):
            if a.get(key) is not None and b.get(key) is not None:
                delta[key] = round(b[key] - a[key],3)
        measured={c["arm"]:first_view_pose(batch/c["id"]) for c in pair}
        pose_gap=heading_gap=None
        if all(measured.values()):
            pose_gap=round(math.dist(measured["A"][0],measured["B"][0]),3)
            angle=measured["A"][1]-measured["B"][1]
            heading_gap=round(abs(math.degrees(math.atan2(math.sin(angle),math.cos(angle)))),2)
        pairs.append(dict(kind=kind, pair=number, outcome=label, B_minus_A=delta,
                          first_view_gazebo_body_separation_m=pose_gap,first_view_optical_yaw_difference_deg=heading_gap))
    results = {}
    for kind in ("single","dual","absent","all"):
        subset = [p for p in pairs if kind == "all" or p["kind"] == kind]
        both = [p for p in subset if p["outcome"] == "both"]
        results[kind] = dict(outcomes=dict(Counter(p["outcome"] for p in subset)), median_delta_when_both_passed={})
        for key in ("path_m","seconds","api_attempts","observation_sites"):
            vals = [p["B_minus_A"][key] for p in both if key in p["B_minus_A"]]
            if vals:
                results[kind]["median_delta_when_both_passed"][key] = round(median(vals),3)
    return dict(commit=manifest["commit"], complete=len(graded)==30, graded=len(graded), pending=pending, semantic_use=semantic, search_requests=search_calls, physical_holds=truth_holds, planning_timeouts=planning_timeouts,
                evidence_errors=errors, failed_outcomes=dict(reasons), groups=results, pairs=pairs,
                shared_instruction_api_attempts=len(list((batch/"task-specifications").glob("parse-*.json"))))


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("batch",type=Path)
    p.add_argument("out",type=Path)
    args = p.parse_args()
    result = audit(args.batch)
    args.out.write_text(json.dumps(result,indent=2,ensure_ascii=False),encoding="utf-8")
    print(json.dumps({key:result[key] for key in ("complete","graded","evidence_errors","groups")},ensure_ascii=False))
