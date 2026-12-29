"""Offline phase-one audit. No Web, simulator, subject annotations, images or inference."""
import argparse
from collections import Counter
import csv
import hashlib
import json
import math
from pathlib import Path
from statistics import median

import numpy as np

from adapters.airsim.ego import LIMITS
from adapters.airsim.field import DEFAULT_GEO, dipole_declination
from adapters.airsim.stack import PX4_REV
from navigation_core.bspline import BSpline
from navigation_core.continuous import MOTION, settled_leg
from navigation_core.storage import write_json
from .heading import summarize


def require(ok, message):
    if not ok:
        raise ValueError(message)


def table(path, rows):
    with path.open("w", newline="", encoding="utf-8-sig") as stream:
        w = csv.DictWriter(stream, fieldnames=list(rows[0]), lineterminator="\n")
        w.writeheader()
        w.writerows(rows)


def csvrows(path):
    with path.open(encoding="utf-8-sig") as stream:
        return list(csv.DictReader(stream))


def readlog(path):
    return [json.loads(line) for line in path.read_bytes().splitlines()]


def rms(x):
    return float(np.sqrt(np.mean(np.sum(x[:,:2]**2,axis=1))))


def frame(job, events, track):
    reg, = (q for q in events if q["event"]=="registered")
    xyz = np.asarray([r["local_enu"] for r in track])
    # Post-flight evaluation only. Neither the replay nor the real planner uses
    # the simulated world pose to generate a waypoint or control signal.
    world = np.asarray([r["ned"] for r in track])[:,[1,0,2]]*[1.,1.,-1.]
    d = np.asarray(reg["translation"])
    matrix = np.asarray(reg["transform"])
    anchor = np.asarray(reg["origin"])
    desired = matrix@anchor+d
    old = xyz@matrix.T+d
    new = xyz-anchor+desired
    extent = float(np.max(np.linalg.norm((world-world[0])[:,:2],axis=1)))
    return dict(job=job, samples=len(track), max_displacement_m=extent,
                old_deg=math.degrees(math.atan2(matrix[1,0],matrix[0,0])),
                old_xy_rms_m=rms(old-world), translated_xy_rms_m=rms(new-world),
                displacement_only_rms_m=rms((new-new[0])-(world-world[0])),
                old_end_xy_m=math.dist(old[-1,:2],world[-1,:2]),
                translated_end_xy_m=math.dist(new[-1,:2],world[-1,:2]))


def check_history(full, target):
    diag = full/"第一阶段诊断"
    old = csvrows(diag/"requests.csv")
    readings = csvrows(diag/"headings.csv")
    planned = {(q["id"],int(q["goal"])):q for q in old}
    require(len(planned)==len(old),"duplicate request keys")
    results, translations, paths = [], [], {}
    hashes = hashlib.sha256()
    for arm in ("A4","P1","P3"):
        for i in range(51):
            job = "%s-%02d"%(arm,i)
            f, = (full/"raw"/"raw"/job).glob("try-*/CabinLake/*/*/*/mission/*/attempt-*/events.jsonl")
            events = readlog(f)
            track = f.with_name("trajectory.jsonl")
            hashes.update(f.read_bytes())
            hashes.update(track.read_bytes())
            translations.append(frame(job, events, readlog(track)))
            paths[job] = (f, track)
            prev = request = ack = None
            for event in events:
                if event["event"]=="local_goal":
                    prev, request = request, event
                if event["event"]!="plan":
                    continue
                q = planned.pop((job,event["goal"]))
                reason = "ok" if event["ok"] else event["reason"]
                require(reason==q["result"],job+" inconsistent planner result")
                start, point, dest = (request[k] for k in ("start","goal","destination"))
                length = math.dist(start, point)
                require(abs(length-float(q["request_m"])) < .00001, job+" request misalignment")
                # One-step counterfactual conditional on the original prefix.
                # A successful spline is insufficient by itself. Require actual
                # progress and a later stationary reissue on the same leg.
                repeat = bool(prev and ack is prev and
                    prev["generation"]==request["generation"] and math.dist(prev["goal"],point)<1e-6
                    and math.dist(prev["destination"],dest)<1e-6
                    and math.dist(start,dest)<math.dist(prev["start"],dest)-.05)
                eligible = repeat and math.dist(prev["goal"],dest)<1e-6
                would_settle = repeat and settled_leg(prev["goal"],dest,start)
                results.append(dict(job=job, goal=event["goal"], original=reason, repeated=int(repeat),
                                    endpoint=int(eligible), stable8=int(q["stable8"]),
                                    gap_m=length, send_estimate_m=float(q["send_estimate_m"]),
                                    terminal=int(q["last_failure"]),
                                    would_settle=int(would_settle), slots=int(q["slots"]),
                                    observed_ms=float(q["elapsed_ms"]), close_loops=int(q["too_close"])))
                ack = request if event["ok"] else None
    require(not planned,"not all historical requests were used")
    table(target/"history_checks.csv",results)
    table(target/"frames.csv",translations)
    lengths = [r["send_estimate_m"] for r in results if not r["would_settle"]
               and r["original"]=="spline_outside_limits"]
    write_json(target/"lengths.json", lengths)
    moving = [q for q in translations if q["max_displacement_m"]>=5.]
    midpoint = median(q["old_xy_rms_m"] for q in moving)
    example = min(moving, key=lambda q: abs(q["old_xy_rms_m"]-midpoint))
    f, track = paths[example["job"]]
    reg, = (r for r in readlog(f) if r["event"]=="registered")
    samples = readlog(track)
    origin = np.asarray(samples[0]["ned"])[[1,0]]
    d = np.asarray(reg["translation"])
    rotation = np.asarray(reg["transform"])
    anchor = np.asarray(reg["origin"])
    relative = []
    for index in np.unique(np.linspace(0,len(samples)-1,200).astype(int)):
        s = samples[index]
        local = np.asarray(s["local_enu"])
        old_xy = (rotation@local+d)[:2]-origin
        new_xy = (local-anchor+rotation@anchor+d)[:2]-origin
        world_xy = np.asarray(s["ned"])[[1,0]]-origin
        relative.append(dict(job=example["job"], s=s["s"], x=world_xy[0], y=world_xy[1],
                             old_x=old_xy[0], old_y=old_xy[1], new_x=new_xy[0], new_y=new_xy[1]))
    table(target/"example.csv",relative)
    sensitivity = []
    for cm in (18,19,20,21,22,23,24,25,26,28,30,35):
        selected = [r for r in results if r["endpoint"] and r["gap_m"]<=cm/100.]
        counts = Counter(r["original"] for r in selected)
        sensitivity.append(dict(cm=cm, timeout=counts["planner_timeout"],
                                limits=counts["spline_outside_limits"], accepted=counts["ok"],
                                other=len(selected)-sum(counts[k] for k in ("ok","spline_outside_limits","planner_timeout"))))
    table(target/"sensitivity.csv",sensitivity)
    concurrency = []
    for stable in (False,True):
        for slot in (1,2,3):
            subset = [q for q in results if q["slots"]==slot and (q["stable8"] or not stable)]
            times = sorted(q["observed_ms"] for q in subset if q["original"]=="ok")
            concurrency.append(dict(slots=slot, stable=stable, n=len(subset),
                                    timeout=sum(q["original"]=="planner_timeout" for q in subset),
                                    limit=sum(q["original"]=="spline_outside_limits" for q in subset),
                                    accepted=len(times), median_ms=median(times), p95_ms=times[int(len(times)*.95)]))
    table(target/"concurrency.csv",concurrency)
    timeouts = [r for r in results if r["original"]=="planner_timeout"]
    require(all(q["close_loops"]>0 for q in timeouts),"new timeout mechanism in historical input")
    require(len(translations)==153 and len(readings)==12,"expected frozen phase one")
    dec = dipole_declination(DEFAULT_GEO["Latitude"],DEFAULT_GEO["Longitude"])
    def middle(key):
        return median(float(r[key]) for r in readings)
    return dict(phase1_sha256=hashes.hexdigest(), jobs=len(translations), requests=len(results),
                samples=sum(x["samples"] for x in translations), moving=len(moving),
                counts=dict(Counter(q["original"] for q in results)),
                terminal=dict(Counter(q["original"] for q in results if q["terminal"])),
                terminal_settled=dict(Counter(q["original"] for q in results if q["terminal"] and q["would_settle"])),
                concurrency=concurrency, sensitivity=sensitivity, example=example,
                timeout_gap_m=[func(r["gap_m"] for r in timeouts) for func in (min,median,max)],
                residual_limit_lengths=len(lengths),
                timeout_iterations=sum(q["close_loops"] for q in results if q["original"]=="planner_timeout"),
                would_settle=dict(Counter(q["original"] for q in results if q["would_settle"])),
                timeout_wait_s=sum(q["observed_ms"] for q in results if q["original"]=="planner_timeout")/1000.,
                original_map_deg=median(q["old_deg"] for q in moving),
                rms_m={k:median(r[k] for r in moving) for k in
                       ("old_xy_rms_m","translated_xy_rms_m","displacement_only_rms_m")},
                magnetic=dict(ulog_n=len(readings), model_deg=dec, measured_deg=middle("gate_mag_deg"),
                              lookup_deg=middle("table_deg"), previous_bias_deg=middle("gate_bias")))


def load_json(path):
    return json.loads(path.read_bytes())


def check_grid(jetson, target, before, after, filename):
    pairs = []
    tables = []
    for case in (before, after):
        folder = jetson/case
        summary = load_json(folder/"summary.json")
        require(summary["real_planner"] and not (summary["controller"] or summary["rendered"]), case)
        records = readlog(folder/"events.jsonl")
        curves = [r for r in records if r["event"]=="bench_curve"]
        # Re-evaluate the saved knots, independently of acceptance in the adapter.
        for e in curves:
            curve = BSpline(e["xyz"], e["knots"], e["degree"])
            require(curve.degree==3 and all(x<y for x,y in zip(curve.knots,curve.knots[1:])), "unexpected knot series")
            v = curve.derivative()
            acc = v.derivative()
            # Linear acceleration on every span. For these simple cubic
            # splines the maximum norm occurs at a boundary of a knot interval.
            amax = max(math.hypot(*p) for p in acc.points)
            sample_max = max(math.hypot(*vals) for _,_,_,vals in curve.samples())
            knot_max = max(math.hypot(*acc.evaluate(t-curve.begin)) for t in curve.knots
                           if curve.begin<=t<=curve.end)
            require(abs(sample_max-e["accel"])<1.e-8 and abs(knot_max-amax)<1.e-8,
                    "accelerations disagree")
            e["a_peak"] = amax
            # The convex hull of velocity control points certifies every
            # intermediate speed, even if a sample misses the actual peak.
            e["v_bound"] = max(math.hypot(*p) for p in v.points)
            require(e["v_bound"]<=LIMITS["speed_mps"] and all(
                abs(p[0])<=LIMITS["x_m"] and abs(p[1])<=LIMITS["y_m"] and abs(p[2])<=LIMITS["z_m"]
                for p in curve.points), "position/speed not certified")
        rowset = {}
        for row in summary["rows"]:
            key = (row["distance"],row["vx"])
            require(key not in rowset, "duplicate bench condition")
            rowset[key] = dict(row)
        for e in curves:
            row = rowset[e["distance"],e["vx"]]
            require("a_peak" not in row and e["result"]==row["result"], "duplicate/mismatched curve")
            require(abs(e["accel"]-row["accel"])<1.e-8, "unmatched curve")
            row["a_peak"] = e["a_peak"]
            row["v_bound"] = e["v_bound"]
        require(len(curves)==sum(r["result"] in ("ok","spline_outside_limits") for r in rowset.values()),
                "missing control points")
        require(Counter(q["result"] for q in rowset.values())==summary["counts"], "bench count mismatch")
        tables.append(rowset)
    a,b = tables
    require(a.keys()==b.keys(),"different bench inputs")
    for key, r in a.items():
        s = b[key]
        entry = dict(distance_m=key[0], start_vx_mps=key[1])
        for side,j in (("before",r),("after",s)):
            for field in ("result","elapsed_s","duration","speed","accel","a_peak","v_bound","requests"):
                entry[side+"_"+field] = j.get(field)
        if key[0]>=MOTION["ego_min_request_m"]:
            require(s["result"]=="ok" and s["a_peak"]<=LIMITS["acceleration_mps2"]
                    and s["v_bound"]<=LIMITS["speed_mps"], "unsafe or missing new spline")
        else:
            require(s["result"]=="goal_too_close" and s["requests"]==0,"unexpected movement")
        pairs.append(entry)
    table(target/filename,pairs)
    info = dict(n=len(pairs), inputs=[before,after])
    for label, rows in zip(("before","after"),tables):
        limits = [r for r in rows.values() if r["result"]=="spline_outside_limits"]
        info[label] = dict(counts=dict(Counter(q["result"] for q in rows.values())),
                           max_velocity=max(q.get("speed",0.) for q in rows.values()),
                           velocity_bound=max(q.get("v_bound",0.) for q in rows.values()),
                           latency_ms=median(q["elapsed_s"]*1000. for q in rows.values()),
                           duration_s=median(q["duration"] for q in rows.values() if "duration" in q),
                           peak_acceleration=max(q.get("a_peak",0.) for q in rows.values()),
                           between_samples=[dict(distance=r["distance"],vx=r["vx"],
                                                sampled=r["accel"],peak=r["a_peak"])
                                            for r in rows.values() if r["result"]=="ok"
                                            and r["accel"]<=LIMITS["acceleration_mps2"]<r["a_peak"]],
                           over_accel_only=sum(q["accel"]>1.2 and q["speed"]<=.95 and q["xy"]<=19. and q["z"]<=3.5 for q in limits))
    return info


def check_heading(jetson, target):
    runs = {}
    for label, folder in (("old","stock-02"),("new","dipole-02"),("coupled","coupled-02")):
        path = jetson/folder
        run = load_json(path/"summary.json")
        require(run["px4"]==PX4_REV and not run["rendered"] and not run["armed"]
                and run["sensor_frames"]==15000 and run["actuator_telemetry"]>10000
                and not (run["sensor_stale"] or run["polling_timeouts"]), "incomplete SITL fixture")
        samples = [(float(q["sensor_s"]),float(q["mavros_yaw_ned_deg"])) for q in csvrows(path/"headings.csv")]
        require(len(samples)==run["mavros_samples"] and summarize(samples)==run["windows"],
                "window recomputation disagrees")
        require((run["mode"]=="stock")==(label=="old"),"unexpected magnetic profile")
        if label!="old":
            decl = dipole_declination(DEFAULT_GEO["Latitude"],DEFAULT_GEO["Longitude"])
            require(abs(run["configured_declination_deg"]-decl)<1.e-8, "mismatched scene")
        runs[label] = run
    require(len(set(x["input_hash"] for x in runs.values()))==1, "nonidentical input streams")
    plans = runs["coupled"]["plans"]
    log = readlog(jetson/"coupled-02"/"events.jsonl")
    curves = [s for s in log if s["event"]=="spline"]
    require(len(plans)==len(curves)==5 and
            all(e["ok"] for e in log if e["event"]=="plan"), "coupled plan count")
    rows = []
    for i, (plan,curve) in enumerate(zip(plans,curves)):
        record = dict(hold=i+1, reference_deg=plan["ned_deg"])
        for label, run in runs.items():
            w = run["windows"][i]
            require(w["ned_deg"]==plan["ned_deg"],"different reference angles")
            record.update({label+"_"+f:w[f] for f in ("n","signed_deg","max_abs_deg")})
        xyz = np.asarray(curve["samples"])
        v = xyz[-1,1:]-xyz[0,1:]
        residual = math.remainder(math.degrees(math.atan2(v[0],v[1]))-plan["ned_deg"],360.)
        distance = math.hypot(*v)
        require(abs(residual-plan["signed_error_deg"])<1.e-7 and abs(residual)<=2.
                and abs(distance-plan["curve_displacement_m"])<1.e-7 and
                abs(distance-plan["desired_m"])<=.08, "mismatch at planning boundary")
        record.update(plan_deg=residual, requested_m=plan["desired_m"], planned_m=distance)
        rows.append(record)
    table(target/"yaw.csv", rows)
    summary = dict(rows=rows, input_sha256=runs["old"]["input_hash"], sensor_frames=runs["old"]["sensor_frames"],
                   peak_plan_deg=max(abs(q["plan_deg"]) for q in rows), px4=PX4_REV,
                   max_length_error_m=max(abs(q["planned_m"]-q["requested_m"]) for q in rows))
    for k,run in runs.items():
        values = [abs(w["signed_deg"]) for w in run["windows"]]
        summary[k] = dict(median_abs_deg=median(values), worst_hold_deg=max(values),
                          max_abs_deg=max(w["max_abs_deg"] for w in run["windows"]),
                          mavros_samples=run["mavros_samples"], sensor_stale=run["sensor_stale"],
                          polling_timeouts=run["polling_timeouts"], armed=run["armed"])
    require(summary["new"]["max_abs_deg"]<1. and summary["coupled"]["max_abs_deg"]<1.
            and summary["old"]["median_abs_deg"]>6., "did not reproduce / correct original bias")
    return summary


def check_motion(jetson):
    loop = load_json(jetson/"loop-02"/"summary.json")
    path = csvrows(jetson/"loop-02"/"motion.csv")
    samples = np.asarray([[float(r[k]) for k in ("t","x","y","z","vx","vy","vz")] for r in path])
    peak = float(np.max(np.linalg.norm(samples[:,4:],axis=1)))
    require(np.all(np.diff(samples[:,0])>0) and abs(peak-loop["max_speed_mps"])<.00001
            and peak<=MOTION["speed_mps"], "motion samples inconsistent")
    records = readlog(jetson/"loop-02"/"events.jsonl")
    plans = [r for r in records if r["event"]=="plan"]
    gaps = [r["gap_m"] for r in records if r["event"]=="settled_leg"]
    require(loop["real_planner"] and not (loop["rendered"] or loop["controller"])
            and len(samples)==loop["observations"] and loop["closure_m"]<=MOTION["ego_settled_m"]
            and not loop["failed"] and len(plans)==loop["successful_plans"]
            and len(gaps)==len(loop["corners"])==6 and gaps==loop["leg_gaps_m"]
            and max(gaps)<=MOTION["ego_settled_m"], "return loop incomplete")
    defenses = []
    for case in ("flat-01","climb-01"):
        leaf = jetson/case
        s = load_json(leaf/"summary.json")
        require(not (s["airsim_rendered"] or s["controller_connected"])
                and len(csvrows(leaf/"motion.csv"))==s["samples"]
                and s["successful_goals"]==len(s["goals"])
                and s["blocked"]==s["occupied"]=="invalid_or_occupied_goal"
                and s["obstacle_motion_m"]==0., "unexpected obstacle motion")
        rejections = Counter(r["reason"] for r in readlog(leaf/"events.jsonl")
                             if r["event"]=="plan" and not r["ok"])
        require(rejections["invalid_or_occupied_goal"]==2 and
                rejections["unknown_trajectory"]==s["reobservations"], "inconsistent guard record")
        defenses.append(dict(case=case, goals=s["successful_goals"], samples=s["samples"],
                             map_sessions=s["map_sessions"], rejections=dict(rejections),
                             obstacle_motion_m=s["obstacle_motion_m"]))
    return dict(loop=loop, guards=defenses)


def check_drift(jetson, target):
    conditions = (.17, .185, .195, .215, .24, .245, .255, .31, .365)
    table_rows = []
    for iteration in ("02","03"):
        paired = [dict(iteration=int(iteration), first_hold_m=d) for d in conditions]
        for side, code in (("before", "baseline"), ("after", "src")):
            path = jetson/("drift-%s-%s"%(code,iteration))
            summary = load_json(path/"summary.json")
            events = readlog(path/"events.jsonl")
            rows = summary["rows"]
            require(summary["real_planner"] and not summary["controller"] and not summary["rendered"]
                    and len(rows)==len(conditions), "wrong brake fixture")
            if iteration=="03":
                require(summary["observations"]==len(csvrows(path/"motion.csv")), "motion count mismatch")
            starts = [i for i,r in enumerate(events) if r["event"]=="decision" and r["action"]["kind"]=="visit"]
            require(len(starts)==len(conditions), "missing local intention")
            for i,(d,record) in enumerate(zip(conditions,rows)):
                subset = events[starts[i]:starts[i+1] if i+1<len(starts) else len(events)]
                perturbation, = (r for r in subset if r["event"]=="synthetic_drift")
                plans = [r for r in subset if r["event"]=="plan"]
                goals = [r for r in subset if r["event"]=="local_goal"]
                failures = [r for r in subset if r["event"]=="replan" and "consecutive" in r]
                require(record["first_hold_m"]==perturbation["first_hold_m"]==d
                        and record["local_goals"]==len(goals) and record["plans"]==len(plans) and plans[0]["ok"]
                        and record["result"]==(failures[-1]["reason"] if failures else "completed"),
                        "brake trace mismatch")
                # navigate() holds once after the local intention was drawn.
                # Allow 0.1 mm for the decaying simulated inertia during this hold.
                nominal = math.dist(goals[0]["start"], goals[0]["goal"])
                require(abs(nominal-1.2)<1.e-4, "wrong nominal distance")
                paired[i][side+"_start_distance_m"] = nominal
                if len(goals)>1:
                    require(abs(math.dist(goals[1]["start"], goals[1]["goal"])-d)<.002, "wrong reissue distance")
                if d>.35:
                    require(record["result"]=="arrival_drift", "drift protection lost")
                elif side=="after":
                    require(record["result"]=="completed" and record["end_gap_m"]<=MOTION["ego_settled_m"]
                            and len(goals)==1+int(d>MOTION["ego_settled_m"])
                            and record["hysteresis"]==(MOTION["arrival_m"]<d<=MOTION["ego_settled_m"]),
                            "wrong arrival gating")
                for k in ("result","local_goals","hysteresis","elapsed_s","end_gap_m"):
                    paired[i][side+"_"+k] = record[k]
        table_rows.extend(paired)
    table(target/"drift.csv",table_rows)
    rows = table_rows[-len(conditions):]
    require(all(row["before_result"]==first["before_result"] and row["after_result"]==first["after_result"]
                for row,first in zip(rows,table_rows)), "repetition disagrees")
    return dict(rows=rows, repeats=2, conditions=len(rows),
                before=dict(Counter(r["before_result"] for r in rows)),
                after=dict(Counter(r["after_result"] for r in rows)))


def check_minimum(jetson):
    result = []
    for case, outcome, n in (("before-01","planner_timeout",1),("seed-01","goal_too_close",1),
                             ("after-01","goal_too_close",0)):
        data = load_json(jetson/case/"summary.json")
        sample, = [r for r in data["rows"] if r["distance"]<.2]
        require(sample["distance"]==.19 and sample["result"]==outcome and sample["requests"]==n,
                "minimum-length rejection failed")
        event = "plan" if n else "request_skipped"
        signals = readlog(jetson/case/"events.jsonl")
        require(any(r["event"]==event and r.get("reason")==outcome for r in signals),
                "missing minimum-length reason")
        result.append(dict(case=case, reason=outcome, sent=n, ms=sample["elapsed_s"]*1000))
    return result


def series(target, jetson):
    def columns(file, keys, step=1):
        seq = csvrows(file)
        selected = seq[::step]
        if selected[-1] is not seq[-1]:
            selected.append(seq[-1])
        return [[round(float(row[k]),6) if row[k] else None for k in keys] for row in selected]
    geom = ["distance_m","start_vx_mps","before_a_peak","after_a_peak","before_duration","after_duration",
            "before_accel","after_accel"]
    case, = [r for r in readlog(jetson/"lengths-baseline-01"/"events.jsonl")
             if r["event"]=="bench_curve" and r["distance"]==.28019 and r["vx"]==.05]
    curve = BSpline(case["xyz"],case["knots"],case["degree"])
    acc = curve.derivative().derivative()
    def entire_spline(source):
        row, = [r for r in readlog(jetson/source/"events.jsonl") if r["event"]=="bench_curve"
                and r["distance"]==.28019 and r["vx"]==.05]
        c = BSpline(row["xyz"],row["knots"],row["degree"])
        a = c.derivative().derivative()
        times = sorted(set([float(t) for t in np.linspace(0,c.duration,301)] +
                           [t-c.begin for t in c.knots if c.begin<=t<=c.end]))
        return dict(line=[[round(t,8),round(math.hypot(*a.evaluate(t)),8)] for t in times],
                    sampled=[[round(t,8),round(math.hypot(*v),8)] for t,_,_,v in c.samples()])
    curve_pair = [entire_spline(x) for x in ("lengths-baseline-01","lengths-src-01")]
    points = sorted(set([i/1000. for i in range(850,1051,2)] +
                        [k-curve.begin for k in curve.knots if .85<=k-curve.begin<=1.05]))
    detail = [[round(t,8),round(math.hypot(*acc.evaluate(t)),8)] for t in points]
    ticks = [[round(t,8),round(math.hypot(*a),8)] for t,_,_,a in curve.samples() if .85<=t<=1.05]
    return dict(grid=columns(target/"grid.csv",geom), lengths=columns(target/"lengths.csv",geom),
                detail=detail, ticks=ticks, curve_pair=curve_pair,
                track=columns(target/"example.csv",["s","x","y","old_x","old_y","new_x","new_y"]),
                loop=columns(jetson/"loop-02"/"motion.csv",["t","x","y","vx","vy"],4))


def validation_cases(full, target):
    # Post-run evaluation only. Export no language, target, camera or start data.
    outcomes = {q["方案"][:2]+"-"+q["题号"].zfill(2): int(q["成功"])
                for q in csvrows(full/"第一阶段逐题对照.csv") if q["方案"] in ("A4-EGO","P1-EGO","P3-EGO")}
    checks = csvrows(target/"history_checks.csv")
    by_id = {(r["job"],int(r["goal"])):r for r in checks}
    lost = {r["job"] for r in checks if r["original"]=="ok" and r["would_settle"]=="1" and outcomes[r["job"]]}
    require(len(outcomes)==153 and lost=={"P1-02","P1-30"}, "unexpected positive controls")
    cases = []
    for job, goal, label in (("A4-12",70,"近点重复超时"),("A4-10",40,"停稳后重复超限"),
                 ("A4-39",25,"仍需规划的短段"),("A4-24",32,"未知空间保护"),
                 ("P1-48",28,"长距离坐标对齐"),("P1-02",19,"原成功的微调"),
                 ("P1-30",10,"原成功的末段微调"),("A4-31",None,"原成功的短任务")):
        row = by_id.get((job,goal))
        require((goal is None)==(row is None),"wrong probe case")
        cases.append(dict(job=job, focus=label, old_task_success=outcomes[job], old_request=goal,
                          original=row["original"] if row else None,
                          initial_gap_cm=round(100*float(row["gap_m"]),2) if row else None,
                          would_settle=int(row["would_settle"]) if row else None))
    table(target/"validation.csv",cases)
    return cases


def main(full, out, history_only=False):
    target, jetson = out/"offline", out/"jetson"
    target.mkdir(parents=True, exist_ok=True)
    history = check_history(full,target)
    write_json(target/"history.json",history)
    if history_only:
        return history
    grid = check_grid(jetson,target,"before-01","after-01","grid.csv")
    lengths = check_grid(jetson,target,"lengths-baseline-01","lengths-src-01","lengths.csv")
    expected = sorted(load_json(target/"lengths.json"))
    for vx in (-.05,0.,.05):
        require(sorted(float(r["distance_m"]) for r in csvrows(target/"lengths.csv")
                       if float(r["start_vx_mps"])==vx)==expected,"wrong short-leg distances")
    require(grid["n"]==136 and lengths["n"]==len(expected)*3, "incomplete grids")
    suites = load_json(out/"logs"/"final"/"summary.json")
    require(len(suites)>=10 and all(x["passed"] and x["n"]>0 and not x["skipped"] for x in suites),
            "expected full local test suite")
    precheck = load_json(out/"audit"/"airsim-dry-run.json")
    require(precheck["stage"]=="smoke" and not (precheck["executed"] or precheck["scored"] or precheck["call_limit"])
            and abs(precheck["declination_deg"]-history["magnetic"]["model_deg"])<1.e-8, "wrong smoke plan")
    receipt = out/"audit"/"received-sha256.json"
    if receipt.is_file():
        recorded = load_json(receipt)
        require(recorded["verified"] and recorded["no_active_simulation"], "incomplete transfer")
        for label, digest in recorded["sha256"].items():
            if label.startswith("runs/"):
                p = jetson/label[5:]
            elif label.startswith("src/"):
                p = Path(__file__).resolve().parents[3]/label[4:]
            else:
                continue
            require(hashlib.sha256(p.read_bytes()).hexdigest()==digest, "local copy changed: "+label)
    result = dict(schema=1, history=history, grid=grid, lengths=lengths, minimum=check_minimum(jetson),
                  drift=check_drift(jetson,target), motion=check_motion(jetson),
                  heading=check_heading(jetson,target), series=series(target,jetson),
                  cases=validation_cases(full,target),
                  suites=suites, unit_count=sum(x["n"] for x in suites),
                  policy=dict(arrival=MOTION["arrival_m"], settled=MOTION["ego_settled_m"],
                              minimum=MOTION["ego_min_request_m"], limits=LIMITS),
                  executed_airsim=precheck["executed"], base="4f8289fd162882e58a2b170fa3c97c47a2556d59")
    # Only relative, decimated series and diagnostics enter the portable report.
    write_json(out/"metrics.json",result)
    sources = [p for name in ("before-01","seed-01","after-01","lengths-baseline-01","lengths-src-01",
                             "flat-01","climb-01","loop-02","stock-02","dipole-02","coupled-02",
                             "drift-baseline-02","drift-src-02","drift-baseline-03","drift-src-03")
               for p in (jetson/name).iterdir() if p.is_file()]
    sources += [out/"audit"/"airsim-dry-run.json",out/"logs"/"final"/"summary.json"]
    if receipt.is_file():
        sources.append(receipt)
    table(out/"audit"/"inputs.csv", [dict(file=p.relative_to(out).as_posix(), bytes=p.stat().st_size,
                                          sha256=hashlib.sha256(p.read_bytes()).hexdigest()) for p in sorted(sources)])
    return result


if __name__=="__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--full",type=Path,required=True,help="read-only root containing phase one")
    p.add_argument("--out",type=Path,required=True,help="local ego-fix-results containing Jetson receipts")
    p.add_argument("--history-only",action="store_true",help="derive anonymous length inputs before bench runs")
    arg = p.parse_args()
    if arg.out.resolve()==arg.full.resolve() or arg.full.resolve() in arg.out.resolve().parents:
        p.error("do not write inside prior study")
    data = main(arg.full,arg.out,arg.history_only)
    print(json.dumps(dict(requests=data.get("history",data)["requests"], tests=data.get("unit_count"))))
