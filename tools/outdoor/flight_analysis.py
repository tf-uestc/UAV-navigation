"""Report only a fully sealed course from a pinned review archive. No flight or rescoring."""
import argparse
from collections import Counter
import csv
from itertools import combinations
import json
import math
from pathlib import Path
import tarfile
from tempfile import TemporaryDirectory

from . import course, flight_bundle as bundle, flight_score as fs
from .flight_bundle import canonical, digest, measure, parse, require, safe


SCHEMA = "cabinlake-flight-analysis-v1"
MECHANISM = {"fsm/outdoor_rolling", "manager/stop_to_stop", "fsm/planning_horizon",
             "manager/planning_horizon"}
VISIBILITY = {"raw_samples", "samples", "repeated_sim_ns", "repeated_ros_ns", "reversed_sim_ns",
              "plans", "solves", "request_count", "executed_splines", "command_count", "hold_count",
              "moving_replans", "velocity_only_cruise_stops", "run_verified", "build_sha", "map_sha",
              "sensor_sha", "config_sha", "started_ns", "ended_ns"}
VALUES = ("flight_s", "wall_s", "path_m", "straight_effective_mps", "final_error_m",
          "cruise_low_s", "stops_per_100m", "settled_s", "hz", "sim_per_wall")
DISTRIBUTIONS = ("speed_mps", "position_speed_mps", "acceleration_mps2", "derived_acceleration_mps2",
                 "jerk_mps3", "truth_tracking_m", "reference_to_command_ms", "dispatch_gap_s")
PAIR_VALUES = (*VALUES, *(key+"_"+field for key in (*DISTRIBUTIONS, "solver_ms", "plan_ms",
                "switch_ms", "goal_switch_ms", "first_command_ms") for field in ("mean","p95")))
JOINS = ("position_m", "velocity_mps", "acceleration_mps2", "remaining_s", "truth_mps", "dispatch_ms")


def closed(batch, pins, checkpoint):
    """The final checkpoint, not merely an ancestor. Do not open the review before this."""
    safe(batch, True)
    safe(batch/"ledger", True)
    frozen = course.exact(batch/"freeze.json")
    jobs = course.exact(batch/"jobs.json")
    require(frozen["schema"] == course.SCHEMA and frozen["cutoff"] == course.CUTOFF and
            pins == {key:frozen[key] for key in course.PINS} and digest(jobs) == pins["jobs_sha"] and
            isinstance(jobs, list) and 0 < len(jobs) == frozen["total"] <= 72 and
            frozen["split"] in ("D", "H") and (frozen["split"] == "D" or len(jobs) == 72),
            "unknown or unpinned course")
    expected = {"%03d.%s.json" % (i, st) for i in range(1, len(jobs)+1) for st in course.STAGES}
    require({p.name for p in (batch/"ledger").iterdir()} == expected, "all jobs must be sealed")
    state = course.Batch(batch, frozen, {}, jobs, digest(frozen))
    ledger = []
    for _ in jobs:
        records = {}
        for stage in course.STAGES:
            item = course.exact(state.file(stage))
            require(item.pop("receipt_sha") == digest(item), "receipt checksum")
            body = records[stage] = item["payload"]
            if stage == "claim" and body["resumed"]:
                safe(batch/"pauses", True)
            state.accept(item)
        records["head"] = state.head
        ledger.append(records)
    require(state.head == checkpoint and len(state.done) == len(jobs) and not state.active,
            "not the pinned final checkpoint")
    return state, ledger


def key_summary(stream):
    """Only unsampled event types. A proposal, a command and a join are different things."""
    count, reasons = Counter(), Counter()
    profiles, begins, ends = [], [], []
    clipped = restarts = emergency = malformed = 0
    for line in stream:
        try:
            event = parse(line)
            name = event["event"]
            count[name] += 1
            if name == "map_config":
                settings = event["settings"]
                sim = event.get("use_sim_time", False)
                common = {k:v for k,v in settings.items() if k not in MECHANISM}
                profiles.append((digest([settings, sim]), digest([common, sim, event["mount_z"],
                                                                   event["depth_publisher"]]),
                                 {k:settings[k] for k in sorted(MECHANISM) if k in settings}))
            elif name == "local_goal":
                clipped += math.dist(event["goal"], event["destination"]) >= 1.e-6
            elif name == "rolling_handover":
                restarts += event.get("measured_restart") is True
            elif name == "rolling_brake":
                reasons[str(event.get("reason"))] += 1
            elif name == "raw_spline":
                emergency += event.get("emergency") is True
            elif name == "flight_begin":
                begins.append(event["mono_ns"])
            elif name == "flight_end":
                ends.append(event["mono_ns"])
        except bundle.INVALID:
            malformed += 1
    profile, common, mechanism = (profiles[0] if profiles and all(x == profiles[0] for x in profiles)
                                  else (None, None, {}))
    wall = None
    if (len(begins) == len(ends) == 1 and type(begins[0]) is type(ends[0]) is int and
            begins[0] < ends[0]):
        wall = (ends[0]-begins[0])/1.e9
    return dict(profile=profile, common_map_sha=common, mechanism=mechanism, event_errors=malformed,
                wall_marker_s=wall, local_goals=count["local_goal"], clipped_goals=clipped,
                settled_legs=count["settled_leg"], retargets=count["rolling_retarget"],
                brake_events=count["rolling_brake"], brake_reasons=dict(reasons),
                recovery_events=count["rolling_recovery"], emergency_splines=emergency,
                proposed_handover_events=count["rolling_handover"], measured_restart_events=restarts)


def review_data(root, receipt, index):
    """Stream key records in tar order. No file extraction or use of private scene data."""
    path = root/"review.tar.gz"
    data, per_job = {}, [{} for _ in index["rows"]]
    with tarfile.open(path, "r|gz") as tar:
        for entry in tar:
            name = entry.name
            if name in ("manifest.json", "plan.json", "matrix.json", "scores.jsonl"):
                with tar.extractfile(entry) as stream:
                    if name == "scores.jsonl":
                        scores = []
                        for i, line in enumerate(stream, 1):
                            obj = parse(line)
                            require(line == canonical(obj)+b"\n" and obj["number"] == i and
                                    set(obj) == {"number","score"}, "score order")
                            scores.append(obj["score"])
                        data[name] = scores
                    else:
                        require(entry.size <= 32 << 20, "oversized review metadata")
                        raw = stream.read()
                        data[name] = parse(raw)
                        require(raw == canonical(data[name]), "noncanonical review metadata")
            elif name.startswith("attempts/"):
                _, number, file = name.split("/")
                pos = int(number)-1
                require(0 <= pos < len(per_job) and index["rows"][pos]["raw"], "unexpected attempt")
                if file == "events.key.jsonl":
                    with tar.extractfile(entry) as stream:
                        per_job[pos]["events"] = key_summary(stream)
                elif file == "attempt.json" and entry.size <= 32 << 20:
                    with tar.extractfile(entry) as stream:
                        try:
                            attempt = parse(stream.read())
                            if isinstance(attempt, dict):
                                per_job[pos]["attempt"] = attempt
                        except bundle.INVALID:
                            pass  # An interrupted write stays in the missing-data denominator.
    require(measure(path) == receipt["review"] and len(data["scores.jsonl"]) == len(per_job),
            "review changed or missing score slot")
    return data, per_job


def check_matrix(actual, expected):
    # Reuse only the official aggregation. A Windows reader and Linux packer may
    # differ in the last bits of NumPy's reductions, never in categorical decisions.
    def same(a, b):
        if type(a) is not type(b):
            return False
        if isinstance(a, dict):
            return a.keys() == b.keys() and all(same(a[k],b[k]) for k in a)
        if isinstance(a, list):
            return len(a) == len(b) and all(same(x,y) for x,y in zip(a,b))
        if isinstance(a, float):
            return math.isclose(a,b,rel_tol=1.e-10,abs_tol=1.e-11)
        return a == b
    # The official summary's ambiguous-pair list contains tuples before JSON encoding.
    require(same(actual, parse(canonical(expected))), "batch verdict mismatch")


def bind(job, route, ledger, row, score, meta, frozen):
    """Match the independently pinned seal to original byte commitments in the review index."""
    verdict = ledger["seal"]["verdict"]
    missing = verdict["status"] == "missing"
    require(all(row[k] == v for k,v in job.items()) and
            verdict["status"] in ("passed", "failed", "missing") and
            missing == bool(verdict["missing"]) and
            row["release_sha"] in (None, frozen["release_sha"]), "job or release mismatch")
    if row["raw"] is None:
        require(score is None and row["score_passed"] is None, "score without archive")
        return
    files = {key:value for key,value in row["raw"]["members"].items() if key != "release.json"}
    captured = {}
    for stage in ("flight","scene","seal"):
        stage_files = ledger[stage]["members"]
        require(not set(stage_files).intersection(captured), "duplicate stage member")
        captured.update(stage_files)
    require(files == captured, "review differs from sealed course files")
    if score is None:
        require(row["capture_code"] == 14 and row["score_passed"] is None, "unexplained score loss")
        return
    require(type(score["passed"]) is bool and row["score_passed"] is score["passed"] and
            all(score[k] == v for k,v in dict(route_id=route["id"], kind=route["kind"],
                split=route["split"], mode=job["mode"], route_sha=digest(route)).items()),
            "score task mismatch")
    for k,v in (("run_id",job["run_id"]), ("manifest_sha",frozen["manifest_sha"])):
        require(score.get(k) == v or missing and score.get(k) is None, "score identity mismatch")
    if "score.json" in files and (verdict["score_passed"] is not None or
                                  "score_binding" not in verdict["missing"]):
        require(measure(canonical(score)) == files["score.json"], "replay differs from sealed score")
    if not missing:
        attempt = meta["attempt"]
        required = {"attempt.json", "route.json", "manifest.json", "settings.json", "processes.jsonl",
                    "trajectory.jsonl", "events.jsonl"}
        if route["kind"] in bundle.SCENES:
            required.add("evidence.json")
        require(all(attempt[k] == v for k,v in job.items()) and
                attempt["builds"] == ledger["claim"]["builds"] and
                score["build_sha"] == digest(attempt["builds"]) and
                score["config_sha"] == files["settings.json"]["sha256"] and
                score["files"] == {k:files[k]["sha256"] for k in required} and
                score["run_verified"] is True and "score.json" in files and
                verdict["score_passed"] is score["passed"] and
                (verdict["status"] == "passed") is score["passed"] and
                attempt["start_ok"] is verdict["start_ok"] is True and
                attempt["complete"] is (verdict["program"] == "completed"),
                "inconsistent complete evidence")


def observations(score, route):
    """Use only the scorer's ordered gate and terminal measurements, never controller success."""
    gates, metrics = score.get("gates", []), score.get("metrics", {})
    targets = route["retarget_route"] if route["kind"] == "dynamic" else route["vertices"]
    hits = sum(gate["sim_ns"] is not None for gate in gates)
    covered = score.get("cruise_stops") is not None and "sample_gap" not in score["errors"]
    all_hit = hits == len(targets) if gates else None
    arrival = None
    if covered and gates and all(k in metrics for k in ("final_error_m","settled_s")):
        arrival = all_hit and metrics["final_error_m"] <= fs.ARRIVAL and metrics["settled_s"] >= fs.DWELL
    stops = []
    for item in score.get("stops", []):
        nearby = [{k:e[k] for k in ("event","s","reason") if k in e} for e in item.get("nearby", [])]
        stops.append(dict(nearby=nearby, **{k:item[k] for k in
                     ("phase","start_ns","end_ns","duration_s","qualifies","minimum_mps","progress_m")
                     if k in item}))
    joins = score.get("handover")
    return dict(gates_expected=len(targets), gates_hit=hits if gates else None, all_gates_hit=all_hit,
                gates=[{k:v for k,v in g.items() if k != "point"} for g in gates], arrival=arrival,
                collision=score.get("collision"), first_contact_sim_ns=score.get("first_collision",{}).get("sim_ns"),
                cruise_stops=score.get("cruise_stops"),
                position_cruise_stops=metrics.get("position_cruise_stops") if covered else None,
                stop_sensitivity=score.get("stop_sensitivity"), low_speed_intervals=stops,
                position_intervals=score.get("position_stops"), handover=joins,
                same_goal_switches=len(joins) if joins is not None else None,
                exact_c2_switches=sum(j["exact_c2"] for j in joins) if joins is not None else None,
                goal_switches=metrics.get("goal_switch_ms",{}).get("n"),
                intervention=score.get("intervention"), metrics=metrics)


def seal_issues(ledger, route, row, score, attempt):
    """A successful later replay cannot supply a missing original score or worker exit."""
    verdict = ledger["seal"]["verdict"]
    issues = set(verdict["missing"])
    if any(ledger[k]["present"] is not True for k in ("flight","scene","seal")):
        issues.add("missing_run")
    flight = ledger["flight"]["exit"]
    complete = attempt.get("complete")
    if (flight.get("state") != "exited" or type(flight.get("code")) is not int or flight["code"] < 0 or
            type(complete) is not bool or (flight["code"] == 0) != complete or
            verdict["program"] != ("completed" if complete else "failed") or
            row["flight_code"] != int(not complete)):
        issues.add("flight_exit")
    permitted = ([course.outcome("exited", i) for i in (0,1)] if route["kind"] in bundle.SCENES
                 else [course.outcome("not_required")])
    if canonical(ledger["scene"]["exit"]) not in map(canonical,permitted):
        issues.add("scene_exit")
    if canonical(ledger["seal"]["exit"]) != canonical(course.outcome("exited",0)):
        issues.add("score_exit")
    original = ledger["seal"]["members"].get("score.json")
    if not original:
        issues.add("score.json")
    if score is None or original != measure(canonical(score)) or verdict["score_passed"] is not score["passed"]:
        issues.add("score_binding")
    return sorted(issues)


def record(job, route, ledger, row, score, meta, frozen):
    bind(job, route, ledger, row, score, meta, frozen)
    verdict = ledger["seal"]["verdict"]
    s = score if score is not None else {"errors":[]}
    events = dict(meta.get("events", {}))
    attempt = meta.get("attempt", {})
    profile = events.pop("profile", None)
    if not profile or profile != s.get("map_sha") or events.get("event_errors"):
        events["common_map_sha"] = None
    first, last = attempt.get("started_ns"), attempt.get("ended_ns")
    runtime = ((last-first)/1.e9 if type(first) is type(last) is int and 0 < first < last else None)
    start = attempt.get("start_ok")
    defects = seal_issues(ledger, route, row, score, attempt)
    missing = bool(defects) or row["capture_code"] != 0 or score is None
    result = "missing" if missing else verdict["status"]
    raw = row["raw"] or {}
    sealed = ledger["seal"]["members"].get("score.json", {}).get("sha256")
    return dict(**job, number=row["number"], kind=route["kind"], split=route["split"],
                route_sha=digest(route), seal_sha=ledger["head"], review_link=row["link"],
                raw_archive_sha=raw.get("archive",{}).get("sha256"), release_sha=row["release_sha"],
                score_sha=digest(score) if score else None, sealed_score_sha=sealed,
                raw_score_matches=bool(score and digest(score) == sealed),
                flight_code=row["flight_code"], capture_code=row["capture_code"], issues=row["issues"],
                stage_exits={k:ledger[k]["exit"] for k in ("flight","scene","seal")},
                program=verdict["program"], seal_status=verdict["status"], missing=verdict["missing"],
                seal_issues=defects, data_missing=missing, status=result, start_ok=start if type(start) is bool else None,
                startup_failure=not start if type(start) is bool else None, attempt_wall_s=runtime,
                program_complete=attempt.get("complete"), reason=s.get("reason") or attempt.get("reason"),
                errors=s["errors"], score_completed=s.get("completed"), score_passed=s.get("passed"),
                completed=not missing and s["completed"] is True, passed=result == "passed",
                scene_verified=(None if route["kind"] not in bundle.SCENES or not row["raw"] or
                                not ledger["scene"]["members"].get("evidence.json") or
                                {"scene_binding","scene_exit"}.intersection(defects)
                                else ledger["scene"]["exit"]["code"] == 0),
                e0_segments=events.get("local_goals") if job["mode"] == "E0" else None,
                e0_clipped_segments=events.get("clipped_goals") if job["mode"] == "E0" else None,
                **events, **{k:s.get(k) for k in VISIBILITY}, **observations(s, route))


def stats(values):
    return fs.stats([n for n in values if n is not None])


def aggregate(rows, scores):
    """Each flight has equal weight for flight statistics. Event timings are pooled separately."""
    n = len(rows)
    counts = dict(planned=n, statuses=dict(Counter(r["status"] for r in rows)),
                  programs=dict(Counter(r["program"] for r in rows)))
    for key in ("arrival","collision","startup_failure","program_complete","score_completed","score_passed",
                "data_missing","completed","passed"):
        counts[key] = sum(r[key] is True for r in rows)
        counts[key+"_unknown"] = sum(r[key] is None for r in rows)
    for key in ("arrival","completed","passed"):
        counts[key+"_rate"] = counts[key]/n
    for key in ("cruise_stops","position_cruise_stops","same_goal_switches","moving_replans",
                "exact_c2_switches","goal_switches","e0_segments","brake_events","recovery_events"):
        known = [r[key] for r in rows if r.get(key) is not None]
        counts[key] = dict(observed=sum(known), known=len(known), nonzero=sum(v > 0 for v in known),
                           total=sum(known) if len(known) == n else None)
    flights = {key:stats(r["metrics"].get(key) for r in rows) for key in VALUES}
    for key in DISTRIBUTIONS:
        for field in ("mean", "p95", "max", "rms"):
            flights[key+"_"+field] = stats(r["metrics"].get(key,{}).get(field) for r in rows)
    for key in ("attempt_wall_s","wall_marker_s"):
        flights[key] = stats(r.get(key) for r in rows)
    timings = [(scores[r["number"]-1] or {}).get("timings",{}) for r in rows]
    events = {key:stats(v for table in timings for v in table.get(key,[]))
              for key in sorted({k for table in timings for k in table})}
    joins = [j for r in rows for j in r["handover"] or []]
    return dict(**counts, per_flight=flights, pooled_timing=events,
                pooled_handover={k:stats(j[k] for j in joins) for k in JOINS})


def compare(route, rows):
    """Same task, build, sensor and map/limits. Never drop failures from the matched table."""
    by_mode = {r["mode"]:r for r in rows}
    for left, right in combinations(bundle.MODES, 2):
        a, b = by_mode.get(left), by_mode.get(right)
        planned = bool(a and b)
        reasons = []
        if not planned:
            reasons.append("not_scheduled")
        else:
            if a["data_missing"] or b["data_missing"]:
                reasons.append("missing")
            if not a["run_verified"] or not b["run_verified"]:
                reasons.append("unverified")
            for field in ("route_sha","release_sha","build_sha","sensor_sha","common_map_sha"):
                if not fs.sha256_string(a.get(field)) or a[field] != b.get(field):
                    reasons.append(field)
        comparable = not reasons
        joint = comparable and a["completed"] and b["completed"]
        differences = {}
        for key in ("cruise_stops","position_cruise_stops","passed","completed","collision"):
            if comparable and a[key] is not None and b[key] is not None:
                differences[key] = b[key]-a[key]
        if joint:
            x, y = flatten(a["metrics"]), flatten(b["metrics"])
            for key in PAIR_VALUES:
                if key in x and key in y:
                    differences[key] = y[key]-x[key]
        yield dict(route_id=route["id"], kind=route["kind"], contrast=right+"-"+left,
                   left=left, right=right, left_number=a and a["number"], right_number=b and b["number"],
                   left_status=a and a["status"], right_status=b and b["status"], scheduled=planned,
                   comparable=comparable, excluded=reasons, both_completed=joint, delta=differences)


def matched_summary(rows):
    eligible = [r for r in rows if r["comparable"]]
    table = {}
    for key in ("completed","passed"):
        table[key] = dict(right_only=sum(r["delta"][key] > 0 for r in eligible),
                          left_only=sum(r["delta"][key] < 0 for r in eligible),
                          tied=sum(r["delta"][key] == 0 for r in eligible))
    return dict(scheduled=sum(r["scheduled"] for r in rows), comparable=len(eligible),
                both_completed=sum(r["both_completed"] for r in rows), outcomes=table,
                delta={k:stats(r["delta"].get(k) for r in eligible)
                       for k in (*PAIR_VALUES, "cruise_stops", "position_cruise_stops")})


def acceptance(state, ledger, rows, modes, summary, complete, pairs):
    """Archive and comparability are shared prerequisites, policy targets are mode-specific."""
    split = state.frozen["split"]
    recorded = summary["splits"][split]
    reasons, by_job = set(), {}
    if split != "H":
        reasons.add("development_only")
    if not complete:
        reasons.add("incomplete_archive_or_seals")
    if not all(p["comparable"] for p in pairs):
        reasons.add("incomparable_pairs")
    if bundle.exists(state.root/"STOP"):
        reasons.add("stop_pending")
    resumed = [item["claim"]["resumed"]["name"] for item in ledger if item["claim"]["resumed"]]
    archived = set()
    if bundle.exists(state.root/"pauses"):
        safe(state.root/"pauses", True)
        archived = {p.name for p in (state.root/"pauses").iterdir()}
    if len(resumed) != len(archived) or set(resumed) != archived:
        reasons.add("unbound_pause")
    for row in rows:
        issues = set(row["seal_issues"])
        if row["data_missing"]:
            issues.add("incomplete_capture")
        if row["release_sha"] is None:
            issues.add("release_missing")
        if not row["raw_score_matches"]:
            issues.add("unbound_original_score")
        for reason in sorted(issues):
            by_job.setdefault(reason,[]).append(row["number"])
    reasons.update(by_job)
    for mode, stats in modes.items():
        original = recorded[mode]
        if not original["formal_eligible"]:
            reasons.add("formal_design_ineligible")
        if not original["complete_safety_coverage"]:
            reasons.add("incomplete_safety_coverage")
        if any(original[k] != stats[k] for k in ("planned","completed")):
            reasons.add("completion_count_mismatch")
    eligible, by_mode = not reasons, {}
    for mode, stats in modes.items():
        original = recorded[mode]
        passed = eligible and original["passed"] is True
        blockers = sorted(reasons)
        if original["meets_targets"] is not True:
            blockers.append("registered_targets_not_met")
        selection = {k:original[k] for k in ("planned","completed","completion_rate","collisions",
                     "cruise_stops","formal_eligible","complete_safety_coverage","meets_targets","passed")}
        by_mode[mode] = dict(original_summary=selection, final_eligible=eligible, actual_pass=passed,
                             reasons=blockers)
        stats.update(original_passed=original["passed"], final_eligible=eligible, actual_pass=passed,
                     acceptance_reasons=blockers)
    return dict(final_eligible=eligible, reasons=sorted(reasons), blocking_jobs=by_job,
                resumed_pauses=len(resumed), by_mode=by_mode)


def analyze(review, batch, *, receipt_sha, manifest_sha, jobs_sha, release_sha, checkpoint):
    pins = dict(manifest_sha=manifest_sha, jobs_sha=jobs_sha, release_sha=release_sha)
    require(all(map(fs.sha256_string, (*pins.values(), receipt_sha, checkpoint))), "five external SHA required")
    review = Path(review)
    state, ledger = closed(Path(batch), pins, checkpoint)
    frozen, jobs = state.frozen, state.jobs
    receipt, index = bundle.verify(review, review_only=True, receipt_sha=receipt_sha)
    require(receipt["manifest_sha"] == manifest_sha and receipt["plan_sha"] == jobs_sha and
            receipt["attempts"] == len(jobs), "review does not match frozen plan")
    data, meta = review_data(review, receipt, index)
    roster, scores, matrix = data["manifest.json"], data["scores.jsonl"], data["matrix.json"]
    split = frozen["split"]
    if "development_panel" in frozen:
        require(split == "D" and frozen["development_panel"] is True, "invalid panel")
        expected = course.panel_jobs(roster, frozen["modes"])
    else:
        expected = course.schedule(roster, modes=frozen["modes"])
    require(roster[0]["split"] == split and expected == jobs == data["plan.json"] and
            receipt["missing_pairs"] == matrix["missing_pairs"], "changed route order or split")
    routes = {r["id"]:r for r in roster}
    rows = [record(job, routes[job["route_id"]], ledger[i], index["rows"][i], scores[i], meta[i], frozen)
            for i,job in enumerate(jobs)]
    check_matrix(matrix, bundle.matrix(roster, index["rows"], scores))
    pairs = [pair for route in roster for pair in
             compare(route, [r for r in rows if r["route_id"] == route["id"]])]
    modes, kinds, cells = {}, {}, {}
    for mode in frozen["modes"]:
        selected = [r for r in rows if r["mode"] == mode]
        modes[mode] = aggregate(selected, scores)
        cells[mode] = {k:aggregate([r for r in selected if r["kind"] == k], scores)
                       for k in course.KINDS if any(r["kind"] == k for r in selected)}
    for kind in course.KINDS:
        selected = [r for r in rows if r["kind"] == kind]
        if selected:
            kinds[kind] = aggregate(selected, scores)
    matched = {k:matched_summary([p for p in pairs if p["contrast"] == k])
               for k in sorted({p["contrast"] for p in pairs})}
    complete = receipt["archive_complete"] and not any(r["data_missing"] for r in rows)
    all_matched = all(p["comparable"] for p in pairs)
    gate = acceptance(state, ledger, rows, modes, matrix["summary"], complete, pairs)
    return dict(schema=SCHEMA, split=split, modes=frozen["modes"], planned=len(jobs),
                sources=dict(**pins, receipt_sha=receipt_sha, checkpoint=checkpoint,
                             freeze_sha=digest(frozen), builds=state.builds, review_sha=receipt["review"]["sha256"],
                             matrix_sha=digest(matrix), release_missing=receipt["release_missing"],
                             archive_complete=receipt["archive_complete"], missing_pairs=receipt["missing_pairs"]),
                thresholds=dict(speed_below_mps=fs.SPEED, dwell_at_least_s=fs.DWELL,
                                final_error_at_most_m=fs.ARRIVAL, completion_at_least=.95,
                                max_cruise_stops=0, max_collisions=0),
                full_archive_and_seals=complete, all_pairs_comparable=all_matched, acceptance=gate,
                preregistered=matrix["summary"], flights=rows, by_mode=modes, by_kind=kinds,
                by_mode_kind=cells, pairs=pairs, matched=matched)


def flatten(row, prefix=""):
    values = {}
    for key, value in row.items():
        name = prefix+key
        if isinstance(value, dict):
            values.update(flatten(value, name+"_"))
        elif isinstance(value, list):
            values[name] = json.dumps(value, ensure_ascii=False, separators=(",",":"))
        elif isinstance(value, str) and value.lstrip().startswith(("=", "+", "-", "@")):
            values[name] = "'"+value
        else:
            values[name] = value
    return values


def write_csv(path, rows, first):
    columns = first + sorted(set().union(*(r.keys() for r in rows))-set(first))
    with path.open("x", encoding="utf-8-sig", newline="") as fp:
        writer = csv.DictWriter(fp, fieldnames=columns)
        writer.writeheader()
        writer.writerows(rows)


def export(review, batch, dest, **pins):
    """Create a new, standalone directory only after validation. Never overwrite evidence."""
    dest = Path(dest)
    for source in (Path(review), Path(batch)):
        a, b = dest.resolve(), source.resolve()
        require(a != b and a not in b.parents and b not in a.parents, "output overlaps source")
    require(not bundle.exists(dest), "new output directory required")
    report = analyze(review, batch, **pins)
    dest.parent.mkdir(exist_ok=True, parents=True)
    with TemporaryDirectory(dir=str(dest.parent)) as tmp:
        target = Path(tmp)/"report"
        target.mkdir()
        (target/"analysis.json").write_bytes(canonical(report))
        detail = {"gates","low_speed_intervals","position_intervals","handover","brake_reasons"}
        flights = [flatten({k:v for k,v in r.items() if k not in detail}) for r in report["flights"]]
        write_csv(target/"flights.csv", flights, ["number","run_id","route_id","kind","split","mode","status"])
        write_csv(target/"pairs.csv", [flatten(r) for r in report["pairs"]], ["route_id","kind","contrast"])
        groups = [dict(mode=m, **g) for m,g in report["by_mode"].items()]
        groups += [dict(kind=k, **g) for k,g in report["by_kind"].items()]
        groups += [dict(mode=m, kind=k, **g) for m,items in report["by_mode_kind"].items()
                   for k,g in items.items()]
        write_csv(target/"summary.csv", [flatten(g) for g in groups], ["mode","kind","planned"])
        hashes = {p.name:measure(p)["sha256"] for p in target.iterdir()}
        (target/"hashes.json").write_bytes(canonical(hashes))
        require(not bundle.exists(dest), "output already exists")
        target.rename(dest)
    return hashes


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("review", "batch", "dest"):
        parser.add_argument(name, type=Path)
    for name in (*course.PINS, "receipt_sha", "checkpoint"):
        parser.add_argument("--"+name.replace("_","-"), required=True)
    try:
        print(canonical(export(**vars(parser.parse_args(argv)))).decode())
    except (OSError, EOFError, tarfile.TarError, *bundle.INVALID):
        parser.error("analysis refused: verify completion, external pins, evidence and destination")


if __name__ == "__main__":
    main()
