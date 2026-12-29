"""Render a local report and a no-image publication from allowlisted attributes."""
import argparse
import json
from collections import defaultdict
from pathlib import Path
from tools.experiments.ego_report.audit import read, require
from tools.experiments.ego_phase3.cases import local_frames
from tools.experiments.ego_report.stats import aggregate, paired
from . import cohort, contracts
from .compare import SPLITS

HERE = Path(__file__).resolve().parent
ROWS = """job_id episode arm name period sr osr spl collision raw_sr over start_inside path_m closest_m dts wall_s
    plans accepted unknown_plans planner_end unknown_observe depth_frames fused points_fused vlm_calls cost_cny
    reason detail start_m missed proposal_calls verifier_calls retry model_move score_move look changed_receipts
    issued has_report coverage_m2 added_m2 xy_revisit no_options surveys task_m target_reports
    direct_motion rank_motion geometry_motion no_site_origin odometry_path_m""".split()
STEPS = """step action issued capture_s t source site first_site model_site n_choices proposal_calls verified
    intent d0_m d1_m telemetry scores selected_path_m xy_revisit blocked_origin uncertain max_score moved look plans""".split()
GROUPS = """arm n success sr osr entered missed spl collisions calls_total cost_total vlm_calls path_m wall_s
    unknown_plans_total plans_total accepted_total planner_end retry_total first_valid_total opportunity_total
    first_pick_rate final_pick_rate retry_rate repeat_rate model_move_total score_move_total look_total
    no_options_total target_reports_total has_report_total trigger_rate reject_total schemas schema_end_total
    unknown_rate distance_end_total over_total area_per_m fused published points_fused changed_episode_total
    changed_receipts_total empty_isolated empty_lists grids_checked start_inside outside_starts outside_success
    direct_motion_total rank_motion_total geometry_motion_total no_site_origins stop_precision coverage_m2 schema""".split()
PAIRS = """phase base arm primary n gains wins losses both_success both_fail gained lost delta_sr delta_spl
    retention p_exact sr_ci cluster_sr_ci avoided_planner_end avoided_and_succeeded identical_views
    verifier_available""".split()


def keep(record, keys):
    return {name: record[name] for name in keys if name in record}


def pack(data, cases, pictures, preliminary=False):
    rows = [keep(x, ROWS) for x in data["rows"]]
    keys = {r["job_id"] for r in rows}
    require(len(keys) == len(rows) and len(keys) == (132 if preliminary else 204), "missing viewer trials")
    steps = defaultdict(list)
    for s in data["steps"]:
        if s["job_id"] in keys:
            steps[s["job_id"]].append(keep(s, STEPS))
    return dict(preliminary=preliminary, rows=rows, steps=steps, subjects=data["subjects"], scopes=SPLITS,
                cases=cases, photos=pictures, tracks={k: data["tracks"][k] for k in sorted(keys)},
                groups={m: {k: keep(x, GROUPS) for k, x in g.items()} for m, g in data["groups"].items()},
                tests=[keep(x, PAIRS) for x in data["tests"]], history=data["history"],
                parent=data["parent_rules"], changes=data["changes"], grids=data.get("grids", {}),
                ops=keep(data.get("ops", {}), ("requests","total_calls","actual_cny","total_cny","extra_calls",
                         "hours","attempts","completed","seconds_by_concurrency","interruption_categories")),
                audit=keep(data.get("verification", {}), ("samples", "verified", "proposal_texts", "fused",
                           "points","depth_frames","bsplines","max_gap_s","setup_checked","beyond_limit")))


def render(directory, data):
    html = (HERE/"viewer.html").read_text(encoding="utf8")
    js = (HERE/"viewer.js").read_text(encoding="utf8")
    style = (HERE/"viewer.css").read_text(encoding="utf8")
    raw = json.dumps(data, ensure_ascii=False, allow_nan=False, separators=(",", ":"))
    raw = raw.replace("&", "\\u0026").replace("<", "\\u003c").replace(">", "\\u003e")
    page = html.replace("__STYLE__", style).replace("__SOURCE__", js).replace("__DATA__", raw)
    require("__DATA__" not in page and "https:" not in page and "http:" not in page, "external data")
    directory.parent.mkdir(parents=True, exist_ok=True)
    directory.write_bytes(page.encode("utf8"))
    print(directory.name, len(data["rows"]), len(data["photos"]), directory.stat().st_size)


def before(dest, original, phase3):
    initial, prev = contracts.parents(original, phase3, dest/"protocol")
    prior = read(dest/"status/parents.json")
    rows, steps, tracks = [], [], {}
    for dataset, arms, period in ((initial, ("P1", "P3"), 1), (prev, ("F3", "L1"), 3)):
        for r in dataset["rows"]:
            if r["arm"] in arms:
                r.update(period=period, planner_end=int(r["failure"]=="planner"))
                rows.append(r)
                tracks[r["job_id"]] = dataset["tracks"][r["job_id"]]
                steps.extend(x for x in dataset["steps"] if x["job_id"] == r["job_id"])
    groups = dict(old15=prior["old15"])
    tests = list(prior["tests"])
    for part, ids in SPLITS.items():
        selected = [q for q in rows if q["episode"] in ids and q["arm"] in ("P1", "P3")]
        tests.append(paired(selected, "P3", "P1", part)[0])
        if part != "old15":
            groups[part] = {}
            for arm in ("P1", "P3"):
                subset = [q for q in selected if q["arm"] == arm]
                g = aggregate(subset)
                g.update(planner_end=sum(r["planner_end"] for r in subset),
                         schema_end_total=sum(r["detail"]=="schema_failure" for r in subset),
                         distance_end_total=sum(r["detail"]=="distance_limit" for r in subset))
                groups[part][arm] = g
    payload = dict(rows=rows, steps=steps, tracks=tracks, groups=groups, changes=[],
                   subjects=initial["subjects"], tests=tests, history=prior["history"], parent_rules=prior["replies"])
    report = pack(payload, [], [], True)
    render(dest/"status/补测前对照.html", report)


def publish(dest, public, highlights=None):
    data = read(dest/"summary/dataset.json")
    cases = read(dest/"summary/cases.json")
    items = read(dest/"audit/frames.json")
    show = dict(pack(data, cases, []), highlights=highlights or {})
    render(dest/"交互式报告.html", dict(show, photos=local_frames(dest, items)))
    render(public/"index.html", show)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("dest", type=Path)
    p.add_argument("--before", nargs=2, type=Path)
    p.add_argument("--public", type=Path, default=Path("docs/ego-phase4"))
    a = p.parse_args()
    if a.before:
        before(a.dest, *a.before)
    else:
        publish(a.dest, a.public)
