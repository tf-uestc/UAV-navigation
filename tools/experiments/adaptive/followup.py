"""Post-freeze analysis only. See docs/adaptive/followup.md for scope and limitations."""
from collections import Counter
import math

from analysis_utils import ROOT, by, emit, mean, paired, q, read, rows
from audit_tables import sensitivity

MET = ROOT / "metrics/anchor"
ABL = ROOT / "ablations/anchor"
JET = ROOT / "jetson/summary"


def compare_devices():
    paths = [ROOT / "experiments/anchor-timing", ROOT / "jetson/raw/arm-latest"]
    a, b = (read(path / "manifest.json") for path in paths)
    assert all(a[k] == b[k] for k in ("git", "code", "tasks", "warmup", "repeats", "seed"))
    keys = ("episode", "step", "variant", "repeat")
    data = []
    for path in paths:
        raw = list(rows(path / "timing.csv"))
        table = {tuple(r[k] for k in keys): r for r in raw}
        assert len(table) == len(raw) == 950
        data.append(table)
    win, arm = data
    assert win.keys() == arm.keys()
    joined = []
    for k in sorted(win):
        x, y = win[k], arm[k]
        joined.append(dict(zip(keys, k), same=int(x["action"] == y["action"]),
                           win_kind=x["kind"], arm_kind=y["kind"],
                           win_ms=float(x["plan_ms"]), arm_ms=float(y["plan_ms"])))
    emit(MET / "latency_pairs", joined)
    for name, group in sorted(by(joined, "variant").items()):
        yield dict(variant=name, n=len(group), matched=sum(r["same"] for r in group),
                   **{dev+label: fn([r[dev+"_ms"] for r in group]) for dev in ("win", "arm")
                      for label, fn in (("_mean", mean), ("_p95", lambda v: q(v, .95)))})
    builds = []
    for source in data:
        times = {}
        for k, r in source.items():
            assert times.setdefault(k[:2], float(r["build_ms"])) == float(r["build_ms"])
        builds.append(list(times.values()))
    assert len(builds[0]) == len(builds[1]) == 19
    yield dict(variant="map", n=19, matched=None, win_mean=mean(builds[0]), arm_mean=mean(builds[1]),
               win_p95=q(builds[0], .95), arm_p95=q(builds[1], .95))


def audit_stops(records):
    features = []
    for ep in records:
        for prev, snap in zip(ep["snapshots"], ep["snapshots"][1:]):
            plan = snap["plans"]["B6"]
            if snap["plans"]["B0"]["action"]["kind"] != "stop":
                continue
            gap = math.dist(prev["plans"]["B6"]["belief"]["raw"], plan["belief"]["raw"])
            guard = plan["action"]["kind"] == "stop"
            features.append(dict(episode=ep["decisions"][0]["episode"], step=snap["step"], gap=gap,
                                 separation=plan["stop_test"]["parallax"], views=plan["belief"]["views"],
                                 guard=int(guard), relaxed=int(guard or gap <= 3.25/2)))
    labels = {(r["episode"],r["step"]): r for r in read(MET / "stop_decisions.json") if r["variant"] == "B6"}
    assert len(labels) == len(features) == 14
    for f in features:
        r = labels[f["episode"], f["step"]]
        f.update(split=r["split"], correct=r["history_success"], error_m=r["target_error"])
    emit(MET / "stop_gap", features)
    for scope, part in [("all", features)] + list(by(features, "split").items()):
        for is_correct, group in by(part, "correct").items():
            veto = [f["gap"] for f in group if not f["guard"]]
            yield dict(split=scope, correct=is_correct, n=len(group), guard=sum(f["guard"] for f in group),
                       relaxed=sum(f["relaxed"] for f in group), blocked=len(veto),
                       gap_min=min(veto, default=None), gap_max=max(veto, default=None))


def stratify_routes():
    for split, records in by(read(ABL / "robust_detail.json"), "split").items():
        methods = by(records, "choice")
        for candidate in ("rerank", "shorter"):
            base, other = [sorted(methods[name], key=lambda r:r["episode"]) for name in ("B9", candidate)]
            assert [x["episode"] for x in base] == [x["episode"] for x in other]
            for key, scale in (("light", 32), ("heavy", 32), ("turns", 1), ("travel_m", 1), ("gain", 1)):
                x, y = [[t[key]/scale for t in g] for g in (base, other)]
                yield dict(split=split, choice=candidate, metric=key, **paired(x,y))


def disagreements():
    steps = by(read(JET / "decisions.json"), "trial")
    for _, pair in by(read(JET / "graded.json"), "pair").items():
        if pair[0]["success"] == pair[1]["success"]:
            continue
        for r in pair:
            changes = [s for s in steps[r["trial"]] if s["switched"]]
            yield dict(**{k:r[k] for k in ("trial","pair","variant","condition","layout","success","reason",
                                           "check_failed","target_error_m","entered","elapsed_s","path_length_m",
                                           "vlm_calls","terminal_observations","escaped","rank_changes")},
                       switches=" ".join(f"{s['step']}:{s['proposed']}>{s['chosen']}" for s in changes))
    root = ROOT / "jetson/raw/extra13-B3-t1"
    path = next(root.glob("data/**/flight.json"))
    flight = read(path)
    assert flight["stage"] == "interpret" and "bounded cloud retries exhausted" in flight["failure"]
    attempts = []
    for p in sorted((path.parent / "step-01").glob("cloud-*.json")):
        import json
        r = read(p)
        reply = json.loads(r["reply"])
        assert r["invalid"] == "unknown site" and r["http"] == 200
        assert reply["site"] is None and reply["target"] is None
        attempts.append(dict(attempt=p.name, http=r["http"], empty_site=1, empty_target=1,
                             invalid=r["invalid"], seconds=r["seconds"], grounded=flight["grounded"]))
    assert len(attempts) == 2
    emit(JET / "extra13_failure", attempts)


def summarize_sweep(decisions):
    samples = [d for p in sorted((ROOT / "experiments/anchor-sensitivity/episodes").glob("*.json"))
               for d in read(p)["decisions"]]
    assert {r["split"] for r in samples} == {"development"}
    ref = {(r["episode"],r["step"],r["variant"]): r for r in decisions if r["split"] == "development"}
    for r in samples:
        if r["variant"] in ("B0", "B8"):
            x = ref[r["episode"], r["step"], r["variant"]]
            assert all(x[k] == r[k] for k in ("actions", "site", "kind", "move_ok"))
    emit(ABL / "sensitivity_deltas", sensitivity(samples))
    for setting, g in by(samples, "variant").items():
        yield dict(setting=setting, states=len(g), tasks=len(by(g,"episode")),
                   **{k:sum(r[k] for r in g) for k in ("executable","move_ok","turns","n","within")},
                   looks=sum(r["kind"]=="look" for r in g))


def main():
    records = [read(p) for p in sorted((ROOT / "experiments/anchor/episodes").glob("*.json"))]
    decisions = [row for ep in records for row in ep["decisions"]]
    emit(MET / "tracking", [{k:r[k] for k in ("variant","episode","step","split","target_error","predicted","kind")}
                           for r in decisions if r["variant"] in ("B0","B8") and r["target_error"] is not None])
    emit(MET / "latency", compare_devices())
    emit(MET / "gap_summary", audit_stops(records))
    emit(ABL / "route_splits", stratify_routes())
    emit(ABL / "sweep", summarize_sweep(decisions))
    emit(JET / "discordant", disagreements())
    for missing, anchor in ((1,0),(0,1)):
        group = [s for s in read(ROOT / "ablations/injected_anchor.json")
                 if s["variant"] == "B9" and s["missing"] == missing and s["anchor"] == anchor]
        assert len(group) == 143 and all(r["kind"] != "visit" or not missing for r in group)
        print("missing", missing, dict(Counter(r["kind"] for r in group)))


if __name__ == "__main__":
    main()
