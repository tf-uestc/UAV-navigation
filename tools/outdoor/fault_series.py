"""Explicit single-step supervisor for the fixed development safety panel.

Invoke from the released SITL project, with the supervisor outside the
immutable release. No direct actuator, waypoint, telemetry or ROS writes.
"""
import argparse
from pathlib import Path
import sys
import time
from types import SimpleNamespace

from tools.outdoor import course, evidence, flight_score, verify_boot
from tools.outdoor.flight_bundle import canonical, digest, require, safe, exists


MANIFEST = "279c3fcd1dd2ffc304b1d3844b6e6c5649be78280c7f78a33673ef5b05a49ba7"
LABELS = ("01-warm", "02-line", "03-turn", "04-redirect", "05-map",
          "06-odom", "07-timeout", "08-stall", "09-emergency", "10-cancel")


def declaration(manifest, builds):
    routes = course.exact(manifest)
    require(digest(routes) == MANIFEST and len(routes) == len(LABELS), "different development panel")
    require(set(builds) == {"release", "ego", "px4"} and
            all(len(v) == 64 and set(v) <= set("0123456789abcdef") for v in builds.values()), "build pins")
    jobs = [dict(route_id=r["id"], mode="E2", run_id=rid) for rid, r in zip(LABELS, routes)]
    return dict(schema="safety-replay-1", supervisor=course.sha(Path(__file__).resolve()),
                manifest_sha=MANIFEST, release_sha=builds["release"], builds=builds, jobs=jobs,
                cutoff=course.CUTOFF)


def freeze(root, manifest, release, builds):
    require(not exists(root), "new panel directory required")
    course.disjoint(root, manifest, release)
    require(course.sha(release) == builds["release"], "different release")
    plan = declaration(manifest, builds)
    root.mkdir()
    for name in ("runs", "logs", "receipts"):
        (root/name).mkdir()
    course.once(root/"manifest.json", manifest.read_bytes())
    course.once(root/"release.json", release.read_bytes())
    course.once(root/"freeze.json", canonical(plan))
    return digest(plan)


def stage(root, plan, number):
    require(type(number) is int and 1 <= number <= len(LABELS), "wrong ordinal")
    route = course.exact(root/"manifest.json")[number-1]
    job = plan["jobs"][number-1]
    return SimpleNamespace(root=root, job=job, ordinal=number, folder=root/"runs"/job["run_id"],
                           route=route, builds=plan["builds"], frozen=plan)


def verify_exit(b, proof, outcome):
    require(proof.get("start_ok") is True and type(proof.get("complete")) is bool
            and proof.get("builds") == b.builds and proof.get("build_sha") == digest(b.builds),
            "incomplete flight identity")
    require(set(outcome) == {"state", "code"} and outcome["state"] == "exited"
            and type(outcome["code"]) is int and outcome["code"] == (0 if proof["complete"] else 1),
            "unexplained process exit")


def verify_prefix(root, sealed, expected, *, replay=False):
    plan = course.exact(root/"freeze.json")
    require(digest(plan) == sealed and plan == declaration(root/"manifest.json", plan["builds"])
            and plan["release_sha"] == course.sha(root/"release.json"), "not the registered batch")
    for name in ("runs", "logs", "receipts"):
        safe(root/name, True)
    require(type(expected) is int and 0 <= expected <= len(LABELS), "wrong prefix")
    require(sorted(p.name for p in (root/"runs").iterdir()) == list(LABELS[:expected]), "unexpected attempts")
    require(sorted(p.name for p in (root/"logs").iterdir()) ==
            ["%03d.flight.log" % n for n in range(1, expected+1)], "orphan logs")
    stored = {rid+"."+suffix+".json" for rid in LABELS[:expected] for suffix in ("begin", "end")}
    require({p.name for p in (root/"receipts").iterdir()} == stored, "missing or partial claim")
    previous, since = sealed, 0
    for n in range(1, expected+1):
        b = stage(root, plan, n)
        base = root/"receipts"/b.folder.name
        claim = course.exact(base.with_suffix(".begin.json"))
        record = course.exact(base.with_suffix(".end.json"))
        require(claim["previous"] == previous and claim["job"] == b.job and
                claim["command"] == course.command(b, None, "flight") and
                record["begin"] == digest(claim) and record["ended_ns"] >= claim["started_ns"],
                "invalid step binding")
        course.verify_capture(b, "flight", record["capture"], False)
        proof = course.attempt(b)
        verify_exit(b, proof, record["capture"]["exit"])
        require(record["admissible"] is True and record["passed"] is True and
                since <= claim["started_ns"] <= proof["started_ns"] <= proof["ended_ns"] <= record["ended_ns"]
                and record["capture"]["log"] is not None, "review interrupted row")
        if replay:
            fresh = results(b, record["capture"]["exit"])
            fresh.update(begin=digest(claim), ended_ns=record["ended_ns"])
            require(digest(fresh) == digest(record), "raw replay disagrees with receipt")
        since = record["ended_ns"]
        previous = digest(record)
    return plan, previous


def replay_grids(folder, route, proof):
    # Fixed-route evidence.flight rejects the dedicated fault routes. Use
    # the same raw clock, frame, command, laser and spline verifiers here.
    m = flight_score
    a = dict(errors=[], files={}, metrics={}, route_sha=m.digest(route),
             build_sha=proof["build_sha"], manifest_sha=proof["manifest_sha"],
             config_sha=proof["config_sha"])
    events, rows, processes = (m.read(folder, k, a, True) for k in
                               ("events.jsonl", "trajectory.jsonl", "processes.jsonl"))
    m.provenance(route, "E2", folder, proof, processes, a)
    m.launch_receipts(route, "E2", proof, events, a)
    m._timings(events, a)
    trace = m.Trace(rows, events, a)
    commands = m.stream(events, "E2", trace, a)
    report = dict(errors=[])
    check = evidence.Replay(route, "E2", events, commands, trace, None, report)
    check.run(folder)
    require(not a["errors"] and not report["errors"] and report["references"]["n"] > 0 and
            0 < report["commanded_splines"] == report["replayed_splines"], "missing grid or reference")
    return report


def results(b, outcome):
    proof = course.attempt(b)
    data = course.capture(b, "flight", outcome)
    record = dict(capture=data, admissible=False, passed=False)
    if not proof.get("start_ok") or outcome["state"] != "exited":
        return record
    verify_exit(b, proof, outcome)
    clocks = verify_boot.verify(b.folder, 15)
    require(clocks["closure_verified"] is True and clocks["release_min_ms"] == 15, "boot clock")
    ogw = replay_grids(b.folder, b.route, proof)
    scored = flight_score.score(b.route, "E2", b.folder)
    fault = bool(b.route["fault"])
    verified = (scored["passed"] is True and scored["run_verified"] is True and
                scored["collision"] is False and not scored["errors"]
                and (not fault or (scored["fault_response"] or {}).get("verified") is True))
    record.update(passed=verified, admissible=verified, score=scored, boot=clocks, ogw=ogw)
    return record


def one(root, sealed, previous, number):
    window = course.Window(1800, 8)
    course.disjoint(root)
    with course.exclusive(root) as fds:
        plan, current = verify_prefix(root, sealed, number-1)
        require(previous == current, "wrong checkpoint")
        b = stage(root, plan, number)
        require(window.guard(b) is None, "insufficient resources or time")
        require(course.live_builds(b) == b.builds, "release or binary changed")
        course.idle(b.folder)
        require(not exists(b.folder) and window.guard(b) is None, "release denied")
        record = dict(previous=current, job=b.job, command=course.command(b, None, "flight"),
                      started_ns=time.time_ns())
        base = root/"receipts"/b.folder.name
        course.once(base.with_suffix(".begin.json"), canonical(record))
        outcome = course.invoke(b, None, "flight", fds)
        course.idle(b.folder)
        result = results(b, outcome)
        course.verify_capture(b, "flight", result["capture"], False)
        result.update(begin=digest(record), ended_ns=time.time_ns())
        course.once(base.with_suffix(".end.json"), canonical(result))
        print("number", number, "passed", result["passed"], "head", digest(result), flush=True)
        return 0 if result["passed"] else 2


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("root", type=Path)
    actions = p.add_subparsers(dest="action", required=True)
    pre = actions.add_parser("freeze")
    pre.add_argument("manifest", type=Path)
    pre.add_argument("release", type=Path)
    for k in ("release", "ego", "px4"):
        pre.add_argument("--"+k+"-sha", required=True)
    for name in ("run-one", "verify"):
        parser = actions.add_parser(name)
        parser.add_argument("--number", required=True, type=int, choices=range(1, 11))
        parser.add_argument("--freeze-sha", required=True)
        parser.add_argument("--previous", required=True)
    a = p.parse_args()
    root = a.root.absolute()
    require(root.resolve() == root and not root.is_symlink(), "use an unaliased panel directory")
    if a.action == "freeze":
        print(freeze(root, a.manifest, a.release, dict(release=a.release_sha, ego=a.ego_sha, px4=a.px4_sha)))
    elif a.action == "verify":
        plan, head = verify_prefix(root, a.freeze_sha, a.number, replay=True)
        require(a.previous == head, "incorrect chain head")
        print("verified", a.number, head)
    else:
        return one(root, a.freeze_sha, a.previous, a.number)
    return 0


if __name__ == "__main__":
    sys.exit(main())
