"""Strict B0 replay, fail-closed at the first incompatible request, action or observation."""
import argparse
from concurrent.futures import ProcessPoolExecutor
import functools
import os
from pathlib import Path
import subprocess
import tempfile
import time
from unittest.mock import patch

import cv2
import numpy as np

from adapters.airsim.sim import Flight
from benchmarks.uav_on.dataset import instruction
from benchmarks.uav_on.evaluator import evaluate
from benchmarks.uav_on.runner import Calls
from navigation_core.exploration.approach import navigate
from navigation_core.exploration.search import SearchPolicy
from navigation_core.interfaces import EndEpisode
from .dataset import arguments, digest, read, save, selected, table
from .observation import Incompatible, MatchClient, RecordedSurvey, Tape, equivalent


def compare(source, work, records):
    for row in records:
        name = row["step"]
        p, q = source / name, work / name
        for field in ("choices", "decision", "memory", "identity", "recognition"):
            left, right = [f / (field + ".json") for f in (p, q)]
            if left.is_file() or right.is_file():
                a, b = [read(f) if f.is_file() else {} for f in (left, right)]
                if field == "recognition":
                    a, b = a.get("response"), b.get("response")
                row[field] = left.is_file() and right.is_file() and equivalent(a, b)
        if (p / "map.png").exists():
            row["canvas"] = np.array_equal(cv2.imread(str(p / "map.png")), cv2.imread(str(q / "map.png")))
        if (p / "navigation-grid.npz").exists():
            row["grid"] = False
            if (q / "navigation-grid.npz").is_file():
                with np.load(str(p / "navigation-grid.npz")) as a, np.load(str(q / "navigation-grid.npz")) as b:
                    row["grid"] = set(a.files) == set(b.files) and all(
                        np.allclose(a[k], b[k], atol=1e-5, rtol=1e-6) for k in a.files)
    return sorted({k for r in records for k, v in r.items() if v is False})


def replay(ep, work):
    metrics = ep.metrics
    goal = instruction(ep.task)
    tape = Tape()
    calls = Calls(32, tape.post)
    client = MatchClient(ep.folder)
    flight = Flight(client, ep.task["start_pose"], 150)
    survey = RecordedSurvey(flight, ep.mode, goal, ep.folder, tape)
    policy = SearchPolicy(ep.group[0], survey, goal, calls)
    model = read(ep.folder / "step-000/cloud-1.json")["model"]
    issue, reason = "", None
    with patch.dict(os.environ, VLM_MODEL=model, VLM_API_KEY="offline-only"), patch(
            "requests.Session.request", side_effect=Incompatible("offline mode")):
        try:
            navigate(flight, survey, policy, work)
        except EndEpisode as e:
            reason = str(e)
        except Incompatible as e:
            issue = str(e)
        except RuntimeError as e:
            if str(e) in ("room verification unavailable", "bounded cloud retries exhausted; see receipts"):
                reason = "schema_failure"
            else:
                issue = type(e).__name__ + " " + str(e)[:120]
    differences = compare(ep.folder, work, survey.records)
    consistent = (reason == metrics["reason"] and client.count == int(metrics["steps"]) + 1
                  and tape.count == int(metrics["vlm_calls"]) and not tape.pending
                  and len(survey.records) == len(ep.observations(True)))
    if consistent:
        result, _ = evaluate(ep.task, flight.trace, reason)
        for k in ("sr", "osr", "dts", "spl", "steps", "turns", "path_m"):
            if abs(float(result[k]) - float(metrics[k])) > 1e-5:
                differences.append(k)
    else:
        differences.append("terminal")
    return dict(status="partial" if differences or issue else "strict", reason=reason,
                differences=",".join(differences), issue=issue, matched_actions=client.count - 1,
                matched_calls=tape.count, request_chain=digest(tape.hashed), frames=survey.records)


def fingerprint_of(ep, revision):
    stamps = sorted((p.parent.name, p.name, s.st_size, s.st_mtime_ns)
                    for p in [ep.folder / "actions.json", *ep.folder.glob("step-*/*")]
                    for s in [p.stat()])
    return digest([stamps, ep.metrics, ep.task, revision, cv2.__version__, np.__version__])


def run(ep, out, resume, revision):
    cv2.setNumThreads(1)
    path = out / "episodes" / (ep.slug + ".json")
    fingerprint = fingerprint_of(ep, revision)
    if path.is_file():
        if not resume or read(path).get("fingerprint") != fingerprint:
            raise ValueError("output exists or inputs changed, choose a fresh --out")
        return read(path)
    started = time.perf_counter()
    try:
        with tempfile.TemporaryDirectory(dir=".") as tmp:
            result = replay(ep, Path(os.path.relpath(tmp)))
    except Exception as e:
        result = dict(status="unavailable", issue=type(e).__name__ + " " + str(e)[:160])
    result.update(group=ep.group, episode=ep.key, split=ep.split, revision=revision, seed=20261226,
                  fingerprint=fingerprint, seconds=round(time.perf_counter()-started, 4))
    save(path, result)
    print(ep.slug, result["status"], result.get("issue"), result.get("differences"), flush=True)
    return result


def main():
    p = argparse.ArgumentParser(description=__doc__)
    arguments(p)
    args = p.parse_args()
    episodes = selected(args)
    revision = subprocess.check_output(["git", "rev-parse", "HEAD"], text=True).strip()
    args.out.mkdir(parents=True, exist_ok=True)
    fn = functools.partial(run, out=args.out, revision=revision, resume=args.resume)
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        results = list(pool.map(fn, episodes))
    table(args.out / "summary.csv", [{k: v for k, v in r.items() if k != "frames"} for r in results])
    table(args.out / "observations.csv", [dict(group=r["group"], episode=r["episode"], **v)
                                           for r in results for v in r.get("frames", [])])
    return int(any(r["status"] != "strict" for r in results))


if __name__ == "__main__":
    raise SystemExit(main())
