"""Offline audit of a frozen CabinLake cohort. Run from the checkout being tested."""

import argparse
from collections import Counter
import hashlib
import json
import math
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile
from types import SimpleNamespace
from unittest.mock import patch

import cv2

# Use the public compatibility imports so the identical harness runs on d57412f.
sys.path.insert(0, str(Path(os.environ.get("REPLAY_CHECKOUT", ".")).resolve() / "tools/phase2"))
from uavon.data import read_tasks, instruction
from uavon.runner import Calls, run_one
from uavon.sim import Survey
from uavon.metrics import evaluate, summarize, export


def read(path):
    return json.loads(path.read_bytes())


class Tape:
    """Substitute sensor capture, network and collision feedback, never policy decisions."""

    def __init__(self, source, actions):
        self.source, self.actions = source, actions
        self.counter = Counter()
        self.index = 0

    def reset(self, pose):
        self.index = 0

    def execute(self, name, commanded):
        self.index += 1
        rec = self.actions[self.index]
        if name != rec["action"] or math.dist(commanded.ned, rec["ned"]) > 1e-7:
            raise ValueError("action mismatch at %d" % self.index)
        return rec["collision"]

    def capture(self, camera):
        if camera.previous_step == len(camera.flight.trace):
            camera.flight.act("rotl")
            camera.flight.act("rotr")
        self.current = self.source / camera.out.name
        views = self.current / "views.json"
        for i in range(4 if camera.mode == "official4" else 8):
            if i and camera.mode == "rot8":
                for _ in range(3):
                    camera.flight.act("rotl")
            if views.exists():
                frame = read(views)["frames"][i]
                actual = camera.flight.pose.frame(i if camera.mode == "official4" else 0, i, frame["stamp"])
                if math.dist(actual["pose"], frame["pose"]) > 1e-7:
                    raise ValueError("camera mismatch")
                for ext in (".npz", ".jpg"):
                    shutil.copyfile(self.current / ("view%d" % i + ext), camera.out / ("view%d" % i + ext))
        camera.previous_step = len(camera.flight.trace)
        shutil.copyfile(views, camera.out / "views.json")

    def post(self, *args, **kwargs):
        kind = {650: "cloud", 450: "verify"}[kwargs["json"]["max_tokens"]]
        key = (self.current, kind)
        self.counter[key] += 1
        rec = read(self.current / ("%s-%s.json" % (kind, self.counter[key])))
        data = dict(choices=[dict(message=dict(content=rec["reply"]))], usage=rec.get("usage"))
        return SimpleNamespace(ok=True, status_code=200, json=lambda: data, raise_for_status=lambda: None)


def replay(task, src, actions, plan, original, stats, diffs, digest):
    tape = Tape(src, actions)
    calls = Calls(plan["call_limit"], tape.post)
    with tempfile.TemporaryDirectory(dir="test-results") as tmp, patch.object(
        Survey, "survey", lambda c: tape.capture(c)
    ), patch.dict(os.environ, VLM_MODEL=plan["model"], VLM_API_KEY="offline"), patch(
        "requests.sessions.Session.request", side_effect=AssertionError("network forbidden")
    ):
        folder = Path(os.path.relpath(tmp))
        trace, reason = run_one(
            tape, task["start_pose"], instruction(task), plan["policy"], plan["mode"], folder, calls
        )

        def compare(label, a, b):
            if label == "recognition":
                for record in (a, b):
                    record.pop("wall_epoch", None)
            stats[label] += 1
            digest.update(json.dumps([label, a], sort_keys=True).encode())
            if label == "actions":
                if len(a) == len(b) and all(
                    x["action"] == y["action"]
                    and x["collision"] == y["collision"]
                    and abs(x["yaw"] - y["yaw"]) < 1e-9
                    and math.dist(x["ned"], y["ned"]) < 1e-7
                    for x, y in zip(a, b)
                ):
                    return
            if a != b:
                print("Archive difference:", src.parent.name, current_file, label, flush=True)
                diffs[label] += 1

        current_file = "actions.json"
        compare("reason", reason, original["reason"])
        compare("actions", trace, actions)
        compare("calls", calls.used, original["vlm_calls"])
        keys = ("choices", "decision", "identity", "recognition", "memory", "review")
        for rel in sorted(
            {p.relative_to(base) for base in (folder, src) for p in base.glob("step-*/*.json")}
        ):
            current_file = rel
            if rel.stem not in keys and not rel.stem.startswith(("verify-", "cloud-")):
                continue
            a, b = [read(base / rel) if (base / rel).exists() else {} for base in (folder, src)]
            if rel.stem in keys:
                compare(rel.stem, a, b)
            else:
                for k in ("prompt", "input_sha256", "hash"):
                    if k in a or k in b:
                        compare(k, a.get(k), b.get(k))


def official(out, rows):
    script = Path("outside/UAV_ON/utils/classify_metric.py")
    result = subprocess.check_output([sys.executable, "-X", "utf8", str(script), "--base_root", str(out)])
    text = result.decode()
    if "Total Tasks      : %d" % len(rows) not in text:
        raise ValueError("upstream count mismatch")
    summary = summarize(rows)
    for expr, key, factor in [
        (r"\(SR\): ([\d.]+)", "sr", 100),
        (r"\(OSR\): ([\d.]+)", "osr", 100),
        (r"- All\s+: ([\d.]+)", "dts", 1),
        (r"Failure\): ([\d.]+)", "spl", 100),
    ]:
        reported = float(re.search(expr, text).group(1))
        if not math.isclose(reported, summary[key] * factor, abs_tol=0.0051):
            raise ValueError("official mismatch: " + key)
    return {k: summary[k] for k in ("sr", "osr", "dts", "spl")}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path, help="directory containing CabinLake/A and CabinLake/D")
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--limit", type=int)
    parser.add_argument(
        "--baseline", type=Path, help="require the exact pre-refactor report, including raw differences"
    )
    args = parser.parse_args()
    args.out.parent.mkdir(parents=True, exist_ok=True)
    Path("test-results").mkdir(exist_ok=True)
    cv2.setNumThreads(1)
    tasks = {str(t["episode_id"]): t for t in read_tasks(Path("outside/UAV-ON-data"), "CabinLake")}
    result = {}
    for manifest in sorted((args.root / "CabinLake").glob("*/*/manifest.json")):
        plan = read(manifest)
        group = plan["policy"] + "/" + plan["mode"]
        cohort = read(Path("configs/uav_on.yaml"))["cabinlake20"]
        if plan["episodes"] != cohort:
            raise ValueError("expected historical CabinLake 20 in original order")
        rows, stats, diffs = [], Counter(), Counter()
        digest = hashlib.sha256()
        with tempfile.TemporaryDirectory() as tmp:
            for key in plan["episodes"][: args.limit]:
                dest = manifest.parent / "episodes" / key
                saved = read(dest / "result.json")
                src = dest / saved["attempt"]
                trace = read(src / "actions.json")
                row, logs = evaluate(tasks[key], trace, saved["reason"])
                if any(v != saved[k] for k, v in row.items()):
                    raise ValueError("saved score mismatch: " + key)
                export(Path(tmp), "CabinLake", tasks[key], row, logs)
                rows.append(saved)
                replay(tasks[key], src, trace, plan, saved, stats, diffs, digest)
            result[group] = dict(
                count=len(rows),
                scores=official(tmp, rows),
                compared=stats,
                differences=diffs,
                digest=digest.hexdigest(),
            )
            print(group, result[group], flush=True)
            args.out.write_text(json.dumps(result, indent=2), encoding="utf-8")
    if set(result) != {"A/official4", "A/rot8", "D/official4", "D/rot8"}:
        raise ValueError("incomplete group set")
    if args.baseline:
        if read(args.baseline) != result:
            raise ValueError("pre/post replay digests or metrics differ")
        print("All four reports equal the baseline, including any archive discrepancies.")
    elif any(r["differences"] for r in result.values()):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
