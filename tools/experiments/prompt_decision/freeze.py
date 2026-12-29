"""Choose a common prompt revision on tuning data only, then seal the holdout protocol."""
import argparse
from pathlib import Path

from benchmarks.uav_on.dataset import distance_to_goal, read_tasks
from navigation_core.geometry.projection import project
from navigation_core.perception.prompt_decision import resolve, unpack
from .common import ARMS, digest, read, save, paths, folder, table
from .runner import signature, utc, git

RULES = dict(
    sample="30 development, 183 task-disjoint primary, 17 seen-task controls. No pooling for selection.",
    choice="Common revision. Minimize remaining malformed outputs, then maximize 5 m supported boxes, "
           "minimize unsupported or >10 m boxes, minimize retries, prefer later revision on ties.",
    eligibility="A4 has no treatment. Focus first completed raw site on multiple-candidate observations. "
                "Report backup IDs separately from movement proposals. No recovery from communication errors.",
    budget="One step only. A 90-degree LOOK needs six actions and headroom for another observation. "
           "CHECK is a request for verification, never authorizes stopping. No simulated continuation.",
    primary="Supported proposals per observation: a CHECK with a depth projection within 5 m of an "
            "annotation, or a SELECT with its first translated step inside the finite, inflated known "
            "mask and original remaining action budget. A request to look, a fallback, and a missing "
            "decision receive zero. Do not interpret as success, recall or a score for new views.",
    recommendation="Order P1/P2/P3 by primary count on the unseen tasks, then fewer >10m or unsupported boxes, "
                   "fewer calls, then arm name. Exploratory, no winner claim if task-cluster interval spans zero.",
    sensitivity="Report box radii 3/5/10 m and a nominal first-step check. Paired episode bootstrap, 10000 draws.",
    secondary="Check repeats within 2.5 m of previous observers, total path, candidate gain, original valid ID "
              "and old verified detections. Reuse historical verifier as proxy only.",
    scores="P3 ranks descending with stable ID ties, LOOK if uncertain or max <0.40. CHECK takes precedence.",
    truth="Annotations available to the evaluator only after a proposal. No labels, poses of targets or rewards in requests.")


def target_error(f, task, value):
    match = project(f, read(f/"views.json"), value) if value else None
    if not match:
        return None
    return distance_to_goal([match["y"], match["x"], -match["z"]], task["pose"])


def assess(root, phase, index, targets, labels, arm):
    tally = dict(phase=phase, arm=arm, n=len(labels), invalid=0, supported=0, far_or_missing=0,
                 boxes=0, selects=0, looks=0, retries=0, first_pass=0, calls=0, paid_units=0)
    for k in labels:
        reps = [read(f) for f in sorted((root/"receipts"/phase/k/arm).glob("*.json"))]
        if not reps or any(d["status"] != "done" for d in reps):
            raise ValueError("unresolved trial")
        tally["first_pass"] += int(not reps[0]["fault"])
        tally["retries"] += len(reps)-1
        tally["calls"] += len(reps)
        tally["paid_units"] += sum(d["charge"] for d in reps)
        f = folder(index, k)
        obj = unpack(reps[-1]["reply"])
        res = resolve(obj, {s["id"] for s in read(f/"choices.json")}, arm,
                      require_landmarks=reps[-1].get("require_landmarks", True))
        if res["intent"] == "HALT":
            tally["invalid"] += 1
        elif res["intent"] == "CHECK":
            e = target_error(f, targets[int(k[:2])], obj["target"])
            tally["boxes"] += 1
            tally["supported"] += e is not None and e <= 5
            tally["far_or_missing"] += e is None or e > 10
        elif res["intent"] == "SELECT":
            tally["selects"] += 1
        else:
            tally["looks"] += 1
    return tally


def ranking(rows):
    return tuple(sum(r[k] for r in rows)*sign for k, sign in
                 [("invalid", 1), ("supported", -1), ("far_or_missing", 1), ("retries", 1)])


def freeze(root, old, data):
    if (root/"receipts/test").exists():
        raise ValueError("cannot retune after opening the holdout")
    index = paths(old)
    targets = {int(r["episode_id"]): r for r in read_tasks(data, "CabinLake")}
    manifest = read(root/"protocol/manifest.json")
    rows, ranks = [], {}
    for phase in ("pilot", "tune", "refine"):
        receipt = read(root/"protocol"/(phase+"-complete.json"))
        if receipt["evidence"] != digest([digest(read(f)) for f in sorted((root/"receipts"/phase).glob("*/*/*.json"))]):
            raise ValueError("receipt changed")
        labels = manifest["groups"]["pilot" if phase == "pilot" else "tune"]
        stats = [assess(root, phase, index, targets, labels, arm) for arm in ARMS]
        rows.extend(stats)
        if phase != "pilot":
            ranks[receipt["config"]["version"]] = ranking(stats)
    table(root/"tables/development.csv", rows)
    best = "v3" if ranks["v3"] <= ranks["v2"] else "v2"
    path = root/"protocol/freeze.json"
    record = dict(signature=signature(), manifest=digest(manifest), version=best, rules=RULES, ranks=ranks,
                  frozen_utc=read(path)["frozen_utc"] if path.exists() else utc(), git=git("rev-parse", "HEAD"))
    save(path, record, immutable=True)
    print(best, ranks, record["signature"])


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    for key in ("root", "old", "data"):
        p.add_argument(key, type=Path)
    args = p.parse_args()
    freeze(args.root, args.old, args.data)
