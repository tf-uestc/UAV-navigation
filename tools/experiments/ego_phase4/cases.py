"""Retrospective choice of complementary examples. No outcome drives scheduling."""
import argparse
from pathlib import Path
from collections import defaultdict
from tools.experiments.ego_report.audit import read, require
from tools.experiments.ego_report.evidence import atomic

from . import cohort


def choose(d):
    lookup = {(r["arm"], r["episode"]): r for r in d["rows"]}
    used = set()
    result = []

    def pick(label, condition, rank):
        choices = []
        for i in cohort.TASKS:
            a, b = lookup["F3", i], lookup["L1", i]
            if i not in used and condition(a, b):
                choices.append((rank(a, b), -i, a, b))
        if len(result) == 6 or not choices:
            return
        _, _, a, b = max(choices)
        i = a["episode"]
        used.add(i)
        result.append(dict(label=label, episode=i, name=a["name"]))

    spread = lambda a, b: abs(a["dts"]-b["dts"])
    pick("碰撞回合", lambda a, b: a["collision"] or b["collision"], spread)
    pick("旧格式终止后完成", lambda a, b: b["episode"] in (8, 14) and b["sr"] and
         b.get("changed_episode") and lookup["P1", b["episode"]]["detail"] == "schema_failure",
         lambda a, b: b["changed_receipts"])
    pick("省略地标字段", lambda a, b: a["changed_episode"] or b["changed_episode"],
         lambda a, b: a["changed_receipts"]+b["changed_receipts"])
    pick("P3 修复独赢", lambda a, b: a["sr"] and not b["sr"], spread)
    pick("P1 雷达独赢", lambda a, b: b["sr"] and not a["sr"], spread)
    pick("双方都成功", lambda a, b: a["sr"] and b["sr"], lambda a, b: abs(a["path_m"]-b["path_m"]))
    pick("进圈后未能成功", lambda a, b: a["missed"] or b["missed"],
         lambda a, b: max(-r["closest_m"] for r in (a, b) if r["missed"]))
    pick("未知空间拒绝", lambda a, b: a["unknown_plans"]+b["unknown_plans"] > 0,
         lambda a, b: a["unknown_plans"]+b["unknown_plans"])
    pick("规划终止", lambda a, b: a["planner_end"] or b["planner_end"], spread)
    pick("里程用尽", lambda a, b: a["distance_end"] or b["distance_end"], spread)
    pick("探索差异", lambda a, b: True, lambda a, b: abs(a["path_m"]-b["path_m"]))
    require(1 <= len(result) <= 6 and len(used) == len(result), "case set")
    return result


def frame_requests(data, selected):
    by_job = defaultdict(list)
    for s in data["steps"]:
        if s["arm"] in cohort.ARMS and s["episode"] in cohort.TASKS:
            by_job[s["job_id"]].append(s)
    frames = []
    for case in selected:
        for arm in cohort.ARMS:
            job = "%s-%02d" % (arm, case["episode"])
            steps = sorted(by_job[job], key=lambda s: s["step"])
            if not steps:
                continue
            changed = {s["step"] for s in data["changes"] if s["job_id"] == job and s["changed"]}
            affected = [s for s in steps if s["step"] in changed and case["label"] in
                        ("省略地标字段", "旧格式终止后完成")]
            ready = [s for s in steps if s["verified"] and s["view"] in range(4)]
            step = (affected or ready or steps)[-1]
            view = int(step["view"]) if step in ready else 0
            request = "%s/%s/%d" % (job, step["step"].split("-")[1], view)
            frames.append(dict(request=request, job=job, episode=case["episode"], arm=arm, view=view,
                               step=step["step"], when=step["capture_s"], verified=step in ready,
                               distance=step["d0_m"], action=step["action"]))
    require(1 <= len(frames) <= 12 and len({x["request"] for x in frames}) == len(frames), "frame count")
    return frames


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("dest", type=Path)
    dest = parser.parse_args().dest
    data = read(dest/"summary/dataset.json")
    chosen = choose(data)
    images = frame_requests(data, chosen)
    atomic(dest/"summary/cases.json", chosen)
    atomic(dest/"audit/frames.json", images)
    print(" ".join(q["request"] for q in images))
