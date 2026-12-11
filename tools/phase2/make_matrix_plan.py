"""Generate the frozen 112-trial paired A-G plan: 4 topologies x 2 difficulties x
2 mirror layouts x 7 policies. Each (scene,condition,mirror) episode is run by all
seven policies so successes can be compared pair-wise (McNemar)."""
import argparse
import json
import random
from pathlib import Path

import scene_specs

HERE = Path(__file__).resolve().parent
FAMILIES = [
    ("two_room_backpacks", "clear"),
    ("two_room_backpacks", "partial"),
    ("three_room_backpacks", "near"),
    ("three_room_backpacks", "far"),
    ("same_room_backpacks", "far"),
    ("same_room_backpacks", "near"),
    ("blind_corner_backpacks", "low"),
    ("blind_corner_backpacks", "high"),
]


def build(seed):
    rng = random.Random(seed)
    episodes = [(scene, cond, mirror) for scene, cond in FAMILIES for mirror in ("left", "right")]
    rng.shuffle(episodes)
    trials = []
    order = 0
    for ep, (scene, cond, mirror) in enumerate(episodes, 1):
        for policy in "ABCDEFG":
            order += 1
            trials.append(dict(order=order, policy=policy, scene=scene,
                               condition="%s-%s" % (cond, mirror), layout=mirror, seed=seed,
                               block="E%02d" % ep, steps=scene_specs.steps(scene, cond)))
    return dict(layout_seed=seed, scene="multi_topology", steps=max(t["steps"] for t in trials),
                families=[dict(scene=s, condition=c) for s, c in FAMILIES], trials=trials)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seed", type=int, default=20261210)
    ap.add_argument("--out", type=Path, default=HERE / "matrix112-plan.json")
    a = ap.parse_args()
    plan = build(a.seed)
    a.out.write_text(json.dumps(plan, ensure_ascii=False, indent=1))
    print("wrote", a.out, "trials", len(plan["trials"]))


if __name__ == "__main__":
    main()