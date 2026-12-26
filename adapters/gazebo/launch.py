"""Compose isolated, cold-boot SITL trials. No ROS import is needed for planning."""

import argparse
import os
from pathlib import Path
import subprocess

from navigation_core.policies import POLICIES
from navigation_core.settings import load, ROOT

SPEC = load("gazebo")
SCENES = {s: spec["instruction"] for s, spec in SPEC["scenes"].items()}


def options(scene, condition=None, steps=None):
    if scene not in SCENES:
        raise ValueError("unknown Gazebo scene")
    variants = SPEC["scenes"][scene]["conditions"]
    condition = condition or next(iter(variants))
    if condition not in variants:
        raise ValueError("invalid scene condition, choose " + ", ".join(variants))
    if scene == "warehouse" and steps not in (None, 1):
        raise ValueError("warehouse has one fixed observation move")
    return condition, variants[condition] if steps is None else steps


def command(out, scene, policy, condition, mirror, seed, steps, call_limit, model=None):
    env = dict(
        os.environ,
        PHASE2_POLICY=policy,
        PHASE2_SCENE=scene,
        PHASE2_CONDITION=condition,
        PHASE2_LAYOUT="right" if mirror else "left",
        PHASE2_ROOM_SEED=str(seed),
        PHASE2_CORE="cold",
        PHASE2_CALL_LIMIT=str(call_limit),
        PHASE2_WALL_LIMIT=str(SPEC["seconds"]),
        UAV_GUI="0",
    )
    for override in (
        "PHASE2_ROOM_KIND",
        "PHASE2_QUALIFY",
        "PHASE2_WAREHOUSE_SRC",
        "PHASE2_SHARED_TASK_DIR",
        "PHASE2_MODEL_OVERRIDE",
        "UAV_LOC_TEST",
        "UAV_LOCALIZATION",
        "UAV_CAMERA",
        "UAV_IMU",
        "UAV_MAVROS_TF",
        "UAV_CAM_POSE",
        "UAV_ODOM_TOPIC",
        "UAV_CAM_FOCAL",
    ):
        env.pop(override, None)
    if model:
        env["PHASE2_MODEL_OVERRIDE"] = model
    flags = (
        ["--mode", "map"]
        if scene == "warehouse"
        else [
            "--mode",
            "A",
            "--target",
            SCENES[scene],
            "--steps",
            str(steps),
            "--seconds",
            env["PHASE2_WALL_LIMIT"],
        ]
    )
    return ["bash", str(ROOT / "tools/phase2/run_flight.sh"), str(out.resolve())] + flags, env


def batch(a):
    folder = a.out / a.scene / a.policy / (a.condition + ("-right" if a.mirror else "-left"))
    paths = [folder / ("seed-%d" % (a.seed + i)) for i in range(a.limit)]
    if any(dest.exists() for dest in paths):
        raise FileExistsError("choose a new output directory or a new seed range")
    folder.mkdir(parents=True, exist_ok=True)
    for i, dest in enumerate(paths):
        args, env = command(
            dest, a.scene, a.policy, a.condition, a.mirror, a.seed + i, a.max_actions, a.call_limit, a.model
        )
        env.update(UAV_LOCALIZATION=a.localization, UAV_CAMERA=a.camera, UAV_IMU=a.imu)
        env["UAV_SIM_VARIANT"] = getattr(a, "variant", None) or "B0"
        if a.localization_test:
            # Keep only the launcher and destination, never mix in mission flags.
            args = args[:3] + ["--localization-test", a.localization_test]
        result = subprocess.call(args, env=env)
        if result:
            return result
    return 0


def main():
    """Original experiment.py syntax and direct destination path."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out", type=Path)
    parser.add_argument("--policy", choices=POLICIES, required=True)
    parser.add_argument("--scene", choices=SCENES, required=True)
    parser.add_argument("--condition", default="clear")
    parser.add_argument("--mirror", action="store_true")
    parser.add_argument("--seed", type=int, default=SPEC["seed"])
    args = parser.parse_args()
    try:
        condition, steps = options(args.scene, args.condition)
    except ValueError as error:
        parser.error(str(error))
    cmd, env = command(
        args.out, args.scene, args.policy, condition, args.mirror, args.seed, steps, SPEC["call_limit"]
    )
    return subprocess.call(cmd, env=env)


if __name__ == "__main__":
    raise SystemExit(main())
