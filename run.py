import argparse
from pathlib import Path
import json
import os
import sys

from navigation_core.settings import load
from navigation_core.policies import POLICIES, SETTINGS


def parser():
    p = argparse.ArgumentParser(description="Navigation experiments. Use --dry-run for an offline preview.")
    p.add_argument("--platform", choices=["gazebo", "airsim", "real"], required=True)
    p.add_argument("--motion", choices=["discrete", "waypoint", "ego"])
    p.add_argument("--controller", choices=["simpleflight", "px4_sitl"])
    p.add_argument("--lidar", action="store_true",
                   help="AirSim EGO only: fuse 3D LiDAR with the front depth camera (default: depth only)")
    p.add_argument("--stage", choices=["stationary", "smoke", "mission"])
    p.add_argument("--episode", help="single validation ID, same-host simulation only")
    p.add_argument("--upstream", type=Path, help="UAV_ON source checkout for template validation")
    p.add_argument("--sitl-build", type=Path, help="pinned Linux build/px4_sitl_default")
    p.add_argument("--proposal-mode", choices=["legacy", "clarify", "scores", "P1-v3", "P3-v3"])
    p.add_argument("--check-only", action="store_true", help="read-only ROS topic audit on real platform")
    p.add_argument("--benchmark", choices=["uav_on"])
    p.add_argument("--policy", choices=POLICIES, default="A")
    p.add_argument("--policies", nargs="+", choices=POLICIES)
    variants = tuple(load("adaptive")["variants"]) + ("B10", "B11")
    p.add_argument("--variant", choices=variants, help="one optional A navigation experiment")
    p.add_argument("--variants", nargs="+", choices=variants, help="paired AirSim experiments (dynamic)")
    p.add_argument("--schedule", choices=("serial","dynamic"), default="serial")
    p.add_argument("--workers", type=int)
    p.add_argument("--cores", type=int, default=12, help="CPU quota for utilization")
    p.add_argument("--resume", action="store_true")
    p.add_argument("--pilot", action="store_true", help="run only the first three A/D pairs")
    p.add_argument("--ue-bin", type=Path)
    p.add_argument("--ue-settings", type=Path)
    p.add_argument("--ue-user", default="uavsim")
    p.add_argument("--scene")
    p.add_argument("--localization", choices=["legacy","mavros","fast_livo"])
    p.add_argument("--localization-test", choices=["sequence", "landing", "landing-pad"],
                   help="Gazebo only, run a fixed LIO trajectory without VLM calls")
    p.add_argument("--camera", choices=["default","d435i"])
    p.add_argument("--imu", choices=["internal","fcu"])
    p.add_argument("--mode", choices=load("uav_on")["modes"], help="AirSim camera schedule")
    p.add_argument("--condition", help="Gazebo scene variant")
    p.add_argument("--mirror", action="store_true", help="mirror the Gazebo layout")
    p.add_argument(
        "--limit", "--tasks", type=int, help="number of tasks (default 1 or entire chosen cohort)"
    )
    p.add_argument("--cohort", choices=["cabinlake20", "cabinlake31"],
                   help="frozen historical IDs or their exact complement, no random selection")
    p.add_argument("--seed", type=int)
    p.add_argument("--model", help="VLM model, overrides VLM_MODEL")
    p.add_argument("--out", "--output", type=Path)
    p.add_argument(
        "--max-actions",
        "--action-budget",
        type=int,
        help="fixed actions in UAV-ON, search sites in rooms, one observation move in warehouse",
    )
    p.add_argument("--call-limit", type=int, help="VLM calls per trial, including repairs")
    p.add_argument("--data", type=Path, default=Path("outside/UAV-ON-data"))
    p.add_argument("--port", type=int, help="local AirSim RPC port")
    p.add_argument("--dry-run", action="store_true", help="no simulator, API, network, or file writes")
    return p


def make_plan(a):
    from benchmarks.uav_on.continuous import configure
    continuous = configure(a)
    if a.variant or a.variants:
        if (a.platform=="real" or a.policy!="A" or a.policies or a.localization_test
                or a.mode not in (None, "official4") or a.pilot):
            raise ValueError("variants require A with default observation protocol, without a pilot")
        if a.variants and (a.variant or a.schedule!="dynamic" or len(set(a.variants))!=len(a.variants)):
            raise ValueError("provide unique --variants in dynamic mode only")
        if a.platform=="gazebo" and (a.scene=="warehouse" or a.variant in ("B4","B5","B6","B9","B10","B11")):
            raise ValueError("use a room scene and a shared exploration variant")
    if a.schedule == "dynamic":
        if a.platform != "airsim":
            raise ValueError("dynamic scheduling requires AirSim")
        a.policies = a.policies or [a.policy]
        a.workers = 3 if a.workers is None else a.workers
        if len(set(a.policies)) != len(a.policies) or a.workers < 1 or a.cores < 1:
            raise ValueError("unique policies and positive workers/cores required")
    elif (a.policies or a.workers is not None or a.pilot or a.ue_settings
          or ((a.resume or a.ue_bin) and not continuous)):
        raise ValueError("batch options require --schedule dynamic")
    if a.localization_test and a.platform != "gazebo":
        raise ValueError("--localization-test requires Gazebo")
    if a.platform == "gazebo" and os.environ.get("UAV_LOC_TEST"):
        raise ValueError("unset UAV_LOC_TEST and use --localization-test for a dedicated test")
    if a.platform=="real":
        if not a.check_only or a.localization!="fast_livo" or a.camera!="d435i" or any((
            a.scene,a.mode,a.benchmark,a.condition,a.out,a.imu,a.mirror,a.port is not None,
            a.limit is not None,a.model,a.cohort,a.max_actions is not None,a.call_limit is not None,
            a.seed is not None,a.policy!="A"
        )):
            raise ValueError("only --platform real --check-only --localization fast_livo --camera d435i is supported")
        from adapters.real.check import profile
        return dict(read_only=True,profile=profile())
    if a.check_only or not a.scene:
        raise ValueError("simulators require --scene and do not accept --check-only")
    air = a.platform == "airsim"
    if air and any((a.localization,a.camera,a.imu)):
        raise ValueError("sensor profiles are for Gazebo only")
    if not air:
        a.localization = a.localization or "legacy"
        a.camera = a.camera or "default"
        if a.localization != "fast_livo" and (a.imu or a.camera != "default"):
            raise ValueError("explicit camera and IMU variants require fast_livo")
        a.imu = a.imu or "internal"
    cfg = load("uav_on" if air else "gazebo")
    frozen = None
    if a.cohort and air:
        from benchmarks.uav_on.dataset import cohort_ids
        frozen = cohort_ids(a.cohort)
    if a.limit is None:
        a.limit = len(frozen) if frozen else 1
    if a.call_limit is None:
        a.call_limit = cfg["call_limit"]
    if a.seed is None:
        a.seed = cfg["seed"]
    if a.limit < 1 or a.call_limit < 1 or (a.max_actions is not None and a.max_actions < 1):
        raise ValueError("counts and budgets must be positive")
    if a.model is None:
        a.model = os.environ.get("VLM_MODEL") or (SETTINGS["model"] if air else None)
    if a.model is not None and not a.model.strip():
        raise ValueError("empty model")
    if a.out is None:
        a.out = Path("test-results") / ("uav-on" if air else "gazebo")
    if air:
        from benchmarks.uav_on.dataset import SCENES, MANIFESTS

        if a.scene not in SCENES or a.condition or a.mirror:
            raise ValueError("invalid AirSim scene or Gazebo-only flags")
        a.benchmark = "uav_on"
        a.mode = a.mode or cfg["modes"][0]
        a.port = cfg["port"] if a.port is None else a.port
        if continuous:
            from benchmarks.uav_on.continuous import plan
            return plan(a)
        a.max_actions = a.max_actions or cfg["max_actions"]
        if a.max_actions > cfg["max_actions"] or not 1 <= a.port <= 65535:
            raise ValueError("invalid UAV-ON action budget or RPC port")
        if frozen and (a.scene != "CabinLake" or a.limit > len(frozen) or a.seed != cfg["seed"]):
            raise ValueError(f"{a.cohort} requires CabinLake, seed 42 and at most {len(frozen)} tasks")
        available = json.loads((MANIFESTS / "valset.json").read_bytes())["scenes"][a.scene]["episodes"]
        if a.limit > available:
            raise ValueError("limit exceeds validation split")
        if a.schedule == "dynamic":
            if a.port+a.workers-1 > 65535:
                raise ValueError("invalid port range")
            if a.pilot and (a.scene != "CabinLake" or a.limit != 51 or a.policies != ["A","D"]):
                raise ValueError("pilot requires CabinLake --tasks 51 --policies A D")
        from benchmarks.uav_on.dataset import selected

        info = dict(unit="fixed actions", rpc="127.0.0.1", annotation="missing")
        if a.schedule == "dynamic":
            info.update(total=a.limit*len(a.variants or a.policies),ports=list(range(a.port,a.port+a.workers)))
        if (a.data / "valset" / (a.scene + ".json")).is_file():
            info.update(annotation="verified", episodes=[str(t["episode_id"]) for t in selected(a)])
        elif a.cohort:
            info["episodes"] = frozen[: a.limit]
        return info

    if any((a.mode, a.benchmark, a.cohort, a.port is not None)):
        raise ValueError("AirSim-only flags supplied to Gazebo")
    from adapters.gazebo.launch import options

    condition, count = options(a.scene, a.condition, a.max_actions)
    if a.localization_test:
        if (a.localization != "fast_livo" or a.imu != "internal" or a.policy != "A"
                or a.limit != 1 or a.mirror or a.seed != 241 or condition != "clear"
                or a.scene not in ("two_room_backpacks", "warehouse")
                or (a.localization_test == "sequence" and a.scene != "two_room_backpacks")):
            raise ValueError("use fast_livo, internal IMU, A, clear left, seed 241, one trial; "
                             "sequence requires two_room_backpacks, landing also permits warehouse")
        a.condition, a.call_limit, a.model = condition, 0, None
        return dict(unit="fixed localization trajectory", detector=False, seconds=cfg["seconds"])
    a.max_actions, a.condition = count, condition
    return dict(
        unit="observation move" if a.scene == "warehouse" else "search steps",
        model_source="runtime.env / UAV_SECRET_ENV" if a.model is None else "override",
        seconds=cfg["seconds"],
    )


def main(argv=None):
    p = parser()
    a = p.parse_args(argv)
    try:
        info = make_plan(a)
    except (ValueError, OSError) as error:
        p.error(str(error))
    if a.dry_run:
        print(json.dumps(dict(vars(a), **info), indent=2, default=str, ensure_ascii=False))
        return 0
    if not sys.platform.startswith("linux"):
        p.error("live trials require Linux. Use --dry-run on Windows")
    if a.platform=="real":
        from adapters.real.check import audit
        return audit()
    if a.platform == "gazebo":
        from adapters.gazebo.launch import batch

        return batch(a)
    if info["annotation"] == "missing":
        p.error("fetch the validation annotation first (see docs/refactor/usage.md)")
    if a.motion in ("ego", "waypoint"):
        from benchmarks.uav_on.continuous import launch
        return launch(a)
    if a.schedule == "dynamic":
        key = os.environ.get("UAV_ON_KEY_FILE")
        if not (os.environ.get("VLM_API_KEY") or (key and Path(key).is_file() and Path(key).stat().st_size)):
            p.error("set UAV_ON_KEY_FILE or VLM_API_KEY")
        os.environ["VLM_MODEL"] = a.model
        from benchmarks.uav_on.live import launch
        status = launch(a)
        return int(status["completed"] < status["phase_target"])
    if not os.environ.get("VLM_API_KEY"):
        p.error("set VLM_API_KEY in the process environment")
    os.environ["VLM_MODEL"] = a.model
    from adapters.airsim.sim import SimClient
    from benchmarks.uav_on.dataset import selected
    from benchmarks.uav_on.runner import batch

    print(json.dumps(batch(a, selected(a), SimClient), indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
