"""Single-episode experiment boundary. The task annotation stays in this module and the scorer."""
import hashlib
import json
import os
from pathlib import Path
import time

from navigation_core.settings import load
from navigation_core.storage import write_json

SPEC = load("continuous")


def revision():
    """Freeze navigation code, the launch graph, patches and simulation fixtures."""
    from benchmarks.provenance import code_hash
    root = Path(__file__).resolve().parents[2]
    hashed = hashlib.sha256(code_hash().encode())
    inputs = [root/"run.py", *sorted((root/"adapters/airsim").glob("*.launch"))]
    for name in ("external/ego-planner", "tools/experiments/airsim_sitl",
                 "tools/experiments/continuous", "ws/src/uav_vln_bringup"):
        inputs.extend(sorted(f for f in (root/name).rglob("*") if f.suffix in
                             (".patch", ".py", ".cpp", ".launch", ".yaml", ".msg")))
    for f in inputs:
        hashed.update(f.relative_to(root).as_posix().encode())
        hashed.update(f.read_bytes().replace(b"\r\n", b"\n"))
    return hashed.hexdigest()


def configure(a):
    if getattr(a, "lidar", False) and (a.platform != "airsim" or a.motion != "ego"):
        raise ValueError("--lidar requires --platform airsim --motion ego")
    extras = (a.stage, a.episode, a.upstream, a.sitl_build, a.proposal_mode)
    pair = (a.motion, a.controller)
    if a.platform == "real":
        if any(v is not None for v in (*pair, *extras)):
            raise ValueError("simulation backend flags are unavailable on the read-only platform")
        return False
    if a.platform == "gazebo":
        if any(v is not None for v in extras) or a.motion not in (None, "ego") or a.controller not in (None, "px4_sitl"):
            raise ValueError("Gazebo supports the existing EGO/PX4 SITL graph only")
        return False
    a.motion = a.motion or "discrete"
    a.controller = a.controller or ("px4_sitl" if a.motion == "ego" else "simpleflight")
    if a.motion == "discrete":
        if a.controller != "simpleflight" or any(v is not None for v in extras):
            raise ValueError("fixed actions require the original SimpleFlight protocol")
        return False
    if a.motion == "ego" and a.controller != "px4_sitl":
        raise ValueError("EGO requires same-host PX4 SITL and MAVROS")
    if (a.schedule != "serial" or a.policy != "A" or a.mode not in (None, "official4")
            or a.variant not in (None, "B0", "B1", "B9") or a.variants or a.cohort
            or a.max_actions is not None or a.limit not in (None, 1)):
        raise ValueError("use continuous serial A/B1/B9, official4, one episode per process, no action count")
    a.stage = a.stage or "stationary"
    a.upstream = a.upstream or Path("outside/UAV_ON")
    a.proposal_mode = a.proposal_mode or "legacy"
    if a.controller == "simpleflight" and a.sitl_build:
        raise ValueError("SimpleFlight does not use a SITL build")
    return True


def task_for(a):
    from .dataset import read_tasks, selected
    if a.episode is None:
        return selected(a)[0]
    tasks = [r for r in read_tasks(a.data, a.scene) if str(r["episode_id"]) == a.episode]
    if len(tasks) != 1:
        raise ValueError("validation episode not found")
    return tasks[0]


def plan(a):
    from adapters.airsim.instances import PORTS, SLOT
    if (SLOT and a.motion != "ego") or a.port != PORTS["rpc"] or a.call_limit > SPEC["budget"]["calls"]:
        raise ValueError("isolated slot ports and at most 32 calls required")
    if a.episode is not None and not a.episode.isdecimal():
        raise ValueError("use a numeric validation ID")
    info = dict(protocol=SPEC["protocol"], unit="sampled trajectory", ports=PORTS, slot=SLOT,
                budget=dict(SPEC["budget"], calls=a.call_limit if a.stage == "mission" else 0),
                annotation="missing", renderer_verified=False, workers_per_host=1,
                available_slots=3 if a.motion == "ego" else 1)
    if (a.data/"valset"/(a.scene+".json")).is_file():
        info.update(annotation="verified", episodes=[str(task_for(a)["episode_id"])])
    if a.motion == "ego":
        info["planning_sensors"] = planning_sensors(a)
    return info


def planning_sensors(a):
    sensors = dict(depth="ego_depth")
    if getattr(a, "lidar", False):
        from adapters.airsim.lidar_profile import NAME, settings
        sensors["lidar"] = {NAME: settings()}
    return sensors


def check_fusion(events, enabled):
    relevant = [e for e in events if e["event"].startswith("lidar_")]
    if not enabled:
        if relevant:
            raise ValueError("unexpected LiDAR evidence in depth-only run")
        return
    if [e["event"] for e in relevant] != ["lidar_preflight", "lidar_ready", "lidar_summary"]:
        raise ValueError("incomplete LiDAR evidence")
    preflight, ready, final = relevant
    if (preflight["armed"] is not False or len(preflight["points"]) != 3 or min(preflight["points"]) < 8
            or ready["current_map_fused"] < 3 or not 3 <= ready["fused"] <= final["fused"] <= final["published"]
            or final["points_fused"] < 8*final["fused"] or final["current_map_fused"] < 3
            or final["maps"] != sum(e["event"]=="map_reset" for e in events)):
        raise ValueError("inconsistent LiDAR fusion counters")


def launch(a):
    from .dataset import instruction
    from .continuous_score import evaluate
    from .session import trial
    from adapters.airsim.sim import Pose

    if not a.ue_bin or (a.controller == "px4_sitl" and not a.sitl_build):
        raise ValueError("a local UE executable and applicable PX4 SITL build are required")
    if a.stage == "mission":
        if os.environ.get("UAV_EGO_SOCKET"):
            if not os.environ.get("UAV_EGO_WALLET"):
                raise ValueError("shared ledger is required for temporary credentials")
            # Authorize only at the metered transport boundary. Child processes
            # must never inherit the provider token as an environment variable.
            os.environ["VLM_API_KEY"] = "metered-local-session"
        if os.environ.get("UAV_ON_KEY_FILE") and not os.environ.get("VLM_API_KEY"):
            os.environ["VLM_API_KEY"] = Path(os.environ["UAV_ON_KEY_FILE"]).read_text().strip()
        if not os.environ.get("VLM_API_KEY"):
            raise ValueError("mission requires an explicitly provisioned model credential")
        os.environ["VLM_MODEL"] = a.model
    task = task_for(a)
    key = str(task["episode_id"])
    if not key.isdecimal():
        raise ValueError("invalid episode ID")
    variant = a.variant or "B0"
    root = a.out/a.scene/(a.motion+"-"+a.controller)/variant/a.proposal_mode/a.stage/key
    root.mkdir(parents=True, exist_ok=True)
    manifest = dict(scene=a.scene, episode=key, controller=a.controller, motion=a.motion,
                    stage=a.stage, proposal=a.proposal_mode, variant=variant, spec=SPEC, model=a.model,
                    calls=a.call_limit, revision=revision(),
                    task_hash=hashlib.sha256(json.dumps(task, sort_keys=True).encode()).hexdigest())
    if a.motion == "ego":
        manifest["planning_sensors"] = planning_sensors(a)
    lock = root/"manifest.json"
    if lock.exists():
        if not a.resume or json.loads(lock.read_bytes()) != manifest:
            raise ValueError("existing run requires matching --resume, or a new --out")
        if (root/"result.json").exists():
            print("already completed", key)
            return 0
    else:
        write_json(lock, manifest)
    folder = root/("attempt-%d" % time.time_ns())
    folder.mkdir()
    try:
        # No annotation, success flag or oracle object is passed into the trial.
        data = trial(a, Pose.start(task["start_pose"]), instruction(task), folder)
        if a.stage == "mission":
            result = evaluate(task, **data)
        else:
            result = data
        if a.motion == "ego":
            result["lidar"] = bool(getattr(a, "lidar", False))
            if result["lidar"]:
                events = [json.loads(s) for s in (folder/"events.jsonl").read_bytes().splitlines()]
                check_fusion(events, True)
                result["lidar_summary"] = next(r for r in events if r["event"] == "lidar_summary")
        write_json(root/"result.json", result)
        print(json.dumps(result))
    except BaseException as exc:
        write_json(folder/"interrupted.json", dict(error=type(exc).__name__, resumable=True))
        raise
    return 0
