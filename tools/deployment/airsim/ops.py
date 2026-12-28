"""Read-only health checks, profile generation and owner-scoped cleanup for a future Linux host."""
import argparse
import gzip
import json
import os
from pathlib import Path
import platform
import shutil
import signal
import subprocess
import sys
import time

from adapters.airsim.sim import Pose
from adapters.airsim.stack import PORTS, PX4_REV, idle, profile
from benchmarks.uav_on.dataset import read_tasks


def selected(args):
    tasks = read_tasks(args.data, args.scene)
    task, = [t for t in tasks if str(t["episode_id"]) == args.episode]
    return profile(args.upstream, args.scene, Pose.start(task["start_pose"]), args.controller,
                   args.motion == "ego")


def health(args):
    import pwd
    import airsim
    from ego_planner.msg import Bspline
    import rospy
    import tf
    import mavros_msgs
    from sensor_msgs import point_cloud2
    checked = {}
    if platform.machine() != "x86_64" or sys.version_info[:2] != (3, 8):
        raise RuntimeError("use Focal x86_64, ROS Noetic and the client environment")
    for key, cmd in {
        "ros": ["rosversion", "-d"], "mavros": ["rosversion", "mavros"],
        "px4": ["git", "-C", str(args.sitl_build.resolve().parents[1]), "rev-parse", "HEAD"],
        "gpu": ["nvidia-smi", "--query-gpu=name,memory.free", "--format=csv,noheader"],
        "ego": ["rospack", "find", "ego_planner"],
        "bringup": ["rospack", "find", "uav_vln_bringup"],
    }.items():
        checked[key] = subprocess.check_output(cmd, text=True, timeout=15).strip()
    if checked["ros"] != "noetic" or checked["px4"] != PX4_REV:
        raise RuntimeError("wrong ROS or PX4 revision")
    if not all(hasattr(Bspline(), k) for k in ("planner_session_id", "goal_id", "emergency_stop")):
        raise RuntimeError("unpatched EGO messages")
    if not Path("/usr/share/GeographicLib/geoids/egm96-5.pgm").is_file():
        raise RuntimeError("missing Geoid data")
    for binary in (args.ue_bin, args.sitl_build/"bin/px4",
                   Path(checked["ego"]).parents[1]/"lib/ego_planner/ego_planner_node"):
        if not binary.is_file() or not os.access(binary, os.X_OK):
            raise RuntimeError("missing executable "+str(binary.name))
        if "X86-64" not in subprocess.check_output(["readelf", "-h", str(binary)], text=True):
            raise RuntimeError("unexpected ELF architecture")
    user = pwd.getpwnam(args.ue_user)
    if user.pw_uid == 0:
        raise RuntimeError("UE cannot run as root")
    if os.getuid() == 0:
        subprocess.run(["runuser", "-u", user.pw_name, "--", "test", "-x", str(args.ue_bin)], check=True)
    subprocess.run(["vulkaninfo"], stdout=subprocess.DEVNULL, timeout=25, check=True)
    idle()
    selected(args)
    checked.update(free_gib=round(shutil.disk_usage(args.ue_bin.parent).free/2**30, 2),
                   ports_idle=True, template=True, renderer_tested=False)
    print(json.dumps(checked, indent=2))


def identity(pid):
    try:
        fields = Path("/proc/%d/stat" % pid).read_text().rsplit(")", 1)[1].split()
        return fields[19], fields[2], Path("/proc/%d/exe" % pid).resolve(strict=True).name
    except (OSError, IndexError):
        return None


def cleanup(path, execute):
    # A capability is scoped to an individual attempt, a matching process start tick,
    # its own process group and the logged executable. Never stop a system-wide service.
    attempt = path.resolve(strict=True)
    if not attempt.name.startswith("attempt-") or not (attempt/"settings.json").is_file():
        raise ValueError("select an owned attempt directory")
    records = [json.loads(s) for s in (attempt/"processes.jsonl").read_text().splitlines()]
    for record in reversed(records):
        pid = int(record["pid"])
        if record["role"] not in ("px4", "ue", "mavros", "planner") or pid <= 1:
            raise ValueError("unrecognized owner")
        current = identity(pid)
        if not current or current[:2] != (record["ticks"], str(pid)):
            continue
        cmd = Path("/proc/%d/cmdline" % pid).read_bytes().split(b"\0")
        names = {Path(os.fsdecode(v)).name for v in cmd[:2]}
        if record["executable"] not in names:
            raise RuntimeError("PID no longer matches executable")
        workdir = Path(os.readlink("/proc/%d/cwd" % pid))
        owned = workdir == attempt or attempt in workdir.parents
        if record["role"] == "ue":
            owned = bool(record.get("user_dir") and
                         ("-UserDir="+record["user_dir"]).encode() in cmd)
        if not owned:
            raise RuntimeError("wrong attempt")
        print("owned group", record["role"], pid)
        if execute:
            if identity(pid) != current:
                raise RuntimeError("owner changed")
            os.killpg(pid, signal.SIGINT)
            for _ in range(100):
                if identity(pid) != current:
                    break
                time.sleep(.1)
            if identity(pid) == current:
                raise RuntimeError("group did not acknowledge stop")
    if execute:
        for file in attempt.glob("*.log"):
            if file.is_symlink() or file.stat().st_size < 65536 or file.with_suffix(".log.gz").exists():
                continue
            with file.open("rb") as src, gzip.open(str(file)+".gz", "xb") as dest:
                shutil.copyfileobj(src, dest)
            with gzip.open(str(file)+".gz", "rb") as check:
                if sum(len(b) for b in iter(lambda: check.read(65536), b"")) != file.stat().st_size:
                    raise RuntimeError("incomplete archive")
            file.unlink()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("op", choices=("health", "profile", "cleanup"))
    parser.add_argument("--scene", default="CabinLake")
    parser.add_argument("--episode", default="0")
    parser.add_argument("--controller", choices=("simpleflight", "px4_sitl"), default="px4_sitl")
    parser.add_argument("--motion", choices=("ego", "waypoint"), default="ego")
    parser.add_argument("--data", default=Path("outside/UAV-ON-data"), type=Path)
    parser.add_argument("--upstream", default=Path("outside/UAV_ON"), type=Path)
    parser.add_argument("--ue-bin", type=Path)
    parser.add_argument("--ue-user", default="uavsim")
    parser.add_argument("--sitl-build", type=Path, default=os.getenv("SITL_BUILD"))
    parser.add_argument("--out", type=Path)
    parser.add_argument("--attempt", type=Path)
    parser.add_argument("--dry-run", action="store_true")
    parser.add_argument("--execute", action="store_true")
    args = parser.parse_args()
    if args.op == "profile":
        cfg = selected(args)
        if args.dry_run or not args.out:
            print(json.dumps(dict(port=cfg["ApiServerPort"], cameras=list(cfg["Vehicles"]["Drone_1"]["Cameras"]))))
        else:
            with args.out.open("x", encoding="utf-8") as f:
                json.dump(cfg, f, indent=2)
    elif args.op == "cleanup":
        if args.attempt is None:
            parser.error("supply --attempt")
        cleanup(args.attempt, args.execute and not args.dry_run)
    elif args.dry_run:
        print(json.dumps(dict(checks=["ROS", "EGO", "PX4", "UE", "MAVROS", "GPU", "template"],
                              ports=PORTS, rendering=False)))
    else:
        if not args.sitl_build or not args.ue_bin:
            parser.error("supply --ue-bin and --sitl-build")
        health(args)


if __name__ == "__main__":
    main()
