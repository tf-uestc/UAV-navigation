"""Exercise real task start transforms and AirSim settings offline. No scene or flight RPC."""
import argparse
import hashlib
import json
import math
from pathlib import Path

from adapters.airsim.geometry import enu_flu
from adapters.airsim.sim import Pose
from adapters.airsim.stack import EGO_OFFSET, PORTS, profile
from benchmarks.uav_on.dataset import read_tasks
from navigation_core.continuous import CFG


def audit(data, upstream, scene):
    tasks = read_tasks(data, scene)
    if not tasks or len({t["episode_id"] for t in tasks}) != len(tasks):
        raise ValueError("empty or duplicate episode IDs")
    heights, sig, max_error = [], hashlib.sha256(), 0.
    for row in sorted(tasks, key=lambda t: int(t["episode_id"])):
        start = row["start_pose"]
        pose = Pose.start(start)
        if not -80 < pose.ned[2] < -.8:
            raise ValueError("height outside simulated ascent range")
        heights.append(-pose.ned[2])
        p, r = enu_flu(pose.ned, start["start_quaternionr"])
        err = abs(math.remainder(math.atan2(r[1, 0], r[0, 0])-pose.enu()[3], 2*math.pi))
        if math.dist(p, pose.enu()[:3]) > 1.e-6 or err > 1.e-6:
            raise ValueError("start transform mismatch")
        max_error = max(err, max_error)
        for controller, ego in (("simpleflight", False), ("px4_sitl", False), ("px4_sitl", True)):
            cfg = profile(upstream, scene, pose, controller, ego)
            drone = cfg["Vehicles"]["Drone_1"]
            px4 = controller == "px4_sitl"
            if (cfg["LocalHostIp"] != "127.0.0.1" or cfg["ApiServerPort"] != PORTS["rpc"]
                    or cfg["ClockSpeed"] != 1 or drone["VehicleType"] != ("PX4Multirotor" if px4 else "SimpleFlight")
                    or (drone["X"], drone["Y"], drone["Z"]) != (*pose.ned[:2], 0)
                    or abs(math.radians(drone["Yaw"])-pose.yaw) > 1.e-6):
                raise ValueError("profile mismatch")
            if px4 and (not drone["UseTcp"] or drone["UseSerial"] or not drone["LockStep"]
                        or drone["ControlIp"] != "127.0.0.1" or drone["TcpPort"] != PORTS["sim_tcp"]):
                raise ValueError("PX4 transport mismatch")
            cameras = drone["Cameras"]
            if set(cameras) != ({"0", "1", "2", "3"} | ({"ego_depth"} if ego else set())):
                raise ValueError("unexpected cameras")
            if ego and cameras["ego_depth"] != dict(cameras["0"], X=EGO_OFFSET):
                raise ValueError("separate depth camera calibration mismatch")
            sig.update(json.dumps([row["episode_id"], cfg], sort_keys=True,
                                  separators=(",", ":"), allow_nan=False).encode())
    return dict(tasks=len(tasks), profiles_checked=len(tasks)*3,
                start_height_m=[round(min(heights), 3), round(max(heights), 3)],
                max_yaw_error_rad=max_error, profiles_sha256=sig.hexdigest())


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data", type=Path, default=Path("outside/UAV-ON-data"))
    parser.add_argument("--upstream", type=Path, default=Path("outside/UAV_ON"))
    parser.add_argument("--scene", choices=["CabinLake", *CFG["generalization"]], action="append")
    parser.add_argument("--dry-run", action="store_true", help="validate in memory, the only supported operation")
    args = parser.parse_args()
    scenes = args.scene or ["CabinLake", *CFG["generalization"]]
    print(json.dumps(dict(rendered=False, controller_connected=False,
                          scenes={s: audit(args.data, args.upstream, s) for s in scenes}), indent=2))
