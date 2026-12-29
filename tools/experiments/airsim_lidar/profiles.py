"""Offline profile check. No renderer, ROS, controller, model or network calls."""
import argparse
import hashlib
import json
from pathlib import Path
from unittest.mock import patch

from adapters.airsim import stack
from adapters.airsim.instances import ports
from adapters.airsim.lidar_profile import NAME, settings
from adapters.airsim.sim import Pose
from benchmarks.uav_on.dataset import read_tasks
from tools.experiments.continuous.check_profiles import audit


def check(data, upstream):
    scene = "CabinLake"
    rows = read_tasks(data, scene)
    if len(rows) != 51 or len({str(r["episode_id"]) for r in rows}) != 51:
        raise ValueError("expected all 51 validated starts")
    hashes = [hashlib.sha256(), hashlib.sha256()]
    for row in rows:
        pose = Pose.start(row["start_pose"])
        for slot in range(3):
            with patch.object(stack, "SLOT", slot):
                baseline, fused = [stack.profile(upstream, scene, pose, "px4_sitl", True, lidar=mode)
                                   for mode in (False, True)]
            for digest, config in zip(hashes, (baseline, fused)):
                digest.update(json.dumps(config, sort_keys=True, allow_nan=False).encode())
            drone = fused["Vehicles"]["Drone_1"]
            sensor = drone["Sensors"].pop(NAME)
            if (sensor != settings() or fused != baseline or NAME in baseline["Vehicles"]["Drone_1"]["Sensors"]
                    or drone["TcpPort"] != ports(slot)["sim_tcp"] or fused["ApiServerPort"] != ports(slot)["rpc"]):
                raise AssertionError("sensor leaked into another profile")
    return dict(scene=scene, starts=len(rows), slots=3, compared_pairs=3*len(rows),
                baseline_check=audit(data, upstream, scene), settings=settings(),
                depth_sha256=hashes[0].hexdigest(), fusion_sha256=hashes[1].hexdigest(),
                rendered=False, controller=False, model_calls=0)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data",type=Path,default=Path("outside/UAV-ON-data"))
    parser.add_argument("--upstream",type=Path,default=Path("outside/UAV_ON"))
    a = parser.parse_args()
    print(json.dumps(check(a.data,a.upstream),indent=2))
