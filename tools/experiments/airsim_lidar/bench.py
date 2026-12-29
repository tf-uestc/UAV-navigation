"""Disarmed map/trajectory probe. Real AirSim client, synthetic RPC server, real ROS/EGO."""
import argparse
from contextlib import nullcontext
import json
import math
import os
from pathlib import Path
import socket
import time
from types import SimpleNamespace

import numpy as np

from adapters.airsim.instances import PORTS, lease
from adapters.airsim.lidar import LidarWorker, preflight
from adapters.airsim.stack import Stack, established, wait
from adapters.airsim.stream import connect
from benchmarks.uav_on.continuous import check_fusion
from navigation_core.continuous import NoPlan
from navigation_core.storage import write_json
from tools.experiments.ego_fix.bench import Plant, loop
from tools.experiments.ego_fix.coupled import PlanReady
from .fixture import rpc_source


def request(plant, tag, delta, expected):
    """Stop at the planner output boundary, even on success."""
    def stop(_):
        raise PlanReady()

    try:
        plant.planner.follow(plant.pos + delta, plant.yaw, plant.check, stop)
    except PlanReady:
        actual = "spline"
    except NoPlan as exc:
        actual = str(exc)
    else:
        raise AssertionError("no result at the planning boundary")
    plant.log("test_request", name=tag, result=actual)
    if actual not in expected:
        raise AssertionError("%s: expected %s, got %s" % (tag, expected, actual))
    time.sleep(.23)
    return actual


def directions(plant, source, worker, check):
    planner = plant.planner
    enabled = source is not None
    report = {}
    free = ("spline",)
    unknown = ("unknown_trajectory",)
    blocked = ("invalid_or_occupied_goal", "occupied_trajectory")
    report["front"] = request(plant, "front", [1.2, 0., 0.], free)
    report["left_wall"] = request(plant, "left_wall", [0., 1.2, 0.], blocked if enabled else unknown)
    report["right"] = request(plant, "right", [0., -1.2, 0.], free if enabled else unknown)
    report["rear_gap"] = request(plant, "rear_gap", [-1.2, 0., 0.], unknown)
    if enabled:
        report["inflation"] = request(plant, "inflation", [0., .96, 0.], blocked)
        # A discontinuous change of a synthetic odometry input at rest forces
        # a fresh local map. No simulator or vehicle is moved.
        before = planner.lidar.summary()
        with plant.mutex:
            plant.pos = np.array([16., -3., 1.45])
            plant.yaw = math.pi/2
        time.sleep(.35)
        planner.ensure(check)
        latest = planner.lidar.summary()
        if latest["maps"] != before["maps"]+1 or latest["current_map_fused"] < 3:
            raise AssertionError("map shift reused prior scans")
        report["rotated_wall"] = request(plant, "rotated_wall", [-1.2, 0., 0.], blocked)
        report["rotated_right"] = request(plant, "rotated_right", [1.2, 0., 0.], free)
        report["rotated_gap"] = request(plant, "rotated_gap", [0., -1.2, 0.], unknown)
        # Conversely, real LiDAR deliveries must not refresh a stalled camera map.
        plant.front_m = None
        time.sleep(.26)
        before = planner.lidar.summary()
        time.sleep(.93)
        check()
        after = planner.lidar.summary()
        if (planner.prepared() or not planner.ready or planner.ready[1]["ready"]
                or after["fused"] != before["fused"] or after["published"] <= before["published"]+2):
            raise AssertionError("LiDAR substituted for a missing camera")
        report["missing_depth"] = "blocked"
        plant.front_m = 9.
        wait(planner.prepared, 5., check, "depth fusion did not recover")
        report["restored_depth"] = request(plant, "restored_depth", [1.2, 0., 0.], free)
        # Freeze the scan timestamp while depth and odometry stay live.
        source.freeze = True
        depth_before = planner.frames
        time.sleep(.22)
        fused = planner.lidar.summary()["fused"]
        time.sleep(1.1)
        plant.check()
        if (planner.prepared() or not planner.ready or planner.ready[1]["ready"] or
                planner.lidar.summary()["fused"] != fused or planner.frames <= depth_before+3):
            raise AssertionError("frozen scans refreshed readiness")
        try:
            worker.check()
        except RuntimeError:
            report["frozen_scan"] = "blocked"
        else:
            raise AssertionError("worker ignored sensor loss")
        report["depth_frames_during_freeze"] = planner.frames-depth_before
    return report


def conflict(plant, source, check):
    # Depth initially observes a clear front. A measured LiDAR hit wins even
    # when depth disagrees. Loss of those beams alone must not erase the hit.
    allowed = ("spline",)
    blocked = ("invalid_or_occupied_goal", "occupied_trajectory")
    target = [1.2, 0., 0.]
    planner = plant.planner
    result = {}

    def scans(mode, count):
        source.mode = mode
        goal = planner.lidar.summary()["fused"] + count
        wait(lambda: planner.lidar.summary()["fused"] >= goal, 6., check, "missing fresh scans")
        check()

    result["lidar_only_wall"] = request(plant, "lidar_only_wall", target, blocked)
    scans("front_gap", 8)
    result["absent_rays"] = request(plant, "absent_rays", target, blocked)
    scans("clear", 8)
    result["observed_clear"] = request(plant, "observed_clear", target, allowed)
    # A depth obstacle must survive clear LiDAR rays in the same volume.
    plant.front_m = .93
    scans("clear", 12)
    result["depth_only_wall"] = request(plant, "depth_only_wall", target, blocked)
    return result


def exercise(plant, source, case):
    planner = plant.planner
    worker = None
    enabled = source is not None
    report = {}
    try:
        plant.thread.start()
        wait(lambda: plant.telemetry.latest and plant.telemetry.link, 8., plant.stack.check, "no odometry")
        if enabled:
            rpc = connect(timeout=3)
            try:
                preflight(rpc, plant.telemetry, plant.check, plant.log)
            finally:
                rpc.client.close()
            worker = LidarWorker(planner)
            worker.thread.start()

        def check():
            plant.check()
            if worker:
                worker.check()

        planner.ensure(check)
        time.sleep(.6)
        check()
        if enabled:
            plant.log("lidar_ready", **planner.lidar.summary())
        if case == "motion":
            report = loop(plant)
            check()
        elif case == "conflict":
            report = conflict(plant, source, check)
        else:
            report = directions(plant, source, worker, check)
        if plant.telemetry.link[1].armed or (case != "motion" and np.linalg.norm(plant.vel) > 0):
            raise AssertionError("unexpected motion or arm state in simulation")
    finally:
        try:
            if worker:
                worker.stop()
        finally:
            plant.close()
    check_fusion(plant.log.rows, enabled)
    return dict(case=case, probes=report, lidar=enabled, rendered=False, synthetic_inputs=True,
                real_ego=True, px4=False, armed=False, model_calls=0, depth_frames=planner.frames,
                fusion=planner.lidar.summary() if enabled else None, rpc_reads=source.reads if enabled else 0)


def run(out, lidar, case):
    if case == 'conflict' and not lidar:
        raise ValueError('the conflict probe requires --lidar')
    out = out.resolve()
    out.mkdir(parents=True)
    stack = Stack(SimpleNamespace(controller="px4_sitl", motion="ego", lidar=lidar), None, out)
    stack.lock = lease(out, 0)
    try:
        with socket.socket() as sock:
            sock.bind(("127.0.0.1", 0))
            port = sock.getsockname()[1]
        stack.env.update(ROS_MASTER_URI="http://127.0.0.1:"+str(port))
        for k in ("ROS_MASTER_URI", "ROS_HOME", "ROS_LOG_DIR", "ROS_IP", "ROS_HOSTNAME"):
            os.environ[k] = stack.env[k]
        mode = dict(directions="room", motion="clear", conflict="front_wall")[case]
        with (rpc_source(PORTS["rpc"], mode) if lidar else nullcontext()) as source:
            stack.start("master", ["roscore", "-p", str(port)])
            wait(lambda: established(port), 15, stack.check, "private master unavailable")
            import rospy
            rospy.init_node("airsim_lidar_probe", disable_signals=True)
            try:
                report = exercise(Plant(stack, out), source, case)
            finally:
                rospy.signal_shutdown("end of isolated bench")
    finally:
        stack.__exit__()
    write_json(out/"summary.json", report)
    print(json.dumps(report), flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out", type=Path)
    parser.add_argument("--lidar", action="store_true")
    parser.add_argument("--case", choices=("directions", "motion", "conflict"), default="directions")
    args = parser.parse_args()
    run(args.out, args.lidar, args.case)
