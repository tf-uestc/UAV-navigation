"""Stationary-start regression for the AirSim EGO binding. No renderer, FCU or control publisher."""
import argparse
import json
import os
from pathlib import Path
import socket
import threading
import time
from types import SimpleNamespace

import numpy as np

from adapters.airsim.ego import Planner
from adapters.airsim.geometry import RAY_NORM, RAYS, rotation
from adapters.airsim.ros_bridge import Telemetry
from adapters.airsim.stack import EGO_OFFSET, Stack, established, wait
from navigation_core.continuous import Journal, NoPlan
from navigation_core.storage import write_json
from .resources import Monitor


def run(out, climb=False):
    out.mkdir(parents=True)
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        port = s.getsockname()[1]
    stack = Stack(SimpleNamespace(controller="simpleflight", motion="ego"), None, out)
    stack.env.update(ROS_MASTER_URI="http://127.0.0.1:"+str(port))
    for k in ("ROS_MASTER_URI", "ROS_HOME", "ROS_LOG_DIR", "ROS_IP", "ROS_HOSTNAME"):
        os.environ[k] = stack.env[k]
    try:
        stack.start("master", ["roscore", "-p", str(port)])
        wait(lambda: established(port), 15, stack.check, "missing master")
        return exercise(stack, out, climb)
    finally:
        stack.__exit__()


def exercise(stack, out, climb):
    import rospy
    from nav_msgs.msg import Odometry
    from mavros_msgs.msg import State
    rospy.init_node("kinematic_air_input", disable_signals=True)
    telemetry = Telemetry()
    journal = Journal(out/"events.jsonl")
    planner = Planner(stack, telemetry, journal)
    pub = rospy.Publisher("/mavros/local_position/odom", Odometry, queue_size=4)
    state = rospy.Publisher("/mavros/state", State, queue_size=1)
    done = threading.Event()
    errors, path = [], []
    # The map must be centered in the presence of a distant odometry origin.
    origin = np.array([31., -55., 10.])
    p = origin.copy()
    v = np.zeros(3)
    heading = 0.
    lock = threading.Lock()

    def publish():
        last = time.monotonic()
        try:
            while not done.is_set():
                t = time.monotonic()
                with lock:
                    p[:] += (t-last)*v
                    pos, speed, yaw = p.copy(), v.copy(), heading
                last = t
                stamp = rospy.Time.now()
                o = Odometry()
                o.header.stamp, o.header.frame_id, o.child_frame_id = stamp, "map", "base_link"
                o.pose.pose.orientation.w = np.cos(yaw/2)
                o.pose.pose.orientation.z = np.sin(yaw/2)
                o.pose.pose.position.x, o.pose.pose.position.y, o.pose.pose.position.z = pos
                o.twist.twist.linear.x, o.twist.twist.linear.y, o.twist.twist.linear.z = speed
                state.publish(State(connected=True, armed=False))
                pub.publish(o)
                if len(path) % 2 == 0:
                    # Dedicated measured rays originate at the proposed 15 cm camera offset.
                    cosine, sine = np.cos(yaw), np.sin(yaw)
                    z = (4.4-EGO_OFFSET*cosine-(pos[0]-origin[0]))/(cosine+sine*RAYS[:,:,0])
                    planner.depth(stamp.to_nsec(), pos, rotation(yaw), z*RAY_NORM)
                path.append([t-journal.start, *(pos-origin), *speed])
                done.wait(.022)
        except BaseException as exc:
            errors.append(exc)

    def act(speed):
        with lock:
            v[:] = speed
        time.sleep(.045)

    def turn(angle):
        nonlocal heading
        act([0., 0., 0.])
        for sample in np.linspace(heading, angle, 15):
            with lock:
                heading = sample
            time.sleep(.07)
        time.sleep(.45)

    def check():
        stack.check()
        if errors:
            raise errors[0]
        telemetry.current()

    worker = threading.Thread(target=publish, daemon=True)
    worker.start()
    try:
        wait(lambda: telemetry.latest and telemetry.link, 6, stack.check, "synthetic odometry")
        planner.ensure(check)
        time.sleep(1.8)
        route = ([[1.25, 0., .23], [2.25, .12, .6], [3.4, .16, 1.0]] if climb
                 else [[1.5, 0., 0.], [2.65, .15, 0.]])
        for delta in route:
            try:
                planner.track(origin+delta, 0., check, act, turn)
            finally:
                act([0., 0., 0.])
            time.sleep(.6)
            assert np.linalg.norm(p-origin-delta) < .22
        before = p.copy()
        try:
            planner.follow(origin+[4.86, .15, route[-1][2]], 0., check, act)
        except NoPlan as exc:
            blocked = str(exc)
        else:
            raise AssertionError("wall crossing must be rejected")
        # Beyond a wall, EGO may keep searching for a detour up to the time limit.
        # Separately require a positive occupancy rejection *on* the wall itself.
        assert np.linalg.norm(before-p) < .02 and max(row[1] for row in path) < 4.05
        assert blocked in (
            "occupied_trajectory", "unknown_trajectory", "outside_known_map", "emergency_stop",
            "planning_failed", "failed_to_generate_trajectory", "invalid_or_occupied_goal",
            "planner_timeout", "planning_deadline")
        time.sleep(.5)
        try:
            planner.follow(origin+[4.4, .15, route[-1][2]], 0., check, act)
        except NoPlan as exc:
            occupied = str(exc)
        else:
            raise AssertionError("occupied endpoint accepted")
        assert occupied in ("invalid_or_occupied_goal", "occupied_trajectory")
        assert np.linalg.norm(before-p) < .02
        resets = sum(e["event"] == "map_reset" for e in journal.rows)
        assert resets >= (2 if climb else 1)
        result = dict(backend="AirSim EGO binding / synthetic kinematics", samples=len(path),
                      map_sessions=resets, goals=route, camera_offset_m=EGO_OFFSET,
                      successful_goals=len(route), blocked=blocked, occupied=occupied, obstacle_motion_m=float(np.linalg.norm(before-p)),
                      reobservations=sum(e["event"] == "replan" for e in journal.rows),
                      last_position=(p-origin).tolist(), wall_x=4.4,
                      end_s=path[-1][0], airsim_rendered=False, controller_connected=False)
        write_json(out/"summary.json", result)
        print(json.dumps(result), flush=True)
    finally:
        done.set()
        worker.join(3)
        np.savetxt(str(out/"motion.csv"), path, delimiter=",", fmt="%.5f",
                   header="t,x,y,z,vx,vy,vz", comments="")
        rospy.signal_shutdown("kinematic test finished")


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("out", type=Path)
    p.add_argument("--climb", action="store_true")
    p.add_argument("--dry-run", action="store_true")
    a = p.parse_args()
    if a.dry_run:
        print("private ROS + guarded EGO + synthetic feedback only")
    else:
        run(a.out, a.climb)
