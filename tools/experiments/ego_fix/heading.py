"""Paired PX4 v1.14 none_iris bench. Only sensor packets on a private simulator TCP link."""
import argparse
from collections import Counter
from contextlib import nullcontext
import csv
import hashlib
import json
import math
import os
from pathlib import Path
import select
import socket
from statistics import median
import subprocess
import time
from types import SimpleNamespace

from adapters.airsim.field import DEFAULT_GEO, dipole_declination
from adapters.airsim.instances import lease, startup, telemetry
from adapters.airsim.stack import Stack, HERE, PX4_REV, idle, wait, established
from adapters.airsim.ros_bridge import Telemetry
from navigation_core.storage import write_json
from tools.experiments.airsim_sitl.check_px4 import ticks


def summarize(samples):
    windows = []
    for reference, start in zip((0.,90.,180.,270.,0.), (19.,27.,35.,43.,52.)):
        errors = [math.remainder(yaw-reference,360.) for t,yaw in samples if start <= t <= start+3.]
        if len(errors) < 12:
            raise RuntimeError("insufficient MAVROS yaw samples in a hold")
        windows.append(dict(start_s=start, ned_deg=reference, n=len(errors),
                            signed_deg=median(errors), max_abs_deg=max(map(abs,errors))))
    return windows


def play(out, stack, build, aligned, integrated=False):
    import rospy
    from nav_msgs.msg import Odometry
    from adapters.airsim.instances import SLOT, PORTS
    if SLOT != 0:
        raise RuntimeError("use the reserved simulator slot 0")
    cfg = DEFAULT_GEO
    expected = dipole_declination(cfg["Latitude"], cfg["Longitude"])
    decl = expected if aligned else None
    root = out/"root"
    root.mkdir()
    etc = startup(build/"etc", out/"startup", SLOT, declination_deg=decl)
    src = Path(__file__).resolve().parents[1]/"airsim_sitl"/"sim_wire.cpp"
    helper = out/"generator"
    subprocess.run(["g++","-std=c++14","-Wno-address-of-packed-member","-I"+str(build/"mavlink"),
                    str(src),"-o",str(helper)],check=True)
    payload = subprocess.check_output([str(helper),"turns"])
    frames = list(ticks(payload, 15000))
    samples = []
    sim_time = 0.
    def record(msg):
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.*(q.w*q.z+q.x*q.y), 1.-2.*(q.y*q.y+q.z*q.z))
        samples.append((sim_time, math.remainder(90.-math.degrees(yaw), 360.)))

    with socket.socket() as server:
        server.setsockopt(socket.SOL_SOCKET,socket.SO_REUSEADDR,1)
        server.bind(("127.0.0.1", PORTS["sim_tcp"]))
        server.listen(1)
        server.settimeout(14.)
        # Initialize ROS before accepting PX4 so its simulator clock never
        # waits on the master, plugin loading or subscriber negotiation.
        launch = telemetry(HERE/"telemetry.launch", out/"telemetry.launch", SLOT)
        stack.start("mavros", ["roslaunch","-p",str(PORTS["ros"]),str(launch)])
        wait(lambda: established(PORTS["ros"]), 10.,stack.check,"missing local master")
        rospy.init_node("simulated_compass_probe",disable_signals=True)
        monitor = Telemetry()
        sub = rospy.Subscriber("/mavros/local_position/odom", Odometry, record, queue_size=8)
        coupled = None
        if integrated:
            if not aligned:
                raise ValueError("integrate only the calibrated fixture")
            from .coupled import CompassPlanner
            coupled = CompassPlanner(stack, monitor, out)
        stack.start("px4", [str(build/"bin/px4"), "-i", "0", "-d", str(etc)], root,
                    dict(PATH=os.environ["PATH"], HOME=str(root), PX4_SIM_MODEL="none_iris",
                         PX4_UXRCE_DDS_PORT="8888", PX4_SYS_AUTOSTART="10016", PX4_SIM_HOST_ADDR="127.0.0.1"))
        conn, addr = server.accept()
        with conn, (coupled or nullcontext()):
            if addr[0] != "127.0.0.1":
                raise RuntimeError("non-local simulator connection")
            stack.running = True
            conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            feedback = bytearray()
            conn.settimeout(.5)
            if coupled:
                coupled.thread.start()
            until = time.monotonic()
            for i, frame in enumerate(frames, 1):
                sim_time = .004*i
                if coupled:
                    coupled.t = sim_time
                    if coupled.error:
                        raise coupled.error
                conn.sendall(frame)
                until = max(until+.004,time.monotonic())
                while True:
                    remaining = until-time.monotonic()
                    if remaining <= 0. or not select.select([conn],[],[],remaining)[0]:
                        break
                    buf = conn.recv(16384)
                    if not buf:
                        raise RuntimeError("simulator wire closed")
                    feedback.extend(buf)
                if i%100 == 0:
                    if not coupled or not coupled.thread.is_alive():
                        stack.check()
                    if monitor.link and monitor.link[1].armed:
                        raise RuntimeError("expected unarmed software loop")
                    if i>=4500:
                        monitor.current()
            if coupled:
                coupled.close()
            sub.unregister()
            packets = subprocess.check_output([str(helper),"decode"],input=feedback).decode().splitlines()
            counts = Counter(int(p.split()[0]) for p in packets)
            if not counts[93]:
                raise RuntimeError("missing PX4 actuator feedback")
            startup_log = (out/"px4.log").read_text(errors="replace")
            if aligned and "EKF2_DECL_TYPE: curr: 7 -> new: 4" not in startup_log:
                raise RuntimeError("SITL did not load the scene declination mask")
            rospy.signal_shutdown("end heading probe")
            with (out/"headings.csv").open("w",newline="") as f:
                w = csv.writer(f)
                w.writerow(["sensor_s","mavros_yaw_ned_deg"])
                w.writerows(samples)
            result = dict(input_hash=hashlib.sha256(payload).hexdigest(), px4=PX4_REV,
                          mode="dipole" if aligned else "stock", configured_declination_deg=decl,
                          plans=coupled.records if coupled else [],
                          sensor_stale=startup_log.count("STALE!"), polling_timeouts=startup_log.count("poll timeout"),
                          sensor_frames=len(frames), actuator_telemetry=counts[93], armed=False,
                          mavros_samples=len(samples), windows=summarize(samples), rendered=False)
            if stack.lidar:
                from benchmarks.uav_on.continuous import check_fusion
                check_fusion(coupled.log.rows, True)
                result.update(synthetic_lidar=True, fusion=coupled.planner.lidar.summary())
            write_json(out/"summary.json", result)
            print(json.dumps(result), flush=True)


def run(build, out, mode, integrated=False, *, lidar=False):
    if lidar and (not integrated or mode != "dipole"):
        raise ValueError("the LiDAR fixture needs dipole --integrated")
    build, out = build.resolve(strict=True), out.resolve()
    revision = subprocess.check_output(["git","-C",str(build.parents[1]),"rev-parse","HEAD"],text=True).strip()
    if (revision != PX4_REV or build.name != "px4_sitl_default" or
            not (build/"etc/init.d-posix/airframes/10016_none_iris").is_file()):
        raise RuntimeError("expected pinned none_iris build")
    out.mkdir(parents=True)
    stack = Stack(SimpleNamespace(controller="px4_sitl", motion="ego", lidar=lidar), None, out)
    for k in ("ROS_MASTER_URI","ROS_IP","ROS_HOSTNAME","ROS_HOME","ROS_LOG_DIR"):
        os.environ[k] = stack.env[k]
    try:
        stack.lock = lease(out, 0)
        idle()
        if lidar:
            from adapters.airsim.instances import PORTS
            from tools.experiments.airsim_lidar.fixture import rpc_source
            with rpc_source(PORTS["rpc"], "clear"):
                play(out, stack, build, True, True)
        else:
            play(out, stack, build, mode=="dipole", integrated)
    finally:
        stack.__exit__()


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("build", type=Path)
    parser.add_argument("out",type=Path)
    parser.add_argument("mode",choices=["stock","dipole"])
    parser.add_argument("--integrated",action="store_true")
    parser.add_argument("--lidar",action="store_true",help="synthetic local LiDAR via AirSim RPC fixture")
    args = parser.parse_args()
    run(args.build,args.out,args.mode,args.integrated,lidar=args.lidar)
