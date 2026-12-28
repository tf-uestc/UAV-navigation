"""ROS integration tests. Private master, synthetic/archive input only, no controller."""
import argparse
from collections import Counter, deque
import json
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import tempfile
import time

import cv2
import numpy as np

from adapters.airsim.geometry import RAY_NORM, Reject, rotation
from adapters.airsim.ros_bridge import Bridge, Packet
from .resources import Monitor


def test(case, out, source, seconds):
    import rospy
    import tf2_ros
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import Path as Plan
    from sensor_msgs.msg import CameraInfo, Image, PointCloud2
    from std_msgs.msg import String
    if (not os.environ["ROS_MASTER_URI"].startswith("http://127.0.0.1:") or
            os.environ["UAV_ODOM_TOPIC"] != "/sandbox/odom"):
        raise RuntimeError("private master required")
    rospy.init_node("calibrated_replay")
    tf = tf2_ros.Buffer()
    listener = tf2_ros.TransformListener(tf)
    bridge = Bridge(replay=True)
    states, paths = deque(maxlen=500), deque(maxlen=20)
    received = {}
    def on_result(msg):
        row = json.loads(msg.data)
        if row["status"] == "OK":
            received.setdefault(row["goal_id"], time.monotonic())
        states.append(row)
    ready, topics, seen = {}, {}, Counter()
    request = rospy.Publisher("/uav/planning/request", String, queue_size=2)
    cancel = rospy.Publisher("/uav/cancel_planning", String, queue_size=2)
    subs = [
        rospy.Subscriber("/uav/planning/readiness", String, lambda m: ready.update(json.loads(m.data))),
        rospy.Subscriber("/uav/planning/result", String, on_result),
        rospy.Subscriber("/uav/trajectory_preview", Plan, paths.append)]
    def receive(msg, name):
        topics[name] = msg
        seen[name] += 1
    for pub, kind in [(bridge.info, CameraInfo), (bridge.rgb_info, CameraInfo), (bridge.rgb, Image),
                      (bridge.points, PointCloud2), (bridge.depth, Image), (bridge.pose, PoseStamped)]:
        subs.append(rospy.Subscriber(pub.name, kind, receive, pub.name, queue_size=1))
    start = time.monotonic()
    while not bridge.depth.get_num_connections() >= 2 or not request.get_num_connections():
        if time.monotonic()-start > 14:
            raise TimeoutError("graph not ready")
        time.sleep(.05)
    assert rospy.get_param("/ego_planner_node/fsm/require_known_space") is True
    assert rospy.get_param("/ego_planner_node/grid_map/fx") == 128
    blank = np.zeros((512, 512, 3), np.uint8)
    begin = time.monotonic()
    count, good, dropped, times = 0, 0, 0, []
    xyz = np.array([0., 0., 1.5])

    def tick():
        nonlocal count
        x = min(0., -1.6+(time.monotonic()-begin)*.8)
        p = np.array([x, 0., 1.5])
        packet = Packet(rospy.Time.now().to_nsec(), p, np.eye(3), (3.-x)*RAY_NORM,
                        blank if count % 12 == 0 else None)
        bridge.publish(packet)
        count += 1
        time.sleep(.045)

    def until(predicate, limit=4.):
        end = time.monotonic()+limit
        while True:
            tick()
            if predicate():
                return
            if time.monotonic() > end:
                raise TimeoutError((dict(ready), list(states)[-3:]))

    if case == "recorded":
        for episode in sorted(source.glob("CabinLake-A4-*")):
            origin = None
            for manifest in sorted(episode.glob("step-*/views.json")):
                doc = json.loads(manifest.read_bytes())
                pos = np.array(doc["origin"][:3])
                if origin is None:
                    origin = pos
                # Independent localized snapshots, never interpolate across discrete actions.
                # Keep only positions inside the existing volume. No goals or cross-task scoring.
                local = pos-origin+xyz
                if max(abs(local[:2])) > 17 or not .4 < local[2] < 2.3:
                    dropped += 1
                    continue
                with np.load(str(manifest.parent/"view0.npz")) as files:
                    ranges = files["depth_perspective" if "depth_perspective" in files else "depth"]
                rgb = cv2.imread(str(manifest.parent/"view0.jpg"))
                try:
                    bridge.publish(Packet(rospy.Time.now().to_nsec(), local, rotation(doc["origin"][3]), ranges, rgb))
                except Reject:
                    dropped += 1
                    continue
                count += 1
                good += int(bool(ready.get("ready")))
                time.sleep(.065)
        assert good and count >= 25
    else:
        until(lambda: ready.get("ready") and time.monotonic()-begin > 3., 12.)
        session = dict(gateway_session_id=ready["gateway_session_id"], mission_id="guarded-replay",
                       schema_version=1)
        def send(idx, goal):
            request.publish(String(data=json.dumps(dict(session, goal_id=idx, goal=goal, frame_id="map"))))
        def event(idx, *names):
            return next((s for s in reversed(list(states)) if s["goal_id"] == idx and s["status"] in names), None)
        def stop(idx):
            cancel.publish(String(data=json.dumps(dict(session, through_goal_id=idx))))
            until(lambda: event(idx, "CANCELLED"))
        if case == "deadline":
            send(1, [1.5, 0., 1.5])
            until(lambda: event(1, "FAILED"))
            assert event(1, "FAILED")["reason"] == "planning_deadline"
        else:
            send(1, [4.6, 0., 1.5])
            until(lambda: event(1, "FAILED", "REJECTED", "STOP"))
            assert not event(1, "OK")
            blocked = event(1, "FAILED", "REJECTED", "STOP")
            for idx in range(2, 100000):
                goal = [1.5 if idx % 2 == 0 else 1.8, 0., 1.5]
                paths.clear()
                t = time.monotonic()
                send(idx, goal)
                until(lambda: event(idx, "OK") and paths)
                times.append((received.pop(idx)-t)*1000)
                samples = np.array([[s.pose.position.x, s.pose.position.y, s.pose.position.z]
                                    for s in paths[-1].poses])
                assert len(samples) > 2 and np.isfinite(samples).all()
                assert np.linalg.norm(samples[0]-xyz) < .15 and np.linalg.norm(samples[-1]-goal) < .15
                assert samples[:, 0].max() < 3.65 and np.max(np.abs(samples[:, 1:]-xyz[1:])) < .3
                assert np.linalg.norm(np.diff(samples, axis=0), axis=1).max() < .15
                if idx <= 3:
                    np.savetxt(str(out/("path%d.csv" % idx)), samples, fmt="%.6f", delimiter=",",
                               header="x,y,z", comments="")
                stop(idx)
                if idx == 2:
                    send(idx, goal)
                    until(lambda: event(idx, "REJECTED"))
                    assert event(idx, "REJECTED")["reason"] == "retired_goal"
                if idx >= 3 and time.monotonic()-begin >= seconds:
                    break
                pause = time.monotonic()+.75
                until(lambda: time.monotonic() >= pause)
            good = len(times)
    time.sleep(.12)
    assert len(seen) == 6 and min(seen.values()) > 0
    assert topics[bridge.info.name].K[2] == 127.5 and topics[bridge.rgb_info.name].K[2] == 255.5
    assert topics[bridge.points.name].width > 0
    assert topics[bridge.depth.name].header.stamp == topics[bridge.pose.name].header.stamp
    assert topics[bridge.rgb.name].encoding == "bgr8"
    transform = tf.lookup_transform("map", "airsim_front_optical", rospy.Time(0), rospy.Duration(.4))
    camera = topics[bridge.pose.name].pose.position
    pos = transform.transform.translation
    assert np.linalg.norm([camera.x-pos.x, camera.y-pos.y, camera.z-pos.z]) < 1e-5
    summary = dict(case=case, frames=count, excluded=dropped, ready_frames_or_plans=good,
                   observed=dict(seen), elapsed_s=round(time.monotonic()-begin, 2), execution=False,
                   last_status=list(states)[-1] if states else None)
    if times:
        summary.update(guard_rejection=blocked["reason"], cancellations=len(times),
                       request_to_ok_ms=np.percentile(times, [50, 95, 100]).round(2).tolist())
        np.savetxt(str(out/"latency.csv"), times, fmt="%.4f", header="request_to_ok_ms", comments="")
    (out/"summary.json").write_text(json.dumps(summary, indent=2)+"\n")
    print(json.dumps(summary), flush=True)


def launch(args):
    out = args.out.resolve()
    out.mkdir(parents=True, exist_ok=False)
    base = Path(__file__).resolve().parents[1]/"airsim_sitl"
    with tempfile.TemporaryDirectory() as home, (out/"graph.log").open("w") as log:
        with socket.socket() as sock:
            sock.bind(("127.0.0.1", 0))
            port = str(sock.getsockname()[1])
        env = dict(os.environ, ROS_HOME=home, ROS_LOG_DIR=home, ROS_IP="127.0.0.1",
                   ROS_HOSTNAME="127.0.0.1", ROS_MASTER_URI="http://127.0.0.1:"+port,
                   UAV_ODOM_TOPIC="/sandbox/odom", OPENBLAS_NUM_THREADS="1")
        graph = base/"planning.launch"
        if args.case == "deadline":
            # Fault injection inside a temporary copy only. The gateway's request
            # is routed to a sink while real EGO map heartbeats continue.
            import xml.etree.ElementTree as ET
            original = base.parents[2]/"ws/src/uav_vln_bringup/launch/planner_verified.launch"
            tree = ET.parse(str(original))
            gateway = tree.find(".//node[@name='managed_planner']")
            ET.SubElement(gateway, "remap", {"from": "/uav/ego/command", "to": "/test/dropped"})
            ET.SubElement(gateway, "param", {"name": "plan_timeout", "value": "0.5"})
            tree.write(str(out/"gateway.launch"))
            graph = out/"timeout.launch"
            graph.write_text((base/"planning.launch").read_text().replace(
                "$(find uav_vln_bringup)/launch/planner_verified.launch", str(out/"gateway.launch")))
        proc = subprocess.Popen(["roslaunch", "-p", port, str(graph)], env=env, cwd=home,
                                start_new_session=True, stdout=log, stderr=subprocess.STDOUT)
        try:
            with Monitor(out/"load.jsonl") as monitor:
                subprocess.run([sys.executable, "-m", "tools.experiments.continuous.cases",
                                *sys.argv[1:], "--child"], env=env, check=True, timeout=args.seconds+100)
                if proc.poll() is not None:
                    raise RuntimeError("graph exited unexpectedly")
            (out/"load.json").write_text(json.dumps(monitor.summary())+"\n")
        finally:
            if proc.poll() is None:
                proc.send_signal(signal.SIGINT)
                proc.wait(timeout=30)


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("case", choices=["recorded", "wall", "deadline"])
    p.add_argument("out", type=Path)
    p.add_argument("--source", type=Path)
    p.add_argument("--seconds", type=float, default=5.)
    p.add_argument("--child", action="store_true", help=argparse.SUPPRESS)
    a = p.parse_args()
    if a.child:
        test(a.case, a.out, a.source, a.seconds)
    else:
        launch(a)
