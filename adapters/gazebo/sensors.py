"""Run the calibrated camera with the existing Gazebo-only SITL acceptance stack."""

import json
import math
import sys
import time
from pathlib import Path

import cv2
import message_filters
import numpy as np
import rospy
import tf2_ros
from cv_bridge import CvBridge
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from tf.transformations import quaternion_matrix

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools/deployment"))
from validate_segments import Trial as Trial, decode as decode
from navigation_core.interfaces import Action, Frame, Observation
from navigation_core.storage import write_json


def wrap(theta):
    return math.atan2(math.sin(theta), math.cos(theta))


class LiveSearch:
    def __init__(self, trial, out):
        self.trial, self.out = trial, out
        self.flight = rospy.Publisher("/uav/flight/command", String, queue_size=3)
        self.tf = tf2_ros.Buffer(cache_time=rospy.Duration(30))
        self.listener = tf2_ros.TransformListener(self.tf)
        self.bridge = CvBridge()
        self.latest = None
        self.sub = [
            message_filters.Subscriber("/iris_depth_camera/camera/" + s, Image)
            for s in ("rgb/image_raw", "depth/image_raw")
        ]
        self.sync = message_filters.TimeSynchronizer(self.sub, 6)
        self.sync.registerCallback(self.update)
        self.info = rospy.wait_for_message(
            "/iris_depth_camera/camera/depth/camera_info", CameraInfo, timeout=15
        )

    def update(self, rgb, depth):
        self.latest = (rgb, depth)

    def turn(self, yaw):
        t = self.trial
        t.wait(
            lambda: t.flight and t.flight.get("stop_confirmed") and t.flight.get("mode") == "HOLD",
            20,
            "hold before turn",
        )
        delta = abs(wrap(yaw - decode(t.odom.pose.pose)[1]))
        if delta < math.radians(3):
            return
        time.sleep(1.1)
        if not -.1 <= (rospy.Time.now()-t.odom.header.stamp).to_sec() <= .3:
            raise RuntimeError("stale odometry before turn")
        seq = t.flight["seq"] + 1
        self.flight.publish(
            String(
                data=json.dumps(
                    dict(
                        command="TURN",
                        yaw=wrap(yaw),
                        seq=seq,
                        flight_session_id=t.flight["flight_session_id"],
                    )
                )
            )
        )
        t.wait(
            lambda: t.flight.get("stop_id") == seq
            and t.flight.get("stop_confirmed")
            and abs(wrap(yaw - decode(t.odom.pose.pose)[1])) < math.radians(7),
            24,
            "confirmed yaw",
        )

    def capture_frame(self, name):
        minimum = rospy.Time.now().to_sec() + 0.15
        self.trial.wait(
            lambda: self.latest and self.latest[0].header.stamp.to_sec() >= minimum, 5, "fresh camera frame"
        )
        rgb, depth = self.latest
        transform = self.tf.lookup_transform(
            "map", rgb.header.frame_id, rgb.header.stamp, rospy.Duration(2)
        ).transform
        q = transform.rotation
        forward = quaternion_matrix((q.x, q.y, q.z, q.w))[:3, 2]
        p = transform.translation
        pose = [p.x, p.y, p.z, math.atan2(forward[1], forward[0])]
        if not cv2.imwrite(str(self.out / (name + ".jpg")), self.bridge.imgmsg_to_cv2(rgb, "bgr8")):
            raise IOError("frame write failed")
        np.savez_compressed(str(self.out / (name + ".npz")), depth=self.bridge.imgmsg_to_cv2(depth, "32FC1"))
        return dict(id=name, pose=pose, stamp=rgb.header.stamp.to_sec())

    def survey(self):
        first = decode(self.trial.odom.pose.pose)[1]
        frames = []
        for i in range(8):
            self.turn(first + math.radians(45 * i))
            frames.append(self.capture_frame(f"view{i}"))
        observation = Observation(tuple(self.info.K), tuple(map(Frame.parse, frames)))
        write_json(self.out / "views.json", observation.record())
        from tools.phase2.observation_event import first_panorama

        first_panorama(self.out, frames)

    def dispatch(self, action: Action, mission):
        if action.kind == "turn":
            self.turn(action.yaw)
            return None
        if action.kind == "visit":
            return self.trial.new(mission, waypoint=(*action.xy, 1.6))
        raise ValueError("SITL requires HOLD/landing through the verified executor")


class RoomCamera(LiveSearch):
    def turn(self, yaw):
        target = math.atan2(math.sin(yaw), math.cos(yaw))
        trial = self.trial

        def stable():
            f = trial.flight or {}
            return (
                f.get("owns_flight")
                and f.get("mode") == "HOLD"
                and f.get("stop_confirmed")
                and time.monotonic() - f.get("status_at", 0) < 0.65
            )

        def aligned():
            actual = decode(trial.odom.pose.pose)[1]
            return abs(math.atan2(math.sin(target - actual), math.cos(target - actual))) < math.radians(4)

        trial.wait(stable, 25, "fresh stationary hold for observation")
        if aligned():
            return
        # A command sequence may be consumed when pose feedback isn't fresh
        # enough. An accepted TURN has its own stop_id; check it before waiting
        # for yaw or issuing a fresh request. Never reissue an accepted turn.
        for attempt in range(4):
            trial.wait(stable, 18, "settled hold for camera turn")
            time.sleep(1.35)
            if not stable():
                continue
            f = trial.flight.copy()
            seq = f["seq"] + 1
            session = f["flight_session_id"]
            trial.record("room_turn", dict(seq=seq, target=target, attempt=attempt))
            self.flight.publish(
                String(data=json.dumps(dict(command="TURN", yaw=target, seq=seq, flight_session_id=session)))
            )
            deadline = time.monotonic() + 2.5
            while time.monotonic() < deadline:
                state = trial.flight
                if state["flight_session_id"] != session or not state.get("owns_flight"):
                    raise RuntimeError("flight ownership changed during camera turn")
                if state.get("stop_id") == seq:
                    trial.wait(
                        lambda: stable() and trial.flight.get("stop_id") == seq and aligned(),
                        28,
                        "accepted camera turn settled",
                    )
                    return
                time.sleep(0.06)
        raise RuntimeError("camera turn was never accepted by executor")
