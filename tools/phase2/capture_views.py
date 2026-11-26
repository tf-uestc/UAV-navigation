"""Collect paired metric RGB-D views in an isolated, simulation-only Gazebo world."""
import argparse
import json
import math
import time
from pathlib import Path

import cv2
import message_filters
import numpy as np
import rospy
from cv_bridge import CvBridge
from gazebo_msgs.msg import ModelState
from gazebo_msgs.srv import GetModelState, SetModelState
from sensor_msgs.msg import CameraInfo, Image


class Probe:
    def __init__(self):
        self.latest = None
        self.bridge = CvBridge()
        self.set_pose = rospy.ServiceProxy("/gazebo/set_model_state", SetModelState)
        self.get_pose = rospy.ServiceProxy("/gazebo/get_model_state", GetModelState)
        rospy.wait_for_service("/gazebo/set_model_state", timeout=60)
        self.subs = [message_filters.Subscriber("/survey_camera/camera/"+topic, Image)
                     for topic in ("rgb/image_raw", "depth/image_raw")]
        self.sync = message_filters.TimeSynchronizer(self.subs, 8)
        self.sync.registerCallback(self.update)
        self.info = rospy.wait_for_message("/survey_camera/camera/depth/camera_info", CameraInfo, timeout=60)

    def update(self, rgb, depth):
        self.latest = (rgb, depth)

    def view(self, x, y, z, yaw):
        state = ModelState(model_name="survey_camera", reference_frame="world")
        p = state.pose
        p.position.x, p.position.y, p.position.z = x, y, z
        p.orientation.z, p.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
        answer = self.set_pose(state)
        if not answer.success:
            raise RuntimeError(answer.status_message)
        threshold = rospy.Time.now().to_sec()+.35
        deadline = time.monotonic()+15
        while self.latest is None or self.latest[0].header.stamp.to_sec() < threshold:
            if time.monotonic()>deadline:
                raise TimeoutError("no fresh aligned images")
            time.sleep(.02)
        rgb, depth = self.latest
        self.last_stamp=rgb.header.stamp.to_sec()
        measured = self.get_pose("survey_camera","world").pose
        q = measured.orientation
        measured_yaw = math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        pose = [measured.position.x, measured.position.y, measured.position.z, measured_yaw]
        if max(abs(a-b) for a,b in zip(pose[:3],(x,y,z)))>.02 or abs(math.sin((measured_yaw-yaw)/2))>.01:
            raise RuntimeError("probe pose did not settle")
        return self.bridge.imgmsg_to_cv2(rgb,"bgr8"), self.bridge.imgmsg_to_cv2(depth,"32FC1"), pose


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("out", type=Path)
    parser.add_argument("--pose",nargs=3,type=float,default=[1.01,.98,1.65])
    args=parser.parse_args()
    args.out.mkdir(parents=True,exist_ok=True)
    rospy.init_node("capture_phase2_probe",anonymous=True)
    probe=Probe()
    frames=[]
    for i in range(8):
        rgb, depth, pose=probe.view(*args.pose, math.radians(45*i))
        name=f"view{i}"
        if not cv2.imwrite(str(args.out/(name+".jpg")),rgb,[cv2.IMWRITE_JPEG_QUALITY,93]):
            raise IOError("frame write failed")
        np.savez_compressed(str(args.out/(name+".npz")),depth=depth)
        frames.append(dict(id=name,pose=pose))
    (args.out/"views.json").write_text(json.dumps(dict(K=list(probe.info.K),frames=frames),indent=2))


if __name__=="__main__":
    main()
