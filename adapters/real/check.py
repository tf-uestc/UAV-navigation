"""Read-only ROS1 input audit. No flight, services, TF broadcasts or device startup."""
import json
from pathlib import Path
import time

import numpy as np
from navigation_core.localization.transforms import quat_matrix, transform, mounting, inverse


def profile():
    return json.loads((Path(__file__).resolve().parents[2]/"configs/localization/real.yaml").read_text())


def body_pose(p, q, body_from_imu):
    if body_from_imu is None:
        return None
    return transform(np.asarray(p),quat_matrix(q)) @ inverse(mounting(body_from_imu))


def audit():
    import rospy
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Image, CameraInfo

    cfg=profile()
    rospy.init_node("localization_input_check",anonymous=True,disable_rosout=True)
    if rospy.get_param("/use_sim_time",False):
        raise RuntimeError("real input check refuses simulation time")
    summary={}
    def inspect(m,name):
        stamp=m.header.stamp.to_sec()
        frames=m.header.frame_id
        values=dict(frame=frames,stamp=stamp,age_s=rospy.get_time()-stamp)
        if name in ("propagated","lio"):
            pose=m.pose.pose
            p,q=pose.position,pose.orientation
            xyz,xyzw=[p.x,p.y,p.z],[q.x,q.y,q.z,q.w]
            quat_matrix(xyzw)
            values.update(position=xyz,child=m.child_frame_id)
            if name=="propagated":
                body=body_pose(xyz,xyzw,cfg["body_from_imu_xyz_rpy"])
                values["local_from_body"]=None if body is None else body.tolist()
            if not np.isfinite(xyz).all():
                raise ValueError("non-finite position")
        else:
            values.update(size=[m.width,m.height])
        if stamp<=0 or not frames or not -.05<=values["age_s"]<=.5:
            raise ValueError("missing or stale sensor data")
        return values

    # Collect headers only; no image recording, controller or parameter writes.
    for k,topic in cfg["ros_topics"].items():
        cls=Odometry if k in ("lio","propagated") else (CameraInfo if k=="info" else Image)
        try:
            t=time.monotonic()
            first=inspect(rospy.wait_for_message(topic,cls,timeout=4),k)
            last=inspect(rospy.wait_for_message(topic,cls,timeout=4),k)
            if last["stamp"]<=first["stamp"] or last["frame"]!=first["frame"]:
                raise ValueError("unstable frame or clock")
            summary[k]=dict(last,elapsed_s=time.monotonic()-t)
        except (rospy.ROSException,ValueError) as err:
            summary[k]=dict(error=str(err))
    print(json.dumps(dict(read_only=True,calibrated_mounts=all(cfg[k] is not None for k in
                    ("body_from_imu_xyz_rpy","body_from_camera_xyz_rpy")),topics=summary),indent=2))
    return int(any("error" in r for r in summary.values()))
