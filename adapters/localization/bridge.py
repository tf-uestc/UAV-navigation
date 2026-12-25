"""One-way Gazebo localization adapter. No simulator position subscriptions."""
import json
import os
import time
import threading

import numpy as np
import rospy
import tf2_ros
from tf.transformations import quaternion_from_matrix
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from geometry_msgs.msg import PoseStamped, TransformStamped
from mavros_msgs.msg import State, ExtendedState
from std_msgs.msg import String
from navigation_core.localization.health import Guard
from navigation_core.localization.transforms import Alignment, mounting, transform, quat_matrix

RAW = "/mavros/local_position/odom"
OUT = "/uav/localization/odom"


def vector(v):
    return np.array([v.x, v.y, v.z])


def pose(msg):
    p = msg.pose.pose
    q = p.orientation
    return transform(vector(p.position), quat_matrix((q.x,q.y,q.z,q.w)))


def assign(msg, v):
    msg.x, msg.y, msg.z = v


def require_sim():
    if not (rospy.get_param("/use_sim_time", False) and
            rospy.get_param("/mavros/fcu_url","") == "udp://:14540@127.0.0.1:14580"):
        raise RuntimeError("requires the local Gazebo PX4 endpoint")
    if rospy.get_param("/mavros/local_position/tf/send", True):
        raise RuntimeError("duplicate map to base_link authority")
    if rospy.wait_for_message("/mavros/state", State, timeout=5).armed or \
            rospy.wait_for_message("/mavros/extended_state", ExtendedState, timeout=5).landed_state != 1:
        raise RuntimeError("must initialize on the ground")


class Bridge:
    def __init__(self, source, rig, imu_topic):
        require_sim()
        self.source, self.rig = source, rig
        self.lock = threading.RLock()
        self.closing = False
        self.guard = Guard()
        self.tf = tf2_ros.TransformBroadcaster()
        self.pub = rospy.Publisher(OUT, Odometry, queue_size=5)
        self.status = rospy.Publisher("/uav/localization/status",String,queue_size=3,latch=True)
        self.start = time.monotonic()
        self.alignment = self.anchor = self.imu = None
        self.count = self.scans = 0
        self.last_seen = self.scan_stamp = self.last_pub = self.last_ev = 0
        self.subs = [rospy.Subscriber(RAW,Odometry,self.raw,queue_size=10)]
        if source == "fast_livo":
            rospy.on_shutdown(self.stop_publishing)
            self.ev = rospy.Publisher("/mavros/vision_pose/pose",PoseStamped,queue_size=3)
            self.subs.extend([
                rospy.Subscriber(imu_topic, Imu, self.inertial,queue_size=20),
                rospy.Subscriber("/aft_mapped_to_init",Odometry,self.scan,queue_size=5),
                rospy.Subscriber("/LIVO2/imu_propagate",Odometry,self.propagated,queue_size=10)])

    def stop_publishing(self):
        # Wait for the current propagation callback before ROS closes /tf.
        with self.lock:
            self.closing = True

    def raw(self, m):
        if (m.header.frame_id,m.child_frame_id)!=("map","base_link"):
            self.guard.fault="unexpected_mavros_frame"
            return
        if self.source == "mavros":
            self.submit(m)
        elif self.alignment is None:
            self.anchor = m

    def inertial(self,m):
        self.imu = m

    def scan(self,m):
        if (m.header.frame_id,m.child_frame_id)!=("camera_init","aft_mapped"):
            self.guard.fault="unexpected_mapping_frame"
            return
        self.scan_stamp = m.header.stamp.to_sec()
        self.scans += 1

    def propagated(self,m):
        stamp=m.header.stamp.to_sec()
        sample=self.imu
        if sample is None or self.scans < 6 or stamp-self.last_pub < .016 and stamp>=self.last_pub:
            return
        if abs(stamp-sample.header.stamp.to_sec())>.07 or abs(stamp-self.scan_stamp)>.35:
            return
        try:
            if m.header.frame_id!="world":
                raise ValueError("unexpected_propagation_frame")
            local=pose(m)
            if self.alignment is None:
                anchor=self.anchor
                if anchor is None or abs(stamp-anchor.header.stamp.to_sec())>.12:
                    return
                if np.linalg.norm(vector(anchor.twist.twist.linear)) > .10:
                    return
                self.alignment=Alignment(mounting(self.rig["body_imu"]), pose(anchor), local)
                print("ground alignment", self.alignment.map_from_local.tolist(),flush=True)
            body,v,w=self.alignment.convert(local, vector(m.twist.twist.linear),
                                            vector(sample.angular_velocity))
            out=Odometry()
            out.header.stamp=m.header.stamp
            out.header.frame_id="map"
            out.child_frame_id="base_link"
            assign(out.pose.pose.position,body[:3,3])
            q=out.pose.pose.orientation
            q.x,q.y,q.z,q.w=quaternion_from_matrix(body)
            assign(out.twist.twist.linear,v)
            assign(out.twist.twist.angular,w)
            self.submit(out)
        except ValueError as exc:
            self.guard.fault=str(exc)

    def submit(self,m):
        with self.lock:
            if self.closing:
                return
            t = m.header.stamp.to_sec()
            try:
                if not self.guard.accept(t,rospy.get_time(),pose(m),vector(m.twist.twist.linear),
                                         vector(m.twist.twist.angular)):
                    return
            except ValueError as exc:
                self.guard.fault=str(exc)
                return
            self.last_pub=t
            self.last_seen=time.monotonic()
            self.count+=1
            self.pub.publish(m)
            p=m.pose.pose
            tf=TransformStamped(header=m.header,child_frame_id=m.child_frame_id)
            assign(tf.transform.translation,vector(p.position))
            tf.transform.rotation=p.orientation
            self.tf.sendTransform(tf)
            if self.source=="fast_livo" and t-self.last_ev >= .019:
                self.ev.publish(PoseStamped(header=m.header,pose=p))
                self.last_ev=t

    def tick(self):
        with self.lock:
            if self.count and (time.monotonic()-self.last_seen>1.0 or rospy.get_time()-self.last_pub>.35):
                self.guard.fault=self.guard.fault or "stream_stalled"
            state=dict(source=self.source,valid=self.count>=20 and not self.guard.fault,
                       samples=self.count,scans=self.scans,stamp=self.last_pub,fault=self.guard.fault)
            if not self.closing:
                self.status.publish(String(data=json.dumps(state)))
            return state
