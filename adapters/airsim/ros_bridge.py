"""Same-host simulation bridge. No estimator truth input, FCU command or hardware URL."""
from dataclasses import dataclass
import math
import threading
import time

import numpy as np

from .geometry import History, K, NS, Reject, cloud, depth_packet, matrix, optical


@dataclass
class Packet:
    stamp: int
    body: np.ndarray
    attitude: np.ndarray
    ranges: np.ndarray
    bgr: np.ndarray = None
    camera: int = 0


def components(pose):
    p, q = pose.position, pose.orientation
    return [p.x, p.y, p.z], [q.x, q.y, q.z, q.w]


def quaternion(r):
    from tf.transformations import quaternion_from_matrix
    m = np.eye(4)
    m[:3, :3] = r
    return quaternion_from_matrix(m)


def camera_info(stamp, frame, scale):
    from sensor_msgs.msg import CameraInfo
    from std_msgs.msg import Header
    w = 256*scale
    f, c = K[0]*scale, (w-1)/2
    return CameraInfo(header=Header(stamp=stamp, frame_id=frame), height=w, width=w,
                      distortion_model="plumb_bob", D=[0.]*5, K=[f, 0, c, 0, f, c, 0, 0, 1],
                      R=np.eye(3).ravel().tolist(), P=[f, 0, c, 0, 0, f, c, 0, 0, 0, 1, 0])


class Telemetry:
    def __init__(self,*,sim_clock=False,journal=None):
        import rospy
        from nav_msgs.msg import Odometry
        from mavros_msgs.msg import State
        self.history, self.latest, self.link = History(), None, None
        self.sim_clock=sim_clock
        self.motion_sample=None
        self.waited=self.dropped=0
        self.subs=[]
        self.planning_relay=None
        self.closed=False
        self.sample_lock=threading.Lock()
        if self.sim_clock:
            from mavros_msgs.msg import Mavlink
            from .clock_bridge import BootSamples
            if journal is None or rospy.get_param("/mavros/time/timesync_mode")!="PASSTHROUGH":
                raise RuntimeError("native millisecond headers required")
            self.sync=BootSamples(rospy.get_param("/mavros/target_system_id"),journal)
            self.subs.append(rospy.Subscriber("/mavlink/from",Mavlink,self.sync.raw,queue_size=256,
                                              tcp_nodelay=True))
        self.subs.extend([rospy.Subscriber("/mavros/local_position/odom", Odometry, self.update,
                                           queue_size=32,tcp_nodelay=self.sim_clock),
                          rospy.Subscriber("/mavros/state", State, self.state, queue_size=3)])

    def state(self, msg):
        self.link = time.monotonic(), msg

    def stop_outdoor(self):
        if not self.sim_clock:
            return
        with self.sample_lock:
            self.closed=True
            self.planning_relay=None
        for sub in self.subs:
            sub.unregister()

    def update(self, msg):
        if getattr(self,"sim_clock",False):
            with self.sample_lock:
                if not self.closed:
                    self._update(msg)
        else:
            self._update(msg)

    def _update(self,msg):
        if msg.header.frame_id != "map" or msg.child_frame_id != "base_link":
            return
        if getattr(self,"sim_clock",False):
            import rospy
            # The FCU bridge and this node receive the same /clock over separate
            # TCP streams. Do not insert a sample before its timestamp arrives.
            import copy
            original=msg.header.stamp.to_nsec()
            receipt=self.sync.qualify(original,rospy.Time.now().to_nsec(),components(msg.pose.pose)[0])
            if receipt is None:
                self.dropped+=1
                return
            stamp=receipt["stamp_ns"]
            msg=copy.copy(msg)
            msg.header=copy.copy(msg.header)
            msg.header.stamp=rospy.Time(stamp//10**9,stamp%10**9)
            # Preserve 15 ms of simulated time between observation and
            # delivery. The C++ /clock listener and our receiver progress on
            # separate ROS streams. A callback can otherwise overtake /clock.
            # Both ends keep the original 250 ms maximum age check.
            release_ns=stamp+15_000_000
            if release_ns>rospy.Time.now().to_nsec():
                self.waited+=1
                # The simulator can advance in bursts even while its wall-time
                # watchdog is healthy. Waiting never refreshes either raw time.
                deadline=time.monotonic()+.16
                while release_ns>rospy.Time.now().to_nsec():
                    if time.monotonic()>=deadline:
                        self.dropped+=1
                        self.sync.reject("clock barrier timed out",original,rospy.Time.now().to_nsec())
                        return
                    time.sleep(.001)
            observed=rospy.Time.now().to_nsec()
            if (not 15_000_000<=observed-stamp<=250_000_000 or
                    time.monotonic_ns()-receipt["source_ns"]>=250_000_000):
                self.dropped+=1
                self.sync.reject("expired after lookup",original,observed)
                return
            if self.planning_relay is not None:
                self.planning_relay(msg)
        p, q = components(msg.pose.pose)
        try:
            if self.history.push(msg.header.stamp.to_nsec(), p, q):
                self.latest = time.monotonic(), msg.header.stamp.to_nsec(), np.array(p), matrix(q)
                if getattr(self,"sim_clock",False):
                    self.sync.accepted(receipt,observed)
                    v=msg.twist.twist.linear
                    self.record_motion(msg.header.stamp.to_nsec(),matrix(q)@np.array([v.x,v.y,v.z]))
        except Reject:
            self.latest = None
            self.motion_sample=None

    def record_motion(self,stamp,velocity):
        # Evaluate every accepted odometry sample, independent of the poll rate.
        old=self.motion_sample
        since=None
        if np.isfinite(velocity).all() and np.linalg.norm(velocity)<.065:
            since=stamp
            if old is not None and old[2] is not None and 0<stamp-old[0]<=160_000_000:
                since=old[2]
        self.motion_sample=(stamp,velocity,since)

    def current(self):
        return self.stamped()[1:]

    def velocity(self,*,interval=False):
        import rospy
        data=self.motion_sample
        if (data is None or not 0<=rospy.Time.now().to_nsec()-data[0]<=250_000_000
                or not np.isfinite(data[1]).all()):
            raise Reject("no recent measured velocity")
        return data if interval else data[:2]

    def stamped(self):
        import rospy
        if getattr(self,"sim_clock",False) and self.sync.error:
            raise Reject(self.sync.error)
        link, data = self.link, self.latest
        now = time.monotonic()
        if not link or not link[1].connected or now-link[0] > 2.5 or not data or now-data[0] > .25:
            raise Reject("telemetry disconnected or stale")
        if abs(rospy.Time.now().to_nsec()-data[1]) > .25*NS:
            raise Reject("clock mismatch")
        return data[1:]


class Bridge:
    def __init__(self, replay=False, offset=1., native=False):
        import rospy
        import tf2_ros
        from geometry_msgs.msg import PoseStamped
        from nav_msgs.msg import Odometry
        from sensor_msgs.msg import CameraInfo, Image, PointCloud2
        def pub(topic, kind):
            return rospy.Publisher(topic, kind, queue_size=2)
        self.replay = replay
        self.native = native and not replay
        self.offset = offset
        self.last = 0
        self.tf = tf2_ros.TransformBroadcaster()
        self.pose = pub("/uav/planning/camera_pose", PoseStamped)
        self.depth = pub("/uav/planning/depth", Image)
        self.info = pub("/airsim/front/depth/camera_info", CameraInfo)
        self.rgb_info = pub("/airsim/front/rgb/camera_info", CameraInfo)
        self.rgb = pub("/airsim/front/rgb/image_raw", Image)
        self.points = pub("/airsim/front/points", PointCloud2)
        if replay:
            self.odom = pub("/sandbox/odom", Odometry)

    def publish(self, data):
        import rospy
        from geometry_msgs.msg import PoseStamped, TransformStamped
        from nav_msgs.msg import Odometry
        from sensor_msgs.msg import Image
        from std_msgs.msg import Header
        from sensor_msgs.point_cloud2 import create_cloud_xyz32
        age = rospy.Time.now().to_nsec()-data.stamp
        if data.camera != 0 or data.stamp <= self.last or not -5_000_000 <= age <= 250_000_000:
            raise Reject("expected a fresh front frame")
        z, mm = depth_packet(data.ranges, native=self.native)
        if data.bgr is not None and (data.bgr.shape != (512, 512, 3) or data.bgr.dtype != np.uint8):
            raise Reject("incorrect scene image")
        p, r = data.body, data.attitude
        if not np.allclose(r.T @ r, np.eye(3), atol=1e-6) or not math.isclose(np.linalg.det(r), 1., abs_tol=1e-6):
            raise Reject("invalid attitude")
        camera, axes = optical(p, r, 0)
        camera += (self.offset-1.)*r[:, 0]
        t = rospy.Time(data.stamp//NS, data.stamp % NS)
        base, frame = "base_link", "airsim_front_optical"
        header = Header(stamp=t, frame_id=frame)

        def pose(xyz, mat):
            m = PoseStamped(header=Header(stamp=t, frame_id="map"))
            m.pose.position.x, m.pose.position.y, m.pose.position.z = xyz
            q = m.pose.orientation
            q.x, q.y, q.z, q.w = quaternion(mat)
            return m

        def transform(parent, child, pos, rot):
            tf = TransformStamped(header=Header(stamp=t, frame_id=parent), child_frame_id=child)
            v = tf.transform.translation
            v.x, v.y, v.z = pos
            q = tf.transform.rotation
            q.x, q.y, q.z, q.w = quaternion(rot)
            return tf

        if self.replay:
            odom = Odometry(header=Header(stamp=t, frame_id="map"), child_frame_id=base)
            odom.pose.pose = pose(p, r).pose
            self.odom.publish(odom)
        self.tf.sendTransform([transform("map", base, p, r),
                               transform(base, frame, [self.offset, 0., 0.], optical(np.zeros(3), np.eye(3), 0)[1])])
        self.pose.publish(pose(camera, axes))
        self.depth.publish(Image(header=header, height=256, width=256, encoding="16UC1",
                                 step=512, data=mm.tobytes()))
        self.info.publish(camera_info(t, frame, 1))
        if data.bgr is not None:
            self.rgb.publish(Image(header=header, height=512, width=512, encoding="bgr8",
                                   step=1536, data=data.bgr.tobytes()))
            self.rgb_info.publish(camera_info(t, frame, 2))
        if self.points.get_num_connections():
            self.points.publish(create_cloud_xyz32(header, cloud(z, 4).tolist()))
        self.last = data.stamp
        return int((mm > 1).sum())
