"""Synchronized ROS XYZ32 + pose pairs and acknowledgements from the EGO grid map."""
import threading

import numpy as np

from .geometry import NS, Reject, vector
from .lidar_profile import HEIGHT, MAX_POINTS
from .ros_bridge import quaternion

FRAME = "airsim_lidar"
TOPIC = "/airsim/lidar/"


def sensor_pose(scan, center, mount_z=HEIGHT):
    """Use the signed FLU mounting height, with measured body attitude."""
    axes = np.asarray(scan.attitude, dtype=float)
    if (axes.shape != (3, 3) or not np.isfinite(axes).all() or
            not np.allclose(axes.T @ axes, np.eye(3), atol=1e-6) or abs(np.linalg.det(axes)-1.) > 1e-6):
        raise Reject("lidar_attitude")
    origin = vector(scan.body) - vector(center) + mount_z*axes[:, 2]
    return origin, axes


class FusionReceipts:
    """An acknowledgement counts once and only for a scan published on this map."""
    def __init__(self):
        self.lock = threading.Condition()
        self.closed = False
        self.center, self.pending = None, {}
        self.since = self.last = self.latest = 0
        self.sent = self.fused = self.points = self.maps = self.current = 0

    def reset(self, center, since):
        with self.lock:
            if self.closed:
                raise RuntimeError("closed LiDAR session")
            self.center, self.since = center, since
            self.pending.clear()
            self.current = self.last = self.latest = 0
            self.maps += 1

    def record(self, center, stamp, count):
        with self.lock:
            if self.closed or center is not self.center or stamp <= max(self.since, self.latest):
                return False
            self.latest = stamp
            self.pending[stamp] = count
            self.sent += 1
            if len(self.pending) > 32:
                del self.pending[min(self.pending)]
            return True

    def accept(self, stamp, now):
        with self.lock:
            if stamp <= self.last or stamp not in self.pending or not 0 <= now-stamp < 600_000_000:
                return
            self.points += self.pending.pop(stamp)
            self.current += 1
            self.fused += 1
            self.last = stamp
            self.lock.notify_all()

    def seal(self):
        # The reader may have exited while a valid acknowledgement is in flight.
        # Close the counting window atomically for both the journal and the report.
        with self.lock:
            self.lock.wait_for(lambda: self.closed or self.last == self.latest, timeout=.2)
            self.closed = True
            self.pending.clear()
            self.lock.notify_all()

    def ready(self, now):
        with self.lock:
            return not self.closed and self.current >= 3 and 0 <= now-self.last < 550_000_000

    def summary(self):
        with self.lock:
            return dict(maps=self.maps, published=self.sent, fused=self.fused,
                        points_fused=self.points, current_map_fused=self.current)


class LidarBridge:
    def __init__(self, outdoor=False, height=None):
        import rospy
        import tf2_ros
        from geometry_msgs.msg import PoseStamped, TransformStamped
        from sensor_msgs.msg import PointCloud2, PointField
        from std_msgs.msg import Header

        self.outdoor = outdoor
        self.mount_z, self.limit = HEIGHT, MAX_POINTS
        if outdoor:
            from .outdoor import mount_z, MAX_SCAN
            self.mount_z, self.limit = mount_z(height), MAX_SCAN
        self.receipts = FusionReceipts()
        self.xyz = [PointField(name=key, offset=i*4, datatype=PointField.FLOAT32, count=1)
                    for i, key in enumerate("xyz")]
        self.cloud = rospy.Publisher(TOPIC+"points", PointCloud2, queue_size=2)
        self.pose = rospy.Publisher(TOPIC+"pose", PoseStamped, queue_size=2)
        self.ack = rospy.Subscriber(TOPIC+"fused", Header, self.fused, queue_size=4)
        self.tf = tf2_ros.StaticTransformBroadcaster()
        mount = TransformStamped(header=Header(stamp=rospy.Time.now(), frame_id="base_link"),
                                 child_frame_id=FRAME)
        mount.transform.translation.z = self.mount_z
        mount.transform.rotation.w = 1.
        self.tf.sendTransform(mount)

    def reset(self, center):
        import rospy
        self.receipts.reset(center, rospy.Time.now().to_nsec())

    def fused(self, msg):
        import rospy
        if msg.frame_id == "map":
            self.receipts.accept(msg.stamp.to_nsec(), rospy.Time.now().to_nsec())

    def ready(self):
        import rospy
        return self.receipts.ready(rospy.Time.now().to_nsec())

    def summary(self):
        return self.receipts.summary()

    def seal(self):
        self.receipts.seal()

    def publish(self, scan, center):
        import rospy
        from geometry_msgs.msg import PoseStamped
        from sensor_msgs.msg import PointCloud2
        from std_msgs.msg import Header

        if not 0 <= rospy.Time.now().to_nsec()-scan.stamp <= 250_000_000:
            raise Reject("lidar_expired")
        origin, axes = sensor_pose(scan, center, self.mount_z)
        xyz = scan.points
        if (xyz.ndim != 2 or xyz.shape[1] != 3 or not 8 <= len(xyz) <= self.limit
                or xyz.dtype != np.dtype("<f4") or not np.isfinite(xyz).all()):
            raise Reject("lidar_cloud_layout")
        stamp = rospy.Time(scan.stamp//NS, scan.stamp % NS)
        msg = PoseStamped(header=Header(stamp=stamp, frame_id="map"))
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = origin
        q = msg.pose.orientation
        q.x, q.y, q.z, q.w = quaternion(axes)
        cloud = PointCloud2(header=Header(stamp=stamp, frame_id=FRAME), height=1, width=len(xyz),
                            fields=self.xyz, is_bigendian=False, point_step=12, row_step=12*len(xyz),
                            data=xyz.tobytes(), is_dense=True)
        if not self.receipts.record(center, scan.stamp, len(xyz)):
            return False
        self.pose.publish(msg)
        self.cloud.publish(cloud)
        return True
