"""Hardware-free EGO smoke test with either a stationary archived frame or a synthetic wall."""
import json
import os
import sys
import time

import numpy as np
import rospy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import Image
from std_msgs.msg import String
from tf.transformations import quaternion_from_matrix, quaternion_matrix

from bridge import RAY_NORM, archive, ego_depth, optical_pose, planar


def pose(msg, coords, rotation):
    msg.position.x, msg.position.y, msg.position.z = coords
    mat = np.eye(4)
    mat[:3, :3] = rotation
    q = msg.orientation
    q.x, q.y, q.z, q.w = quaternion_from_matrix(mat)


def run(step):
    if not os.environ["ROS_MASTER_URI"].startswith("http://127.0.0.1:") or os.environ["UAV_ODOM_TOPIC"] != "/sandbox/odom":
        raise RuntimeError("private loopback ROS graph required")
    rospy.init_node("airsim_image_replay")
    ready, states, paths = {}, [], []
    rospy.Subscriber("/uav/planning/readiness", String, lambda m: ready.update(json.loads(m.data)))
    rospy.Subscriber("/uav/planning/result", String, lambda m: states.append(json.loads(m.data)))
    rospy.Subscriber("/uav/trajectory_preview", Path, paths.append)
    odom = rospy.Publisher("/sandbox/odom", Odometry, queue_size=2)
    depth = rospy.Publisher("/uav/planning/depth", Image, queue_size=2)
    optical = rospy.Publisher("/uav/planning/camera_pose", PoseStamped, queue_size=2)
    request = rospy.Publisher("/uav/planning/request", String, queue_size=1)
    live = step.startswith("live:")
    joint = live or step == "joint"
    recorded = not joint and step != "wall"
    if live:
        import airsim
        from sensor import Front
        sensor = Front(step[5:], airsim)
    latest, link = [], []
    if joint:
        from mavros_msgs.msg import State
        rospy.Subscriber("/mavros/local_position/odom", Odometry, latest.append, queue_size=2)
        rospy.Subscriber("/mavros/state", State, link.append, queue_size=2)
    if recorded:
        _, _, z = archive(step)
        static = ego_depth(z)
    start = time.monotonic()
    connected = sent = None
    frames = 0
    while time.monotonic() - start < 18 and not rospy.is_shutdown():
        if joint and (not latest or not link or not link[-1].connected):
            time.sleep(.04)
            continue
        if not all(p.get_num_connections() for p in (odom, depth, optical, request)):
            time.sleep(.04)
            continue
        now = time.monotonic()
        if connected is None:
            connected = now
            for k, v in dict(fx=128, fy=128, cx=127.5, cy=127.5, use_depth_filter=True,
                             depth_filter_mindist=.2, k_depth_scaling_factor=1000).items():
                assert rospy.get_param('/ego_planner_node/grid_map/' + k) == v, k
            assert rospy.get_param('/ego_planner_node/fsm/require_known_space') is True
        stamp = rospy.Time.now()
        # Synthetic case: earlier observations fill the blind interval ahead
        # of the 1 m offset camera. Never mix this map with a recorded run.
        x = 0. if recorded else min(0., -1.6 + (now-connected)*.8)
        body = [x, 0., 1.5]
        o = Odometry()
        o.header.stamp, o.header.frame_id, o.child_frame_id = stamp, "map", "base_link"
        pose(o.pose.pose, body, np.eye(3))
        rot = np.eye(3)
        if joint:
            if any(m.armed for m in link):
                raise RuntimeError("only disarmed simulation supported")
            if live:
                measured = sensor.sample()
                if measured is None:
                    time.sleep(.01)
                    continue
                if time.monotonic()-now > .15:
                    raise RuntimeError("image latency exceeds stationary test bound")
            o = latest[-1]
            if abs((stamp-o.header.stamp).to_sec())>.25 or o.header.frame_id!="map":
                time.sleep(.02)
                continue
            stamp = o.header.stamp
            t, q = o.pose.pose.position, o.pose.pose.orientation
            body = [t.x,t.y,t.z]
            vel = o.twist.twist.linear
            rate = o.twist.twist.angular
            if live and (np.linalg.norm([vel.x,vel.y,vel.z])>.15 or np.linalg.norm([rate.x,rate.y,rate.z])>.15):
                raise RuntimeError("moving vehicle requires timestamp synchronization")
            rot = quaternion_matrix([q.x,q.y,q.z,q.w])[:3,:3]
        camera, axes = optical_pose(body, rot)
        if live:
            mm = measured
        elif recorded:
            mm = static
        else:
            mm = ego_depth(planar((3. if joint else 4.-camera[0])*RAY_NORM))
        p = PoseStamped()
        p.header.stamp, p.header.frame_id = stamp, "map"
        pose(p.pose, camera, axes)
        img = Image(height=256, width=256, encoding="16UC1", step=512, data=mm.tobytes())
        img.header.stamp, img.header.frame_id = stamp, "camera_link_optical"
        odom.publish(o)
        optical.publish(p)
        depth.publish(img)
        frames += 1
        if ready.get("ready") and frames>=10 and now-connected > (1.5 if recorded or joint else 3.):
            if joint:
                if any(s.armed for s in link) or len(latest)<10:
                    raise RuntimeError("bad SITL telemetry")
                return dict(input="airsim_stationary" if live else "stationary_simulated_sensors", mavros_odom=len(latest),
                            ego_ready=True, frames=frames, armed=False, goal_sent=False)
            if recorded:
                return dict(input="repeated_front_frame", ready=True, frames=frames,
                            depth_pixels=int((mm>1).sum()), goal_sent=False)
            if sent is None:
                sent = now
                request.publish(String(data=json.dumps(dict(schema_version=1, mission_id="sim-wall",
                    goal_id=1, goal=[1.5, 0., 1.5], frame_id="map",
                    gateway_session_id=ready["gateway_session_id"]))))
        if paths and any(s["status"]=="OK" for s in states):
            xyz = np.array([[q.pose.position.x,q.pose.position.y,q.pose.position.z] for q in paths[0].poses])
            if (len(xyz)<2 or not np.isfinite(xyz).all() or np.linalg.norm(xyz[-1]-[1.5,0,1.5])>.15
                    or np.linalg.norm(xyz[0]-[0,0,1.5])>.15 or xyz[:,0].max()>=4.):
                raise RuntimeError("invalid trajectory preview")
            return dict(input="synthetic_wall", ready=True, frames=frames, samples=len(xyz),
                        end=xyz[-1].tolist(), planner="guarded EGO", executed=False)
        if sent and now-sent>5:
            break
        time.sleep(.04)
    raise RuntimeError((frames, ready.get("ready"), len(link), len(latest), [(s["status"],s.get("reason")) for s in states][-4:]))


if __name__=="__main__":
    print(json.dumps(run(sys.argv[1])))
