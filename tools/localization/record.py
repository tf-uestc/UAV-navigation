"""Read-only observer. No controller or estimator imports the truth stream."""
from pathlib import Path
import json
import os
import signal
import subprocess
import sys
import time

import rospy
from gazebo_msgs.msg import ModelStates
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import CameraInfo, Imu, Image
from std_msgs.msg import String


def pose(p):
    return [p.position.x,p.position.y,p.position.z,p.orientation.x,p.orientation.y,
            p.orientation.z,p.orientation.w]


def record(dest):
    signal.signal(signal.SIGINT,signal.default_int_handler)
    rospy.init_node("localization_evidence")
    if not rospy.get_param("/use_sim_time",False):
        raise RuntimeError("simulation clock required")
    log=(dest/"samples.jsonl").open("w",buffering=1)
    def sample(label,stamp,values):
        log.write(json.dumps([label,stamp,rospy.get_time(),time.monotonic(),values])+"\n")

    last=[-1]
    def truth(msg):
        stamp=rospy.get_time()
        if stamp-last[0]<.018 or "iris_depth_camera" not in msg.name:
            return
        last[0]=stamp
        sample("truth",stamp,pose(msg.pose[msg.name.index("iris_depth_camera")]))

    def odom(msg,label):
        sample(label,msg.header.stamp.to_sec(),pose(msg.pose.pose))

    subs=[rospy.Subscriber("/gazebo/model_states",ModelStates,truth,queue_size=1)]
    for label,topic in [("estimate","/uav/localization/odom"),("px4","/mavros/local_position/odom")]:
        subs.append(rospy.Subscriber(topic,Odometry,odom,label,queue_size=10))
    subs.append(rospy.Subscriber("/uav/localization/status",String,
        lambda m: sample("health",rospy.get_time(),json.loads(m.data))))
    lidar=os.environ.get("UAV_LOCALIZATION")=="fast_livo"
    if lidar:
        subs.append(rospy.Subscriber("/aft_mapped_to_init",Odometry,odom,"scan"))
        subs.append(rospy.Subscriber("/mavros/vision_pose/pose",PoseStamped,
            lambda m: sample("external",m.header.stamp.to_sec(),pose(m.pose))))
        sys.path.append(str(Path(os.environ["LIVOX_WORKSPACE"])/"devel/lib/python3/dist-packages"))
        from livox_ros_driver2.msg import CustomMsg
        laser=rospy.wait_for_message("/uav/sim/mid360/lidar",CustomMsg,timeout=8)
        offsets=[p.offset_time for p in laser.points]
        if (laser.timebase!=laser.header.stamp.to_nsec() or len(offsets)<100 or
            offsets!=sorted(offsets) or not 0<offsets[-1]<100000000):
            raise ValueError("invalid Livox scan or timing")
        sample("beams",laser.header.stamp.to_sec(),[len(offsets),min(offsets),max(offsets)])
        for sensor in ["mid360"]+(["d435i"] if os.environ.get("UAV_CAMERA")=="d435i" else []):
            m=rospy.wait_for_message("/uav/sim/"+sensor+"/imu",Imu,timeout=5)
            sample(sensor,m.header.stamp.to_sec(),[m.header.frame_id, m.linear_acceleration.z])
    # OpenNI only updates camera_info while a depth image consumer is active.
    base="/iris_depth_camera/camera/"
    images={"depth": {}, "rgb": {}}
    def image(msg,name):
        images[name][msg.header.stamp.to_nsec()]=(msg.width,msg.height,msg.encoding,msg.header.frame_id)
    temp=[rospy.Subscriber(base+n+"/image_raw",Image,image,n,queue_size=2) for n in images]
    info=rospy.wait_for_message(base+"depth/camera_info",CameraInfo,timeout=8)
    end=time.monotonic()+6
    while not images["rgb"].keys() & images["depth"].keys() and time.monotonic()<end:
        time.sleep(.1)
    for sub in temp:
        sub.unregister()
    stamp=max(images["rgb"].keys() & images["depth"].keys())
    pair=[images[n][stamp] for n in ("rgb","depth")]
    if not all((a,b,f)==(info.width,info.height,info.header.frame_id) for a,b,_,f in pair):
        raise RuntimeError("RGB-D intrinsics mismatch")
    sample("synchronized",stamp/1e9,pair)
    sample("camera",info.header.stamp.to_sec(),[info.width,info.height,list(info.K)])
    (dest/"focal").write_text(str(info.K[0]))
    binaries=Path(os.environ["PX4_AUTOPILOT_DIR"])/"build/px4_sitl_default/bin"
    while not rospy.is_shutdown():
        if lidar:
            for topic in ("estimator_status_flags","vehicle_visual_odometry"):
                try:
                    data=subprocess.check_output([str(binaries/"px4-listener"),topic,"-n","1"],
                                                 timeout=2,text=True,stderr=subprocess.STDOUT)
                    sample(topic,rospy.get_time(),data)
                except (subprocess.SubprocessError,OSError) as err:
                    rospy.logwarn(str(err))
        time.sleep(4)


if __name__=="__main__":
    record(Path(sys.argv[1]))
