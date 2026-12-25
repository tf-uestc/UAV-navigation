"""Sample already-running local Gazebo subscriptions and rates for five wall seconds.
Run with the ROS1 and livox_ros_driver2 message paths configured. No actuator calls.
"""
import json, time
import rospy
import rosgraph
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, CameraInfo
from livox_ros_driver2.msg import CustomMsg
from collections import defaultdict
rospy.init_node('localization_graph_audit',anonymous=True,disable_rosout=True)
assert rospy.get_param('/use_sim_time',False)
assert rospy.get_param('/mavros/fcu_url','')=='udp://:14540@127.0.0.1:14580'
topics={
 '/uav/sim/mid360/imu':Imu,'/uav/sim/d435i/imu':Imu,
 '/uav/sim/mid360/lidar':CustomMsg,
 '/uav/localization/odom':Odometry,'/aft_mapped_to_init':Odometry,
 '/iris_depth_camera/camera/depth/camera_info':CameraInfo}
st=defaultdict(list)
beams=[]
def sample(m,k):
 st[k].append(m.header.stamp.to_sec())
 if k.endswith('lidar'):
  beams.append([m.point_num,m.points[-1].offset_time])
subs=[rospy.Subscriber(k,t,sample,k,queue_size=100) for k,t in topics.items()]
time.sleep(5)
pubs,subslist,_=rosgraph.Master(rospy.get_name()).getSystemState()
def keep(items):
 return {k:[node for node in v if node!=rospy.get_name()] for k,v in items
          if k in topics or k in ['/mavros/local_position/odom','/mavros/vision_pose/pose','/tf','/tf_static','/uav/planning/camera_pose','/uav/planning/depth','/LIVO2/imu_propagate']}
def reduce_ts(ts):
 return dict(n=len(ts),hz=round((len(ts)-1)/(ts[-1]-ts[0]),3),max_gap_ms=round(max(b-a for a,b in zip(ts,ts[1:]))*1000,3),monotone=all(a<b for a,b in zip(ts,ts[1:])))
r=dict(publishers=keep(pubs),subscribers=keep(subslist),stamps={k:reduce_ts(ts) for k,ts in st.items() if len(ts)>1},
       beams=beams,mavros_tf=rospy.get_param('/mavros/local_position/tf/send'))
print(json.dumps(r,indent=2))
