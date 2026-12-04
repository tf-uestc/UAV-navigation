"""Read-only Gazebo ground truth and detector call counter; never publishes to ROS."""
import argparse
import json
import signal
import threading
from pathlib import Path

import rospy
from gazebo_msgs.msg import ModelStates
from rosgraph_msgs.msg import Log
from room_policy import write_json


def main(out):
    rospy.init_node("room_trial_observer",anonymous=True,disable_signals=True)
    if not rospy.get_param("/use_sim_time",False):
        raise RuntimeError("simulation-only observer")
    stop=threading.Event()
    for sig in (signal.SIGTERM,signal.SIGINT):
        signal.signal(sig,lambda *_:stop.set())
    path=[]
    calls=[]
    def update(msg):
        now=rospy.Time.now().to_sec()
        if path and now-path[-1][0]<.18:
            return
        try:
            p=msg.pose[msg.name.index("iris_depth_camera")].position
        except ValueError:
            return
        path.append((now,p.x,p.y,p.z))
    def log(msg):
        if msg.msg.startswith("Querying DashScope ("):
            calls.append((msg.header.stamp.to_sec(),msg.name))
    rospy.Subscriber("/gazebo/model_states",ModelStates,update,queue_size=1)
    rospy.Subscriber("/rosout",Log,log,queue_size=128)
    if not rospy.wait_for_message("/gazebo/model_states",ModelStates,timeout=8):
        raise RuntimeError("Gazebo state unavailable")
    (out/"truth-ready").touch()
    while not stop.wait(.2) and not rospy.is_shutdown():
        pass
    write_json(out/"truth-trajectory.json",dict(rows=path,detector_calls=calls))


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("out",type=Path)
    main(p.parse_args().out)
