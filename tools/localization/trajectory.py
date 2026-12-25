"""T1..T7 localization qualification, only through the guarded SITL executor."""
import json
import math
import os
from pathlib import Path
import sys
from types import SimpleNamespace
import time

import rospy
from gazebo_msgs.srv import GetWorldProperties
sys.path.insert(0,str(Path(__file__).resolve().parents[2]))
from adapters.gazebo.sensors import Trial, LiveSearch, decode


def main(dest, check):
    if check not in ("sequence", "landing", "landing-pad"):
        raise ValueError("explicit localization test required")
    landing = check in ("landing","landing-pad")
    if os.environ.get("UAV_LOCALIZATION") != "fast_livo" or os.environ.get("UAV_IMU") != "internal":
        raise RuntimeError("requires simulated FAST-LIVO2 with internal IMU")
    if (os.environ.get("PHASE2_SCENE") not in ("warehouse","two_room_backpacks")
                    or (not landing and os.environ["PHASE2_SCENE"] != "two_room_backpacks")
                    or os.environ.get("PHASE2_LAYOUT")!="left"
                    or os.environ.get("PHASE2_CONDITION")!="clear"
                    or os.environ.get("PHASE2_ROOM_SEED")!="241"):
        raise RuntimeError("invalid scene or layout for localization test")
    dest.mkdir()
    rospy.init_node("localization_qualification")
    if not (rospy.get_param("/use_sim_time",False) and
            rospy.get_param("/mavros/fcu_url","")=="udp://:14540@127.0.0.1:14580" and
            "iris_depth_camera" in rospy.ServiceProxy("/gazebo/get_world_properties",GetWorldProperties)().model_names):
        raise RuntimeError("local Gazebo SITL only")
    t=Trial(SimpleNamespace(mock=False,live=True,target="test",yaw=None))
    t.initial()
    live=LiveSearch(t,dest)
    log=dict(events=[],passed=False,localization_test=check)
    if landing:
        from sensor_msgs.msg import Imu
        # Independent, unfiltered body-up reference from the simulated inverted
        # lidar IMU. Neither the observer nor the score feeds the estimator.
        from navigation_core.localization.transforms import mounting
        rig=json.loads((dest.parent/"rig.json").read_text())
        if rig["imu"] != "internal":
            raise RuntimeError("landing check requires the internal simulated IMU")
        up=mounting(rig["body_imu"])[2,:3]
        accel=[]
        def sample(m):
            v=m.linear_acceleration
            accel.append([m.header.stamp.to_sec(),float(up @ [v.x,v.y,v.z])])
        sub=rospy.Subscriber("/uav/sim/mid360/imu", Imu, sample, queue_size=100)
    def mark(label):
        log["events"].append([label,rospy.get_time(),decode(t.odom.pose.pose)])
        print(log["events"][-1],flush=True)
        (dest/"flight.json").write_text(json.dumps(log,indent=2))

    def move(x,y,up=False):
        mission=t.new("loc",takeoff=up,waypoint=(x,y,1.6))
        done=t.wait_phase(mission,("DONE","FAILED"),95)
        if done["phase"]!="DONE":
            raise RuntimeError("waypoint: "+str(done.get("reason")))
        time.sleep(1)

    try:
        mark("T1-still")
        rospy.sleep(6.)
        mark("T2-up")
        origin,yaw=decode(t.odom.pose.pose)
        x,y=origin[:2]
        move(x,y,True)
        mark("advance" if landing else "T3-out-back")
        if landing:
            # Compare the raised pad with two sites beyond it.
            if check=="landing-pad":
                move(x+1.1,y)
            elif os.environ.get("PHASE2_SCENE")=="warehouse":
                live.turn(math.radians(52.3))
                move(1.778,2.161)
                live.turn(0)
            else:
                live.turn(0)
                move(x+3.1,y+.15)
            rospy.sleep(2.)
            mark("T2-land")
            log["passed"]=True
            return 0
        move(x+1.1,y)
        # The depth map only certifies observed free space. Look behind
        # before attempting a return through the camera's former blind spot.
        live.turn(math.pi)
        rospy.sleep(1.)
        move(x,y)
        mark("T4-yaw")
        yaw=decode(t.odom.pose.pose)[1]
        for i in range(1,5):
            live.turn(yaw+i*math.pi/2)
        mark("T5-square")
        for dx,dy in [(0,.75),(.8,.75),(.8,0),(0,0)]:
            live.turn(math.atan2(y+dy-decode(t.odom.pose.pose)[0][1],x+dx-decode(t.odom.pose.pose)[0][0]))
            move(x+dx,y+dy)
        mark("T6-door")
        live.turn(0)
        move(x+3.1,y+.15)
        mark("T7-eight")
        live.survey()
        mark("T2-land")
        log["passed"]=True
    except Exception as exc:
        log["failure"]=repr(exc)
    finally:
        t.stop_and_land()
        log["grounded"]=not t.state.armed and t.landed.landed_state==1
        mark("end")
        if landing:
            sub.unregister()
            (dest/"impact.json").write_text(json.dumps(accel))
            if not log["grounded"]:
                raise RuntimeError("landing not confirmed")
    return 0 if log["grounded"] and log["passed"] else 1


if __name__=="__main__":
    raise SystemExit(main(Path(sys.argv[1]), sys.argv[2]))
