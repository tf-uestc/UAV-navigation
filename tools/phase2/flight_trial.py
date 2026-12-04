"""Run the warehouse search experiment with the existing Gazebo-only SITL acceptance stack."""
import argparse
import json
import math
import os
import sys
import time
from pathlib import Path
from types import SimpleNamespace

import cv2
import message_filters
import numpy as np
import rospy
import tf2_ros
from cv_bridge import CvBridge
from gazebo_msgs.srv import GetWorldProperties, GetModelState
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from tf.transformations import quaternion_matrix

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"deployment"))
from validate_segments import Trial, decode
from frontiers import candidates
from rank_views import INSTRUCTION, run


def wrap(theta):
    return math.atan2(math.sin(theta),math.cos(theta))


class LiveSearch:
    def __init__(self,trial,out):
        self.trial,self.out=trial,out
        self.flight=rospy.Publisher("/uav/flight/command",String,queue_size=3)
        self.tf=tf2_ros.Buffer(cache_time=rospy.Duration(30))
        self.listener=tf2_ros.TransformListener(self.tf)
        self.bridge=CvBridge()
        self.latest=None
        self.sub=[message_filters.Subscriber("/iris_depth_camera/camera/"+s,Image)
                  for s in ("rgb/image_raw","depth/image_raw")]
        self.sync=message_filters.TimeSynchronizer(self.sub,6)
        self.sync.registerCallback(self.update)
        self.info=rospy.wait_for_message("/iris_depth_camera/camera/depth/camera_info",CameraInfo,timeout=15)

    def update(self,rgb,depth):
        self.latest=(rgb,depth)

    def turn(self,yaw):
        t=self.trial
        t.wait(lambda:t.flight and t.flight.get("stop_confirmed") and t.flight.get("mode")=="HOLD",20,"hold before turn")
        delta=abs(wrap(yaw-decode(t.odom.pose.pose)[1]))
        if delta<math.radians(3):
            return
        time.sleep(1.1)
        seq=t.flight["seq"]+1
        self.flight.publish(String(data=json.dumps(dict(command="TURN",yaw=wrap(yaw),seq=seq,
                                                         flight_session_id=t.flight["flight_session_id"]))))
        t.wait(lambda:t.flight.get("stop_id")==seq and t.flight.get("stop_confirmed")
               and abs(wrap(yaw-decode(t.odom.pose.pose)[1]))<math.radians(7),24,"confirmed yaw")

    def capture_frame(self,name):
        minimum=rospy.Time.now().to_sec()+.15
        self.trial.wait(lambda:self.latest and self.latest[0].header.stamp.to_sec()>=minimum,5,"fresh camera frame")
        rgb,depth=self.latest
        transform=self.tf.lookup_transform("map",rgb.header.frame_id,rgb.header.stamp,rospy.Duration(2)).transform
        q=transform.rotation
        forward=quaternion_matrix((q.x,q.y,q.z,q.w))[:3,2]
        p=transform.translation
        pose=[p.x,p.y,p.z,math.atan2(forward[1],forward[0])]
        if not cv2.imwrite(str(self.out/(name+".jpg")),self.bridge.imgmsg_to_cv2(rgb,"bgr8")):
            raise IOError("frame write failed")
        np.savez_compressed(str(self.out/(name+".npz")),depth=self.bridge.imgmsg_to_cv2(depth,"32FC1"))
        return dict(id=name,pose=pose,stamp=rgb.header.stamp.to_sec())

    def survey(self):
        first=decode(self.trial.odom.pose.pose)[1]
        frames=[]
        for i in range(8):
            self.turn(first+math.radians(45*i))
            frames.append(self.capture_frame(f"view{i}"))
        (self.out/"views.json").write_text(json.dumps(dict(K=list(self.info.K),frames=frames),indent=2))
        from observation_event import first_panorama
        first_panorama(self.out,frames)


def main():
    ap=argparse.ArgumentParser()
    ap.add_argument("out",type=Path)
    ap.add_argument("--mode",choices=("eight","map","memory","memory-map","geometry"),default="map")
    ap.add_argument("--target",default=INSTRUCTION)
    args=ap.parse_args()
    args.out.mkdir(parents=True,exist_ok=False)
    rospy.init_node("phase2_sitl_search_trial",anonymous=True)
    if not rospy.get_param("/use_sim_time",False):
        raise RuntimeError("simulation required")
    world=rospy.ServiceProxy("/gazebo/get_world_properties",GetWorldProperties)()
    if not {"iris_depth_camera","divider","shelf","table"}<=set(world.model_names):
        raise RuntimeError("warehouse Gazebo simulation required")
    trial=Trial(SimpleNamespace(mock=False,live=True,target=args.target,yaw=None))
    trial.initial()
    live=LiveSearch(trial,args.out)
    summary=dict(target=args.target,mode=args.mode,passed=False)
    def flush():
        (args.out/"flight.json").write_text(json.dumps(summary,indent=2))
    try:
        # The executor requires two fresh ground reports after the last motion.
        # Initial ROS readiness alone can precede the second report.
        stable_since=None
        last_ground=0.
        consecutive=0
        deadline=time.monotonic()+45.
        while time.monotonic()<deadline:
            v=trial.odom.twist.twist.linear
            if math.hypot(v.x,v.y,v.z)<.13 and trial.landed.landed_state==1 and not trial.state.armed:
                if stable_since is None:
                    stable_since=time.monotonic()
                stamp=trial.landed.header.stamp.to_sec()
                if stamp>last_ground:
                    last_ground=stamp
                    consecutive+=1
                if consecutive>=3 and time.monotonic()-stable_since>=3.2:
                    break
            else:
                stable_since=None
                consecutive=0
            time.sleep(.05)
        else:
            raise TimeoutError("fresh stationary ground reports did not arrive")
        p,_=decode(trial.odom.pose.pose)
        take=trial.new("phase2-takeoff",takeoff=True,waypoint=(p[0],p[1],1.6))
        phase=trial.wait_phase(take,("DONE","FAILED"),65)
        if phase["phase"]!="DONE":
            raise RuntimeError("takeoff: "+str(phase.get("reason")))
        live.survey()
        options,canvas=candidates(args.out)
        if len(options)<2:
            raise RuntimeError("insufficient distinct reachable candidates")
        (args.out/"choices.json").write_text(json.dumps(options,indent=2))
        cv2.imwrite(str(args.out/"map.png"),canvas)
        if args.mode=="geometry":
            pick=options[0]
        else:
            if args.mode.startswith("memory") or args.mode=="map":
                from landmarks import extract
                extract(args.out,args.target)
            record=run(args.out,args.mode,args.out/"live-rank.json",args.target,19)
            if "parsed" not in record:
                raise RuntimeError("rank failed: "+str(record.get("failure")))
            pick=next(o for o in options if o["id"]==record["parsed"]["site"])
        summary["picked"]=pick
        flush()
        # Turn toward the selected route so the existing EGO depth map can refresh.
        here,_=decode(trial.odom.pose.pose)
        live.turn(math.atan2(pick["y"]-here[1],pick["x"]-here[0]))
        move=trial.new("phase2-observe",waypoint=(pick["x"],pick["y"],1.6))
        phase=trial.wait_phase(move,("DONE","FAILED"),145)
        summary["move"]=[phase["phase"],phase.get("reason")]
        if phase["phase"]!="DONE":
            raise RuntimeError("observation move: "+str(phase.get("reason")))
        live.turn(pick["yaw"])
        # Preserve relation words as context, but restrict the returned geometry to the referent.
        trial.args.target=(args.target+" Box only the requested object itself. Use the landmark only to choose between instances. "
                           "Exclude landmark surfaces, wall and shadows. Return not found if identity is uncertain.")
        summary["grounding_instruction"]=trial.args.target
        # Verify the selected object independently at the reached viewpoint.
        from room_reference import check
        association=args.out/"instance-check"
        association.mkdir()
        live.out=association
        live.survey()
        _, local_map=candidates(association)
        cv2.imwrite(str(association/"map.png"),local_map)
        views=json.loads((association/"views.json").read_text())
        if os.environ.get("PHASE2_POLICY"):
            from visual_policy import ObservationPolicy
            sensor_marks=args.out/"landmarks.json"
            marks=json.loads(sensor_marks.read_text()) if sensor_marks.exists() else []
            subject=ObservationPolicy(os.environ["PHASE2_POLICY"],live).verify(
                association,views,args.target,exact_relation=True,landmarks=marks)
        else:
            subject=check(association,views,args.target,exact_relation=True)
        if subject is None:
            raise RuntimeError("requested instance not confirmed at observation site")
        live.turn(subject["yaw"])
        mission=trial.new("phase2-find")
        phase=trial.wait_phase(mission,("DONE","FAILED"),280)
        if phase.get("reason")=="observation_too_close":
            # The ray hits the front surface, so even a well-chosen observation
            # site can fall inside the stopping radius. Preserve the original
            # failure, back off using measured coordinates and re-observe.
            recent=[d for _,lab,d in trial.trace if lab=="detect_result"
                    and d.get("mission_id")==mission and d.get("status")=="SUCCEEDED"]
            if recent:
                pos,_=decode(trial.odom.pose.pose)
                point=recent[-1]["point"]
                dx,dy=pos[0]-point[0],pos[1]-point[1]
                norm=math.hypot(dx,dy)
                if .5<norm<2.4:
                    retreat=min(1.0,max(.4,2.9-norm))
                    heading=math.atan2(-dy,-dx)
                    newpos=(pos[0]+dx*retreat/norm,pos[1]+dy*retreat/norm,1.6)
                    summary["first_visual"]=[mission,phase["phase"],phase.get("reason")]
                    summary["backoff"]={"measured_range":norm,"distance":retreat,"waypoint":newpos}
                    flush()
                    move=trial.new("phase2-backoff",waypoint=newpos)
                    moved=trial.wait_phase(move,("DONE","FAILED"),90)
                    if moved["phase"]!="DONE":
                        raise RuntimeError("backoff: "+str(moved.get("reason")))
                    live.turn(heading)
                    mission=trial.new("phase2-reobserve")
                    phase=trial.wait_phase(mission,("DONE","FAILED"),200)
        if phase["phase"]=="DONE":
            estimate=next((d["point"] for _,lab,d in reversed(trial.trace) if lab=="detect_result"
                           and d.get("mission_id")==mission and d.get("status")=="SUCCEEDED" and d.get("point")),None)
            if estimate is None or math.dist(estimate[:2],(subject["x"],subject["y"]))>.65:
                raise RuntimeError("terminal object differs from verified instance")
        summary["visual"]=[phase["phase"],phase.get("reason")]
        # Evaluation data are read only after the navigation policy terminates.
        truth=rospy.ServiceProxy("/gazebo/get_model_state",GetModelState)
        def point(model):
            r=truth(model,"world")
            if not r.success:
                raise RuntimeError("missing evaluation object")
            return (r.pose.position.x,r.pose.position.y)
        iris=point("iris_depth_camera")
        shelf,table=point("carton_shelf"),point("carton_table")
        dist=math.dist(iris,shelf)
        summary.update(final_xy=iris,target_distance=dist,decoy_distance=math.dist(iris,table))
        # Compare reported target in map coordinates to both Gazebo poses, using
        # local odometry/current Gazebo translation only for this truth check.
        obs=[d for _,lab,d in trial.trace if lab=="detect_result" and d.get("mission_id")==mission
             and d.get("status")=="SUCCEEDED" and d.get("point") is not None]
        if obs:
            pt=obs[-1]["point"]
            actual,_=decode(trial.odom.pose.pose)
            estimated=(iris[0]+pt[0]-actual[0],iris[1]+pt[1]-actual[1])
            summary.update(estimate_xy=estimated,object_error=math.dist(estimated,shelf),
                           decoy_error=math.dist(estimated,table))
        summary["found"]=phase["phase"]=="DONE" and summary.get("object_error",99)<.85 and abs(dist-2.4)<.85
    except Exception as exc:
        summary["failure"]=str(exc)
    finally:
        try:
            trial.stop_and_land()
            summary["grounded"]=bool(trial.landed and trial.landed.landed_state==1 and not trial.state.armed)
        except Exception as exc:
            summary["landing_failure"]=str(exc)
        summary["passed"]=bool(summary.get("found") and summary.get("grounded"))
        flush()
        with (args.out/"trace.jsonl").open("w") as f:
            for t,k,v in trial.trace:
                if k in ("mission","flight","flight_command","plan_result","detect_result","extended_state","fcu"):
                    f.write(json.dumps([t,k,v])+"\n")
    print(json.dumps(summary),flush=True)
    return 0 if summary["passed"] else 1


if __name__=="__main__":
    sys.exit(main())
