"""One Gazebo-only instruction, continuous exploration, target verification and landing."""
import argparse
import json
import math
import sys
import time
from pathlib import Path
from types import SimpleNamespace

import cv2
import rospy
from std_msgs.msg import String
from gazebo_msgs.srv import GetWorldProperties, GetModelState

from flight_trial import LiveSearch, Trial, decode
from frontiers import candidates
from room_policy import merge, observe, write_json


def ready(t):
    start=None
    last_stamp=None
    count=0
    deadline=time.monotonic()+45
    while time.monotonic()<deadline:
        v=t.odom.twist.twist.linear
        if t.landed.landed_state==1 and not t.state.armed and math.hypot(v.x,v.y,v.z)<.13:
            stamp=t.landed.header.stamp.to_sec()
            if stamp!=last_stamp:
                count+=1
                last_stamp=stamp
            if start is None:
                start=time.monotonic()
            if count>=3 and time.monotonic()-start>=3.2:
                return
        else:
            start=None
            count=0
        time.sleep(.05)
    raise RuntimeError("fresh stationary ground feedback unavailable")


class RoomCamera(LiveSearch):
    def turn(self,yaw):
        target=math.atan2(math.sin(yaw),math.cos(yaw))
        trial=self.trial
        def stable():
            f=trial.flight or {}
            return (f.get("owns_flight") and f.get("mode")=="HOLD" and f.get("stop_confirmed")
                    and time.monotonic()-f.get("status_at",0)<.65)
        def aligned():
            actual=decode(trial.odom.pose.pose)[1]
            return abs(math.atan2(math.sin(target-actual),math.cos(target-actual)))<math.radians(4)
        trial.wait(stable,25,"fresh stationary hold for observation")
        if aligned():
            return
        # A command sequence may be consumed when pose feedback isn't fresh
        # enough. An accepted TURN has its own stop_id; check it before waiting
        # for yaw or issuing a fresh request. Never reissue an accepted turn.
        for attempt in range(4):
            trial.wait(stable,18,"settled hold for camera turn")
            time.sleep(1.35)
            if not stable():
                continue
            f=trial.flight.copy()
            seq=f["seq"]+1
            session=f["flight_session_id"]
            trial.record("room_turn",dict(seq=seq,target=target,attempt=attempt))
            self.flight.publish(String(data=json.dumps(dict(command="TURN",yaw=target,seq=seq,
                                                             flight_session_id=session))))
            deadline=time.monotonic()+2.5
            while time.monotonic()<deadline:
                state=trial.flight
                if state["flight_session_id"]!=session or not state.get("owns_flight"):
                    raise RuntimeError("flight ownership changed during camera turn")
                if state.get("stop_id")==seq:
                    trial.wait(lambda:stable() and trial.flight.get("stop_id")==seq and aligned(),
                               28,"accepted camera turn settled")
                    return
                time.sleep(.06)
        raise RuntimeError("camera turn was never accepted by executor")


class Search:
    def __init__(self,args):
        self.args=args
        self.t=Trial(SimpleNamespace(mock=False,live=True,target=args.target,yaw=None))
        self.t.initial()
        self.live=RoomCamera(self.t,args.out)
        self.fence=rospy.get_param("/uav/segment_config/fence")
        self.log=dict(instruction=args.target,arm=args.mode,limit=args.steps,steps=[],stage="ground",found=False)
        self.memory=[]
        self.visited=[]
        self.history=[]
        self.excluded=[]
        self.started=time.monotonic()

    def save(self):
        self.log["elapsed_s"]=round(time.monotonic()-self.started,2)
        write_json(self.args.out/"flight.json",self.log)

    def pos(self):
        return decode(self.t.odom.pose.pose)[0]

    def move(self,name,xy):
        p=self.pos()
        if math.dist(p[:2],xy)<.22:
            return "DONE","already_at_site"
        self.live.turn(math.atan2(xy[1]-p[1],xy[0]-p[0]))
        time.sleep(.5)
        mission=self.t.new(name,waypoint=(xy[0],xy[1],1.6))
        result=self.t.wait_phase(mission,("DONE","FAILED"),120)
        return result["phase"],result.get("reason")

    def confirm(self,target,row):
        self.live.turn(target["yaw"])
        self.t.args.target=(self.args.target+" Return a tight box around the requested object itself. Use landmarks "
                            "for identity only. If the requested instance cannot be identified, return not found.")
        mission=self.t.new("room-ground")
        result=self.t.wait_phase(mission,("DONE","FAILED"),260)
        row.setdefault("confirmations",[]).append([mission,result["phase"],result.get("reason")])
        self.save()
        if result.get("reason")=="observation_too_close":
            obs=[d for _,kind,d in self.t.trace if kind=="detect_result" and d.get("mission_id")==mission
                 and d.get("status")=="SUCCEEDED" and d.get("point")]
            if obs:
                pos=self.pos()
                pt=obs[-1]["point"]
                ux,uy=pos[0]-pt[0],pos[1]-pt[1]
                mag=math.hypot(ux,uy)
                if .5<mag<2.4:
                    dist=min(1.,max(.4,2.9-mag))
                    waypoint=[pos[0]+ux*dist/mag,pos[1]+uy*dist/mag]
                    if all(self.fence[a+"_min"]<=n<=self.fence[a+"_max"] for a,n in zip(("x","y"),waypoint)):
                        row["backoff"]=[waypoint,self.move("room-backoff",waypoint)]
                        if row["backoff"][1][0]=="DONE":
                            self.live.turn(math.atan2(-uy,-ux))
                            mission=self.t.new("room-reobserve")
                            result=self.t.wait_phase(mission,("DONE","FAILED"),230)
                            row["confirmations"].append([mission,result["phase"],result.get("reason")])
        self.save()
        if result["phase"]!="DONE" or result.get("reason")!="observation_standoff_reached":
            return False
        observations=[d for _,kind,d in self.t.trace if kind=="detect_result" and d.get("mission_id")==mission
                      and d.get("status")=="SUCCEEDED" and d.get("point")]
        if not observations:
            raise RuntimeError("completed mission without fresh target localization")
        pos=self.pos()
        self.log.update(target_point=observations[-1]["point"],terminal_position=pos,
                        terminal_mission=mission,stage="hold")
        self.save()
        poses=[]
        until=time.monotonic()+4.
        while time.monotonic()<until:
            poses.append(self.pos()[:2])
            time.sleep(.1)
        self.log["hold_max_drift"]=max(math.dist(q,pos[:2]) for q in poses)
        return True

    def search(self):
        ready(self.t)
        p=self.pos()
        self.log["stage"]="takeoff"
        self.save()
        mission=self.t.new("room-takeoff",takeoff=True,waypoint=(p[0],p[1],1.6))
        take=self.t.wait_phase(mission,("DONE","FAILED"),65)
        self.log["takeoff"]=[take["phase"],take.get("reason")]
        if take["phase"]!="DONE":
            raise RuntimeError("takeoff: "+str(take.get("reason")))
        for index in range(self.args.steps):
            if time.monotonic()-self.started>self.args.seconds:
                self.log["outcome"]="time_budget_unconfirmed"
                return
            folder=self.args.out/("step-%02d"%index)
            folder.mkdir()
            row=dict(index=index,position=self.pos(),t=round(time.monotonic()-self.started,2))
            self.log["steps"].append(row)
            self.log["stage"]="observe"
            self.save()
            self.live.out=folder
            self.live.survey()
            self.visited.append(self.pos()[:2])
            options,canvas=candidates(folder,self.history,self.visited+self.excluded,self.fence)
            cv2.imwrite(str(folder/"map.png"),canvas)
            write_json(folder/"choices.json",options)
            self.log["stage"]="interpret"
            self.save()
            decision,target,landmarks=observe(folder,self.args.target,options,self.memory,self.args.mode)
            write_json(folder/"decision.json",dict(decision=decision,target=target,landmarks=landmarks))
            merge(self.memory,landmarks,index)
            write_json(folder/"memory.json",self.memory)
            row["target_observed"]=target is not None
            row["reason"]=decision.get("reason")
            self.history.append(folder)
            if target:
                self.log["stage"]="confirm"
                self.save()
                if self.confirm(target,row):
                    self.log.update(found=True,outcome="target_confirmed")
                    return
            if not options:
                self.log["outcome"]="no_reachable_unobserved_view"
                return
            option=next((c for c in options if c["id"]==decision.get("site")),None)
            if option is None:
                if not target:
                    raise RuntimeError("no accepted choice")
                option=options[0]
                row["fallback"]="visual_confirmation_failed_geometry_choice"
            row["choice"]=option
            self.log["stage"]="transit"
            self.save()
            row["transit"]=[]
            for xy in option["route"]:
                phase,reason=self.move("room-explore",xy)
                row["transit"].append([xy,phase,reason,self.pos()])
                self.save()
                if phase!="DONE":
                    self.excluded.append([option["x"],option["y"]])
                    break
        self.log["outcome"]="view_budget_unconfirmed"

    def finish(self):
        # Evaluator-only Gazebo query after the policy has terminated. Object
        # coordinates are evaluated from the fixture by a separate program.
        gt=rospy.ServiceProxy("/gazebo/get_model_state",GetModelState)("iris_depth_camera","world")
        if gt.success:
            self.log["end_world_xy"]=[gt.pose.position.x,gt.pose.position.y]
            self.log["end_map_xy"]=self.pos()[:2]
        self.t.stop_and_land()
        self.log["grounded"]=self.t.landed.landed_state==1 and not self.t.state.armed

    def run(self):
        try:
            self.search()
        except Exception as exc:
            self.log.update(failure=repr(exc),outcome="error")
        finally:
            try:
                self.finish()
            except Exception as exc:
                self.log["landing_error"]=repr(exc)
            self.save()
            with (self.args.out/"trace.jsonl").open("w") as f:
                for stamp,kind,data in self.t.trace:
                    if kind in {"mission","flight","flight_command","plan_result","detect_result","odom","room_turn","fcu","extended_state"}:
                        f.write(json.dumps([stamp,kind,data])+"\n")
        print(json.dumps({k:v for k,v in self.log.items() if k!="steps"}),flush=True)
        return self.log.get("grounded") and self.log.get("outcome") not in ("error",None)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("out",type=Path)
    p.add_argument("--mode",choices=("A","B"),required=True)
    p.add_argument("--target",required=True)
    p.add_argument("--steps",type=int,default=7)
    p.add_argument("--seconds",type=int,default=960)
    args=p.parse_args()
    args.out.mkdir()
    rospy.init_node("room_search_sitl",anonymous=True)
    if not rospy.get_param("/use_sim_time",False):
        raise RuntimeError("Gazebo SITL required")
    names=rospy.ServiceProxy("/gazebo/get_world_properties",GetWorldProperties)().model_names
    if not {"iris_depth_camera","landing_pad","room_west"}<=set(names):
        raise RuntimeError("expected Gazebo room fixture")
    raise SystemExit(0 if Search(args).run() else 1)
