"""Qualification-only flight with real onboard RGB-D and measured doorway traversal."""
import argparse
import math
import os
from pathlib import Path
from types import SimpleNamespace

import rospy
from gazebo_msgs.srv import GetWorldProperties

from room_policy import write_json
from room_trial import Search, ready
from two_room_world import geometry


def run(out):
    rospy.init_node("qualify_backpack_views", anonymous=True)
    if not rospy.get_param("/use_sim_time", False):
        raise RuntimeError("Gazebo simulation required")
    names = rospy.ServiceProxy("/gazebo/get_world_properties", GetWorldProperties)().model_names
    if not {"iris_depth_camera","partition_south","bag_desk","bag_floor"} <= set(names):
        raise RuntimeError("Qualification requires the staged two-room fixture")
    out.mkdir()
    g = geometry(int(os.environ["PHASE2_ROOM_SEED"]), os.environ["PHASE2_LAYOUT"] == "right")
    inspector = Search(SimpleNamespace(out=out,target="红色背包",mode="A",steps=0))
    start = inspector.pos()
    offset = (1.01-start[0], .98-start[1])
    def snapshot(label, yaw):
        f = out/label
        f.mkdir()
        inspector.live.out = f
        inspector.live.turn(yaw)
        view = inspector.live.capture_frame("view0")
        write_json(f/"views.json",dict(K=list(inspector.live.info.K),frames=[view]))
    def travel(name, world_xy):
        xy = [world_xy[i]-offset[i] for i in (0,1)]
        phase, reason = inspector.move(name, xy)
        inspector.log.setdefault("moves",[]).append(dict(name=name, requested=xy,
                                                        position=inspector.pos(), phase=phase, reason=reason))
        if phase != "DONE":
            raise RuntimeError(f"{name} did not reach the requested view: {reason}")
    try:
        ready(inspector.t)
        mission = inspector.t.new("qualification-takeoff",takeoff=True,waypoint=(*start[:2],1.6))
        result = inspector.t.wait_phase(mission,("DONE","FAILED"),65)
        if result["phase"] != "DONE":
            raise RuntimeError(str(result))
        first = out/"initial"
        first.mkdir()
        inspector.live.out = first
        inspector.live.turn(0)
        inspector.live.survey()
        snapshot("initial-after",0)
        door = (g["door_x"]+.40, g["door_y"])
        travel("qualification-door",door)
        snapshot("door",0)
        side = (4.25, 1+1.52*g["side"])
        travel("qualification-side",side)
        snapshot("side",math.atan2(g["red"][1]-side[1],g["red"][0]-side[0]))
        inspector.log["route_complete"] = True
    finally:
        inspector.finish()
        inspector.save()
    if not inspector.log.get("grounded"):
        raise RuntimeError("Independent ground check required")


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("out",type=Path)
    run(p.parse_args().out)
