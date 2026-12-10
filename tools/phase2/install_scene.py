"""Install the generated furniture into an otherwise fresh, disarmed Gazebo SITL trial."""
import argparse
import math
import time
import xml.etree.ElementTree as ET

import rospy
from gazebo_msgs.srv import DeleteModel, GetWorldProperties, SpawnModel, GetModelState
from std_srvs.srv import Empty
from geometry_msgs.msg import Pose
from mavros_msgs.msg import State, ExtendedState
from make_world import create


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument("--mirror",action="store_true")
    parser.add_argument("--held-out",action="store_true")
    parser.add_argument("--absent",action="store_true")
    parser.add_argument("--kind",choices=("single","dual","absent"))
    parser.add_argument("--seed",type=int,default=0)
    parser.add_argument("--scene",choices=("warehouse","adjacent_room_backpack","two_room_backpacks",
                                           "three_room_backpacks","same_room_backpacks","blind_corner_backpacks"))
    parser.add_argument("--condition",choices=("clear","partial","change","near","far","low","high"),default="clear")
    parser.add_argument("--replace",action="store_true")
    parser.add_argument("--reset-grounded",action="store_true")
    args=parser.parse_args()
    rospy.init_node("install_phase2_gazebo_fixture",anonymous=True)
    if not rospy.get_param("/use_sim_time",False):
        raise RuntimeError("Gazebo SITL required")
    names=set(rospy.ServiceProxy("/gazebo/get_world_properties",GetWorldProperties)().model_names)
    if not {"iris_depth_camera","landing_pad"}<=names:
        raise RuntimeError("Expected fresh project world")
    if rospy.wait_for_message("/mavros/state",State,timeout=10).armed or rospy.wait_for_message(
            "/mavros/extended_state",ExtendedState,timeout=10).landed_state!=1:
        raise RuntimeError("Fixture replacement requires grounded simulator")
    if args.reset_grounded:
        rospy.ServiceProxy("/gazebo/reset_world",Empty)()
        time.sleep(3.5)
        measured=rospy.ServiceProxy("/gazebo/get_model_state",GetModelState)("iris_depth_camera","world")
        if not measured.success or math.hypot(measured.pose.position.x-1.01,measured.pose.position.y-.98)>.35:
            raise RuntimeError("Grounded world reset did not restore the launch pad")
        print("Grounded simulator reset to launch pad; core processes retained")
        return
    remove=rospy.ServiceProxy("/gazebo/delete_model",DeleteModel)
    spawn=rospy.ServiceProxy("/gazebo/spawn_sdf_model",SpawnModel)
    removable={"red_tripod_A","blue_tripod_B"}
    if args.replace:
        from room_world import room_world
        for source in (create(),room_world("dual",0,False,False)):
            removable.update(m.get("name") for m in source.getroot().find("world").findall("model"))
        removable.difference_update({"landing_pad","ground_plane","iris_depth_camera"})
    elif not removable <= names:
        raise RuntimeError("Fresh baseline fixture required")
    for name in sorted(removable.intersection(names)):
        if not remove(name).success:
            raise RuntimeError("Failed removing old fixture")
    if args.scene=="two_room_backpacks":
        from two_room_world import world as two_rooms
        tree=two_rooms(args.seed,args.mirror,args.condition)
    elif args.scene=="three_room_backpacks":
        from three_room_world import world as three_rooms
        tree=three_rooms(args.seed,args.mirror,args.condition)
    elif args.scene=="same_room_backpacks":
        from same_room_world import world as same_rooms
        tree=same_rooms(args.seed,args.mirror,args.condition)
    elif args.scene=="blind_corner_backpacks":
        from blind_corner_world import world as blind_rooms
        tree=blind_rooms(args.seed,args.mirror,args.condition)
    elif args.scene=="adjacent_room_backpack":
        from room_world import dimensions,room_world
        from backpack_fixture import replace_rods
        tree=room_world("dual",args.seed,args.mirror,False)
        replace_rods(tree.getroot().find("world"),dimensions(args.seed),args.mirror)
    elif args.kind:
        from room_world import room_world
        tree=room_world(args.kind,args.seed,args.mirror,False)
    else:
        tree=create(args.mirror,args.absent,False,args.held_out)
    world=tree.getroot().find("world")
    for model in world.findall("model"):
        name=model.get("name")
        if name in ("ground_plane","landing_pad"):
            continue
        x,y,z=map(float,model.findtext("pose").split()[:3])
        model.find("pose").text="0 0 0 0 0 0"
        root=ET.Element("sdf",version="1.7")
        root.append(model)
        pose=Pose()
        pose.position.x,pose.position.y,pose.position.z=x,y,z
        pose.orientation.w=1.
        result=spawn(name,ET.tostring(root,encoding="unicode"),"",pose,"world")
        if not result.success:
            raise RuntimeError(result.status_message)
    print("Gazebo fixture installed",flush=True)


if __name__=="__main__":
    main()
