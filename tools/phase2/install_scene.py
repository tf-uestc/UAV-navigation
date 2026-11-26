"""Install the generated furniture into an otherwise fresh, disarmed Gazebo SITL trial."""
import argparse
import xml.etree.ElementTree as ET

import rospy
from gazebo_msgs.srv import DeleteModel, GetWorldProperties, SpawnModel
from geometry_msgs.msg import Pose
from mavros_msgs.msg import State, ExtendedState
from make_world import create


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument("--mirror",action="store_true")
    parser.add_argument("--held-out",action="store_true")
    parser.add_argument("--absent",action="store_true")
    args=parser.parse_args()
    rospy.init_node("install_phase2_gazebo_fixture",anonymous=True)
    if not rospy.get_param("/use_sim_time",False):
        raise RuntimeError("Gazebo SITL required")
    names=set(rospy.ServiceProxy("/gazebo/get_world_properties",GetWorldProperties)().model_names)
    if not {"iris_depth_camera","landing_pad","red_tripod_A","blue_tripod_B"}<=names:
        raise RuntimeError("Expected fresh project world")
    if rospy.wait_for_message("/mavros/state",State,timeout=10).armed or rospy.wait_for_message(
            "/mavros/extended_state",ExtendedState,timeout=10).landed_state!=1:
        raise RuntimeError("Fixture replacement requires grounded simulator")
    remove=rospy.ServiceProxy("/gazebo/delete_model",DeleteModel)
    spawn=rospy.ServiceProxy("/gazebo/spawn_sdf_model",SpawnModel)
    for name in ("red_tripod_A","blue_tripod_B"):
        if not remove(name).success:
            raise RuntimeError("Failed removing old fixture")
    world=create(args.mirror,args.absent,False,args.held_out).getroot().find("world")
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
