"""External Gazebo fixture controller. Exposes only an acknowledgement to policy code."""
import argparse
import json
import time
from pathlib import Path

import rospy
from gazebo_msgs.msg import ModelState
from gazebo_msgs.srv import GetModelState, SetModelState
from two_room_world import CONDITIONS, geometry


def run(root, condition, seed, mirror):
    rospy.init_node("phase2_scene_event", anonymous=True)
    if not rospy.get_param("/use_sim_time", False):
        raise RuntimeError("This fixture controller requires Gazebo")
    query = rospy.ServiceProxy("/gazebo/get_model_state", GetModelState)
    move = rospy.ServiceProxy("/gazebo/set_model_state", SetModelState)
    def position():
        state = query("desk_carton", "world")
        if not state.success:
            raise RuntimeError(state.status_message)
        p = state.pose.position
        return [p.x, p.y, p.z]
    before = position()
    until = time.monotonic() + 1200
    while not (root/"panorama-ready.json").is_file():
        if rospy.is_shutdown() or time.monotonic() > until:
            return
        time.sleep(.04)
    frames = json.loads((root/"panorama-ready.json").read_text())
    if condition == "change":
        x, y = geometry(seed, mirror)["box_aside"]
        state = ModelState(model_name="desk_carton", reference_frame="world")
        state.pose.position.x, state.pose.position.y = x, y
        state.pose.orientation.w = 1
        reply = move(state)
        if not reply.success:
            raise RuntimeError(reply.status_message)
    rospy.sleep(.35)
    after = position()
    if condition == "change" and abs(after[1]-before[1]) < .7:
        raise RuntimeError("Box did not move to its second position")
    (root/"scene-event.json").write_text(json.dumps(dict(condition=condition, initial=before,
        final=after, panorama=frames, applied_stamp=rospy.Time.now().to_sec()), indent=2))
    (root/"panorama-ack").touch()


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("root", type=Path)
    p.add_argument("condition", choices=CONDITIONS)
    p.add_argument("seed", type=int)
    p.add_argument("layout", choices=("left","right"))
    args = p.parse_args()
    run(args.root, args.condition, args.seed, args.layout == "right")
