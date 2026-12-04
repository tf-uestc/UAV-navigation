"""Launch one named Gazebo scene and one independently selected observation policy."""
import argparse
import os
import subprocess
from pathlib import Path


HERE = Path(__file__).resolve().parent
SCENES = {
    "two_room_backpacks": "红色背包",
    "adjacent_room_backpack": "In the neighboring room, find the red backpack resting on the seat of a chair. Exclude the backpack on the floor.",
    "warehouse": None,
}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out",type=Path)
    parser.add_argument("--policy",choices=list("ABCDEFG"),required=True)
    parser.add_argument("--scene",choices=SCENES,required=True)
    parser.add_argument("--condition",choices=("clear","partial","change"),default="clear")
    parser.add_argument("--mirror",action="store_true")
    parser.add_argument("--seed",type=int,default=241)
    args = parser.parse_args()
    if args.condition != "clear" and args.scene != "two_room_backpacks":
        parser.error("This scene has no moving or occluding carton condition")
    env = dict(os.environ,PHASE2_POLICY=args.policy,PHASE2_SCENE=args.scene,PHASE2_CONDITION=args.condition,
               PHASE2_LAYOUT="right" if args.mirror else "left",PHASE2_ROOM_SEED=str(args.seed),
               PHASE2_CORE="cold",PHASE2_CALL_LIMIT="32",PHASE2_WALL_LIMIT="600",UAV_GUI="0")
    for override in ("PHASE2_ROOM_KIND","PHASE2_QUALIFY","PHASE2_WAREHOUSE_SRC","PHASE2_SHARED_TASK_DIR"):
        env.pop(override,None)
    flags = ["--mode","map"] if args.scene=="warehouse" else [
        "--mode","A","--target",SCENES[args.scene],"--steps","5","--seconds",env["PHASE2_WALL_LIMIT"]]
    return subprocess.call(["bash",str(HERE/"run_flight.sh"),str(args.out.resolve())]+flags,env=env)


if __name__ == "__main__":
    raise SystemExit(main())
