"""Plan locally, prepare a scene, or explicitly run a fixed-action UAV-ON evaluation."""

import argparse
import json
import os
from pathlib import Path

from .dataset import DEFAULT, SCENES, read_tasks
from .runner import batch, manifest, selection
from adapters.airsim.sim import MODES, SimClient, settings
from navigation_core.policies import POLICIES
from navigation_core.settings import load

SPEC = load("uav_on")


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("command", choices=["plan", "settings", "run"])
    p.add_argument("--scene", choices=SCENES, required=True)
    p.add_argument("--mode", choices=MODES, default=SPEC["modes"][0])
    p.add_argument("--policy", choices=POLICIES, default="A")
    p.add_argument("--data", type=Path, default=DEFAULT)
    p.add_argument("--upstream", type=Path, default=Path("outside/UAV_ON"))
    p.add_argument("--out", type=Path, default=Path("test-results/uav-on"))
    p.add_argument("--limit", type=int)
    p.add_argument("--seed", type=int, default=SPEC["seed"])
    p.add_argument("--port", type=int, default=SPEC["port"])
    p.add_argument("--call-limit", type=int, default=SPEC["call_limit"])
    args = p.parse_args()
    if args.call_limit < 1 or not 1 <= args.port <= 65535:
        p.error("invalid call budget or RPC port")
    if args.command == "settings":
        path = (args.out / args.scene / "settings.json").absolute()
        script = settings(args.upstream, args.scene, args.port, path)
        print("cd to the extracted scene, then launch:")
        print("bash " + script + ' -RenderOffscreen -NoSound -NoVSync --settings="' + str(path) + '"')
        return
    tasks = selection(read_tasks(args.data, args.scene), args.seed, args.limit)
    if args.command == "plan":
        print(json.dumps(manifest(args, tasks), indent=2))
        return
    if not os.environ.get("VLM_API_KEY") or not os.environ.get("VLM_MODEL"):
        p.error("run requires VLM_MODEL and VLM_API_KEY. Use plan for a free offline preview.")
    print(json.dumps(batch(args, tasks, SimClient), indent=2))


if __name__ == "__main__":
    main()
