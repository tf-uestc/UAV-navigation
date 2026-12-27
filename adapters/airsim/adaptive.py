"""Fixed-action binding for the optional navigation variants. Never touches evaluation data."""
import math
import time

import numpy as np

from adapters.airsim.preview import Preview, preview
from adapters.airsim.sim import ACTIONS, rotate
from navigation_core.exploration.adaptive import Adaptive, abstention, allow_recovery
from navigation_core.exploration.scoring import check_segments, supported_grid
from navigation_core.interfaces import Action, EndEpisode, Observation
from navigation_core.memory.semantic import merge
from navigation_core.perception.proposal import observe
from navigation_core.storage import write_json


def target_motion(origin, action, motion):
    """Same turn threshold and command sequence for preview, execution and replay."""
    p = action["target"]
    if action["kind"] in ("ascend", "descend", "stop"):
        motion.act(action["kind"])
        return
    if math.dist(origin[:2], p[:2]) >= .1:
        rotate(motion, math.atan2(p[1]-origin[1],p[0]-origin[0]))
    if action["kind"] == "approach":
        motion.act("forward")


def commands(origin, action):
    if action["kind"]=="visit":
        return preview(origin, action["route"])
    m = Preview(origin)
    if action["kind"]=="look":
        for _ in range(action["count"]):
            m.act("rotl")
    elif action["kind"]!="halt":
        target_motion(origin, action, m)
    return m.trace, m.positions


def can_approach(folder, origin, cfg, remaining):
    def checked(action, grid):
        names, poses = commands(origin, action)
        if len(names) >= remaining:
            return False
        if action["kind"]=="ascend":
            return False  # no upward view
        if action["kind"]=="descend":
            view = Observation.load(folder)
            downs = [f for f in view.frames if f.direction=="down"]
            if len(downs)!=1:
                return False
            with np.load(str(folder/(downs[0].name+".npz"))) as data:
                d = data["depth"]
                h, w = d.shape
                patch = d[h//4:3*h//4, w//4:3*w//4]
            return bool(patch.size and np.isfinite(patch).all() and
                        (patch<view.max_depth).all() and (patch>ACTIONS["descend"]+1.).all())
        return check_segments(grid, poses, cfg)[0]
    return checked


def execute(flight, action):
    kind = action["kind"]
    if kind=="halt":
        raise EndEpisode(action["reason"])
    if kind=="look":
        for _ in range(action["count"]):
            flight.act("rotl")
    elif kind=="visit":
        moved = False
        for point in action["route"]:
            moved |= flight.execute(Action("visit",xy=tuple(point)))
        if not moved:
            raise EndEpisode("no_site")
    else:
        target_motion(flight.pose.enu(), action, flight)


def navigate_adaptive(flight, camera, policy, root, calls, variant):
    if variant in ("B10", "B11"):
        from navigation_core.exploration.robust import RobustRecovery
        agent = RobustRecovery(preview, guarded=variant=="B11")
    else:
        agent = Adaptive(variant, "discrete", preview)
    for index in range(flight.limit):
        folder = root/("step-%03d" % index)
        folder.mkdir()
        camera.out = folder
        camera.survey()
        sites = policy.prepare(folder)
        try:
            decision, target, marks = observe(folder, policy.instruction, sites, policy.memory,
                                              "A", policy.verifier)
        except RuntimeError as exc:
            if "repair" not in agent.features or not allow_recovery(folder, exc):
                raise
            decision, target, marks = abstention()
        write_json(folder/"decision.json",dict(decision=decision,target=target,landmarks=marks))
        merge(policy.memory,marks,index)
        write_json(folder/"memory.json",policy.memory)
        origin = flight.pose.enu()
        remaining = flight.limit-len(flight.trace)+1
        t = time.perf_counter()
        grid = supported_grid(folder, origin, policy.history, True)
        build = (time.perf_counter()-t)*1000
        result = agent.plan(origin,grid,sites,decision,target,policy.memory,remaining,calls.limit-calls.used,
                            motion_check=can_approach(folder,origin,agent.cfg,remaining))
        result["support_grid_ms"] = build
        write_json(folder/"adaptive.json",result)
        policy.history.append(folder)
        action = result["action"]
        selected = action.get("site") if action["kind"]=="visit" else decision.get("site")
        policy.branches.extend(s for s in sites if s["id"] != selected)
        execute(flight, action)
    raise EndEpisode("step_limit")
