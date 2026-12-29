"""Continuous mission ownership. Inputs stop at the instruction, camera and estimated pose."""
from concurrent.futures import ThreadPoolExecutor
import copy
import json
import math
import threading
import time

from navigation_core.exploration.adaptive import Adaptive, allow_recovery, abstention
from navigation_core.exploration.approach import RECHECK, STANDOFF
from navigation_core.exploration.scoring import supported_grid
from navigation_core.exploration.search import SearchPolicy
from navigation_core.interfaces import EndEpisode, Observation
from navigation_core.memory.semantic import merge
from navigation_core.perception.proposal import observe
from navigation_core.settings import load
from navigation_core.storage import write_json

CFG = load("continuous")
MOTION, BUDGET = CFG["motion"], CFG["budget"]


class NoPlan(RuntimeError):
    """Recoverable local planning rejection. Communications failures must not use this class."""


class Journal:
    def __init__(self, path):
        self.path, self.rows = path, []
        self.start = time.monotonic()
        self.lock = threading.Lock()

    def __call__(self, event, **detail):
        with self.lock:
            row = dict(event=event, s=round(time.monotonic()-self.start, 6), **detail)
            with self.path.open("a", encoding="utf-8") as f:
                print(json.dumps(row, ensure_ascii=False, allow_nan=False), file=f)
            self.rows.append(row)


def stage(start, end, remaining, horizon=None):
    """Clip a single straight leg without shortcutting a bend in a sensor-derived route."""
    if len(start) != 3 or len(end) != 3 or not all(map(math.isfinite, [*start, *end, remaining])):
        raise ValueError("finite ENU endpoints required")
    d = math.dist(start, end)
    reach = min(MOTION["segment_m"], MOTION["range_m"]-MOTION["clearance_m"],
                remaining, d, horizon if horizon is not None else math.inf)
    if d <= MOTION["arrival_m"]:
        return None
    if abs(end[2]-start[2]) > .80:
        reach = min(reach, d*.80/abs(end[2]-start[2]))
    if reach < MOTION["arrival_m"]:
        raise EndEpisode("distance_limit")
    return [float(a+(b-a)*reach/d) for a, b in zip(start, end)]


def settled_leg(point, dest, reached):
    """Hysteresis only *after* tracking this exact leg endpoint and braking.

    A fresh goal or an intermediate clipping point grants no arrival credit.
    The existing approach/stop test runs separately on new visual evidence.
    """
    return (math.dist(point, dest) < 1e-6
            and math.dist(reached, dest) <= MOTION["ego_settled_m"])


def fly_route(flight, route, height, ticket, journal):
    """Run successive observed legs without merging or skipping corners."""
    moved = False
    for leg in route:
        dest = list(leg) if len(leg) == 3 else list(leg)+[height]
        clipped_and_tracked = False
        while True:
            flight.check()
            start = flight.pose()[:3]
            point = stage(start, dest, flight.remaining())
            if point is None:
                # Diagnostic only. A clipped segment can coast into the original
                # 18 cm band after braking. Record the vertex that stage() would
                # already leave, never applying the wider band to a clipped leg.
                if clipped_and_tracked:
                    journal("settled_leg", generation=ticket, gap_m=math.dist(start,dest),
                            used_hysteresis=False, clipped=True)
                break
            journal("local_goal", generation=ticket, start=start, goal=point, destination=dest)
            tracked = flight.move(point, ticket)
            reached = flight.pose()[:3]
            gap = math.dist(reached, dest)
            if gap >= math.dist(start, dest)-.05:
                raise NoPlan("no_progress")
            moved = True
            clipped_and_tracked = tracked is True and math.dist(point,dest) >= 1.e-6
            # True specifically confirms tracking a validated EGO spline
            # and completing the post-motion stationary check.
            if tracked is True and settled_leg(point, dest, reached):
                journal("settled_leg", generation=ticket, gap_m=gap,
                        used_hysteresis=gap > MOTION["arrival_m"])
                break
    if not moved:
        raise NoPlan("empty_route")


class Review:
    """The same independent two-sighting stopping test as the original AirSim baseline."""
    def __init__(self):
        self.last = None

    def intent(self, action, origin):
        previous, self.last = self.last, None
        if action["kind"] != "confirm":
            return action
        p = action["target"]
        d = math.dist(p, origin[:3])
        self.last = p
        if d <= STANDOFF:
            if previous is not None and math.dist(previous, p) <= RECHECK:
                return dict(kind="stop")
            return dict(kind="check", target=p)
        # Approach a standoff point, never the target centre itself.
        end = [a+(b-a)*(d-.9*STANDOFF)/d for a, b in zip(origin[:3], p)]
        return dict(kind="visit", route=[end], reason="approach")


class Decisions:
    def __init__(self, variant, proposal, camera, instruction, calls):
        self.policy = SearchPolicy("A", camera, instruction, post=calls)
        self.agent = Adaptive(variant or "B0", "continuous", overrides=dict(
            step=2.4, cost_scale=10., visit_radius=1.25, gain_range=17.5))
        self.proposal, self.calls = proposal, calls
        self.looks, self.last_look = 0, -2

    def fork(self):
        # Only copy mutable navigation state. The actual capture count, logs and
        # API meter remain shared even when a late proposal is discarded.
        return copy.deepcopy(self, {id(self.calls): self.calls,
                                    id(self.policy.verifier.camera): self.policy.verifier.camera})

    def plan(self, folder):
        policy = self.policy
        origin = Observation.load(folder).origin.values()
        sites = policy.prepare(folder)
        try:
            decision, target, marks = observe(folder, policy.instruction, sites, policy.memory,
                                              "A", policy.verifier, experiment=self.proposal)
        except RuntimeError as exc:
            if not allow_recovery(folder, exc):
                receipts = [*folder.glob("verify-*.json"),
                            *folder.with_name(folder.name+"-review").glob("verify-*.json")]
                if (str(exc) == "room verification unavailable" and receipts and
                        all("reply" in json.loads(r.read_bytes()) for r in receipts)):
                    raise EndEpisode("schema_failure") from exc
                raise
            if "repair" not in self.agent.features:
                raise EndEpisode("schema_failure") from exc
            decision, target, marks = abstention()
        write_json(folder/"decision.json", dict(decision=decision, target=target, landmarks=marks))
        index = len(policy.history)
        merge(policy.memory, marks, index)
        write_json(folder/"memory.json", policy.memory)
        # The conservative finite-evidence raster is required even for a continuous journey.
        grid = supported_grid(folder, origin, policy.history, True)
        result = self.resolve(origin, grid, sites, decision, target)
        action = result["action"]
        policy.history.append(folder)
        policy.branches.extend(s for s in sites if s["id"] != action.get("site"))
        write_json(folder/"continuous.json", result)
        return action

    def resolve(self, origin, grid, sites, decision, target):
        policy = self.policy
        index = len(policy.history)
        left = self.calls.limit-self.calls.used
        if self.proposal in ("P1-v3", "P3-v3") and decision.get("needs_look") and not target:
            if self.last_look+1 < index and self.looks < MOTION["look_limit"] and left >= 2:
                self.last_look = index
                self.looks += 1
                self.agent.history.append(list(origin))
                self.agent.belief.update(None, origin, index)
                cause = decision.get("backup", decision["proposal"])["source"]
                return dict(variant=self.agent.name, index=index, preferred=None,
                            events=["prompt_look"], candidates=[], calls_left=left,
                            action=dict(kind="look", reason=cause))
        result = self.agent.plan(origin, grid, sites, decision, target, policy.memory, 0, left)
        action = result["action"]
        if (self.agent.name == "B9" and action["kind"] == "halt" and action["reason"] == "no_site"
                and self.looks < MOTION["look_limit"] and self.last_look+1 < index and left >= 2):
            self.looks += 1
            self.last_look = index
            result["action"] = action = dict(kind="look", reason="terminal_recovery")
        if (self.proposal == "scores" and decision.get("low_evidence") and not target
                and self.last_look+1 < index and self.looks < MOTION["look_limit"] and left >= 2):
            self.last_look = index
            self.looks += 1
            result["action"] = action = dict(kind="look", reason="uncertain")
        return result


class Generation:
    """Supersession is terminal for outstanding model and planner results."""
    def __init__(self):
        self.version = 0

    def replace(self):
        self.version += 1
        return self.version

    def valid(self, version, start, now, age):
        return (version == self.version and 0 <= age <= BUDGET["decision_s"]
                and math.dist(start[:3], now[:3]) <= BUDGET["max_hold_drift_m"]
                and abs(math.remainder(start[3]-now[3], 2*math.pi)) <= .12)


def navigate(flight, camera, strategy, root, journal):
    owner, review = Generation(), Review()
    failures, recent, stale = 0, [], 0
    # Hold continues in the simulator during inference. No clock pause or catch-up motion.
    pool = ThreadPoolExecutor(max_workers=1)
    try:
        for index in range(BUDGET["surveys"]):
            flight.check()
            flight.hold()
            ticket = owner.replace()
            folder = root/("step-%03d" % index)
            folder.mkdir()
            camera.out = folder
            camera.survey()
            origin = Observation.load(folder).origin.values()
            t = time.monotonic()
            pending = strategy.fork()
            future = pool.submit(pending.plan, folder)
            while not future.done():
                flight.check()
                if time.monotonic()-t > BUDGET["decision_s"]:
                    owner.replace()
                    journal("expired", generation=ticket)
                    raise EndEpisode("decision_timeout")
                time.sleep(.05)
            answer = future.result()
            now = flight.pose()
            if not owner.valid(ticket, origin, now, time.monotonic()-t):
                journal("stale", generation=ticket)
                review.last = None
                stale += 1
                if stale >= 2:
                    raise EndEpisode("hold_drift")
                continue
            strategy = pending
            if answer["kind"] == "confirm":
                journal("verified_target", prediction=answer["target"])
            action = review.intent(answer, now)
            journal("decision", generation=ticket, action=action, latency_s=time.monotonic()-t)
            kind = action["kind"]
            if kind == "halt":
                raise EndEpisode(action["reason"])
            if kind == "stop":
                flight.check()
                raise EndEpisode("stop")
            if kind == "look":
                flight.turn(now[3]+math.radians(MOTION["look_angle_deg"]))
                continue
            if kind == "check":
                x, y, _ = action["target"]
                if math.dist(now[:2], [x, y]) > .1:
                    flight.turn(math.atan2(y-now[1], x-now[0]))
                continue
            if kind != "visit":
                raise ValueError("unsupported intent")
            try:
                fly_route(flight, action["route"], now[2], ticket, journal)
                failures = 0
            except NoPlan as exc:
                owner.replace()
                flight.hold()
                failures += 1
                journal("replan", reason=str(exc), consecutive=failures)
                if failures >= MOTION["max_failures"]:
                    raise EndEpisode("planner_exhausted")
            end = flight.pose()
            if sum(math.dist(end[:3], x[:3]) < .6 for x in recent[-6:]) >= MOTION["max_repeat"]:
                raise EndEpisode("repeat_limit")
            recent.append(end)
        raise EndEpisode("observation_limit")
    finally:
        owner.replace()
        strategy.calls.closed = True
        pool.shutdown(wait=True)
