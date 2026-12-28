"""One owned AirSim episode. No task annotation, goal coordinates or oracle success inputs."""
import json
import math
import threading
import time

import requests

from adapters.airsim.geometry import NED_ENU, vector
from adapters.airsim.motion import Motion
from adapters.airsim.stack import Stack
from adapters.airsim.stream import DRONE, Camera, connect, xyz, estimated
from navigation_core.continuous import BUDGET, Decisions, Journal, NoPlan, navigate
from navigation_core.interfaces import EndEpisode
from navigation_core.perception.vlm import API
from navigation_core.storage import write_json
from tools.experiments.continuous.resources import Monitor
from .runner import Calls


class Meter(Calls):
    """Use the existing token price assumptions. Missing usage stays unknown."""
    def __init__(self, limit, journal):
        super().__init__(limit, self.post)
        self.log, self.closed, self.estimate = journal, False, 0.

    def post(self, url, **kw):
        if self.closed or url != API:
            raise EndEpisode("closed_model_session")
        kw["allow_redirects"] = False
        t = time.monotonic()
        try:
            response = requests.post(url, **kw)
            cost = None
            if response.ok:
                u = response.json().get("usage") or {}
                if all(type(u.get(key)) is int for key in ("prompt_tokens", "completion_tokens", "total_tokens")):
                    cached = (u.get("prompt_tokens_details") or {}).get("cached_tokens", 0)
                    cost = (u["prompt_tokens"]*.8-cached*.7+u["completion_tokens"]*2.7)/1e6
                    self.estimate += cost
            self.log("model", number=self.used, http=response.status_code, estimated_cny=cost,
                     duration=time.monotonic()-t)
            if cost is None:
                self.estimate = math.nan
            return response
        except Exception as exc:
            self.log("model_error", number=self.used, error=type(exc).__name__)
            raise

    @property
    def cost_cny(self):
        return self.estimate if self.used == self.metered and math.isfinite(self.estimate) else None


def check_spawn(rpc, pose, api):
    # Isolated setup gate, not passed to the policy. The object API must return *world* NED.
    ref = rpc.simGetObjectPose(DRONE)
    diff = math.dist(vector(xyz(ref.position)), pose.ned)
    yaw_error = abs(math.degrees(math.remainder(api.to_eularian_angles(ref.orientation)[2]-pose.yaw, 2*math.pi)))
    if not diff <= .5 or not yaw_error <= 3. or rpc.simGetCollisionInfo(vehicle_name=DRONE).has_collided:
        raise RuntimeError("world start or collision mismatch, inspect scene origin and ground height")
    return dict(start_error_m=diff, yaw_error_deg=yaw_error)


class Recorder:
    """The evaluator samples simulator pose. Only budget/termination checks leave this boundary."""
    def __init__(self, telemetry, folder):
        self.telemetry, self.folder = telemetry, folder
        self.stop, self.first = threading.Event(), threading.Event()
        self.trace, self.travel, self.failure = [], 0., None
        self.thread = threading.Thread(target=self.record, daemon=True)

    def record(self):
        try:
            rpc = connect()
            prior = None
            with (self.folder/"trajectory.jsonl").open("x") as log:
                self.begin = time.monotonic()
                while True:
                    finish = self.stop.is_set()
                    when = time.monotonic()
                    measured = vector(xyz(rpc.simGetObjectPose(DRONE).position))
                    collision = rpc.simGetCollisionInfo(vehicle_name=DRONE)
                    state = rpc.getMultirotorState(vehicle_name=DRONE)
                    pos = self.telemetry.current()[0] if self.telemetry else estimated(state)[0]
                    if prior is not None:
                        self.travel += math.dist(pos, prior)
                    prior = pos
                    row = dict(s=when-self.begin, sim_ns=int(state.timestamp), ned=measured.tolist(),
                               local_enu=pos.tolist(), collision=bool(collision.has_collided))
                    if self.trace and (when-self.begin-self.trace[-1]["s"] > BUDGET["max_gap_s"] or
                                       row["sim_ns"] < self.trace[-1]["sim_ns"]):
                        raise RuntimeError("trajectory discontinuity")
                    self.trace.append(row)
                    print(json.dumps(row), file=log, flush=True)
                    self.first.set()
                    if row["collision"] or finish:
                        break
                    self.stop.wait(max(0., 1./BUDGET["sample_hz"]-(time.monotonic()-when)))
        except BaseException as exc:
            self.failure = exc
            self.first.set()

    def check(self):
        if self.failure:
            raise RuntimeError("evaluation telemetry failed") from self.failure
        if self.trace and self.trace[-1]["collision"]:
            raise EndEpisode("collision")
        if time.monotonic()-self.begin > BUDGET["wall_s"]:
            raise EndEpisode("wall_limit")
        if self.travel >= BUDGET["distance_m"]:
            raise EndEpisode("distance_limit")
        if self.trace and time.monotonic()-self.begin-self.trace[-1]["s"] > BUDGET["max_gap_s"]:
            raise RuntimeError("trajectory sampler stalled")

    def __enter__(self):
        self.thread.start()
        if not self.first.wait(8.) or self.failure:
            self.stop.set()
            raise RuntimeError("no initial sample") from self.failure
        return self

    def __exit__(self, *exc):
        self.stop.set()
        self.thread.join(8.)
        if self.failure or self.thread.is_alive():
            raise RuntimeError("trajectory sampler did not finish") from self.failure


class Limits:
    """Navigation-side capability. No evaluator position or reference annotation."""
    def __init__(self, counter):
        self.check = counter.check
        self._distance = lambda: counter.travel

    @property
    def travel(self):
        return self._distance()


def execute(a, flight, instruction, folder, log):
    flight.stationary()
    if a.stage == "stationary":
        flight.mapping()
        return dict(stage=a.stage, snapshots=3, mavros=bool(flight.telemetry),
                    guarded_map=bool(flight.planner), armed=False, scored=False)
    flight.enable()
    flight.mapping()
    spawn = check_spawn(flight.rpc, flight.stack.pose, flight.api)
    log("spawn_check", **spawn)
    calls = Meter(a.call_limit if a.stage == "mission" else 0, log)
    camera = Camera(instruction, flight.registration, flight.telemetry, log)
    with Recorder(flight.telemetry, folder) as recording:
        start = time.monotonic()-log.start
        flight.monitor = Limits(recording)
        if a.stage == "smoke":
            camera.out = folder/"camera"
            camera.out.mkdir()
            camera.survey()
            x, y, z, yaw = flight.pose()
            flight.move([x+1.2*math.cos(yaw), y+1.2*math.sin(yaw), z], 1)
            flight.check()
            reason = "smoke"
        else:
            strategy = Decisions(a.variant, a.proposal_mode, camera, instruction, calls)
            try:
                navigate(flight, camera, strategy, folder, log)
            except EndEpisode as end:
                reason = str(end)
            except NoPlan as exc:
                reason = "unsettled"
                log("rejected", detail=str(exc))
        flight.monitor = None
    if recording.trace[-1]["collision"]:
        reason = "collision"
    log("finished", reason=reason, model_calls=calls.used)
    if a.stage == "smoke":
        if reason != "smoke":
            raise RuntimeError("smoke movement interrupted")
        return dict(stage=a.stage, scored=False, samples=len(recording.trace), model_calls=0, **spawn)
    events = [dict(row, s=max(0., row["s"]-start)) for row in log.rows if row["s"] >= start]
    return dict(trace=recording.trace, reason=reason, events=events, calls=calls)


def trial(a, pose, instruction, folder):
    log = Journal(folder/"events.jsonl")
    with Monitor(folder/"resources.jsonl") as monitor, Stack(a, pose, folder) as stack:
        flight = Motion(stack, log)
        try:
            result = execute(a, flight, instruction, folder, log)
        finally:
            flight.close()
    result["load_summary"] = monitor.summary()
    write_json(folder/"host.json", monitor.summary())
    return result
