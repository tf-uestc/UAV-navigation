"""One owned AirSim episode. No task annotation, goal coordinates or oracle success inputs."""
import json
import math
import os
from pathlib import Path
import threading
import time

import requests

from adapters.airsim.geometry import vector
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
        self.wallet = None
        if limit and os.environ.get("UAV_EGO_WALLET"):
            from .wallet import Wallet
            self.wallet = Wallet(os.environ["UAV_EGO_WALLET"])

    def post(self, url, **kw):
        if self.closed or url != API:
            raise EndEpisode("closed_model_session")
        kw["allow_redirects"] = False
        t = time.monotonic()
        key = None
        try:
            if self.wallet:
                from .wallet import envelope
                from tools.experiments.continuous.temporary import get
                digest = envelope(url, kw["json"])
                if time.time() >= int(os.environ["UAV_EGO_DEADLINE"]):
                    raise RuntimeError("model deadline reached")
                if os.environ.get("UAV_EGO_SOCKET"):
                    kw["headers"] = {"Authorization": "Bearer "+get(os.environ["UAV_EGO_SOCKET"])}
                key = self.wallet.reserve(os.environ["UAV_EGO_JOB"], self.log.path.parent.name,
                                          self.used, digest)
            response = requests.post(url, **kw)
            cost = None
            if self.wallet:
                if response.status_code != 200:
                    self.log("transport", number=self.used, http=response.status_code)
                    raise RuntimeError("model HTTP error")
                body = response.json()
                cost = self.wallet.finish(key, body["usage"], body.get("id"))
                self.estimate += cost
            elif response.ok:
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
            if key is not None:
                self.wallet.unknown(key)
                raise RuntimeError("model request failed, audit the ledger before retry") from None
            raise

    @property
    def cost_cny(self):
        return self.estimate if self.used == self.metered and math.isfinite(self.estimate) else None


def check_spawn(rpc, pose, api):
    # Isolated setup gate, not passed to the policy. The object API must return *world* NED.
    ref = rpc.simGetObjectPose(DRONE)
    diff = math.dist(vector(xyz(ref.position)), pose.ned)
    yaw_error = abs(math.degrees(math.remainder(api.to_eularian_angles(ref.orientation)[2]-pose.yaw, 2*math.pi)))
    collision = rpc.simGetCollisionInfo(vehicle_name=DRONE)
    if not diff <= .5 or not yaw_error <= 3. or collision.has_collided:
        raise RuntimeError("world start mismatch d=%.3f yaw=%.3f collision=%s xyz=%s" %
                           (diff, yaw_error, collision.has_collided, xyz(ref.position)))
    return dict(start_error_m=diff, yaw_error_deg=yaw_error)


class Recorder:
    """The evaluator samples simulator pose. Only budget/termination checks leave this boundary."""
    def __init__(self, telemetry, folder, *, kinematics=False):
        self.telemetry, self.folder = telemetry, folder
        self.kinematics = kinematics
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
                    began = time.monotonic_ns()
                    wall_ns = time.time_ns()
                    if self.kinematics:
                        import rospy
                        ros_ns=rospy.Time.now().to_nsec()
                        sim_begin=int(rpc.getMultirotorState(vehicle_name=DRONE).timestamp)
                    actual = rpc.simGetObjectPose(DRONE)
                    measured = vector(xyz(actual.position))
                    if self.kinematics:
                        gt = rpc.simGetGroundTruthKinematics(vehicle_name=DRONE)
                    collision = rpc.simGetCollisionInfo(vehicle_name=DRONE)
                    state = rpc.getMultirotorState(vehicle_name=DRONE)
                    if self.kinematics:
                        odom_ns,pos,_=self.telemetry.stamped()
                    else:
                        pos = self.telemetry.current()[0] if self.telemetry else estimated(state)[0]
                    if prior is not None:
                        self.travel += math.dist(pos, prior)
                    prior = pos
                    row = dict(s=when-self.begin, sim_ns=int(state.timestamp), ned=measured.tolist(),
                               local_enu=pos.tolist(), collision=bool(collision.has_collided))
                    if self.kinematics:
                        # Evaluation-only data. Limits exposes neither this row nor its pose.
                        from adapters.airsim.stream import quaternion
                        end=time.monotonic_ns()
                        if sim_begin>row["sim_ns"]:
                            raise RuntimeError("simulator clock reversed")
                        row.update(mono_ns=began, ros_ns=ros_ns,wall_ns=wall_ns,sim_begin_ns=sim_begin,
                                   sim_end_ns=row["sim_ns"],sim_ns=(sim_begin+row["sim_ns"])//2,
                                   slow_read=end-began>100_000_000,read_end_ns=end, odom_ns=int(odom_ns),
                                   velocity_ned=xyz(gt.linear_velocity),
                                   acceleration_ned=xyz(gt.linear_acceleration),
                                   quaternion_xyzw=quaternion(actual.orientation),
                                   collision_ns=int(collision.time_stamp), object=collision.object_name)
                        row["repeated"]=bool(self.trace and row["sim_ns"]==self.trace[-1]["sim_ns"])
                    if self.trace and (when-self.begin-self.trace[-1]["s"] > BUDGET["max_gap_s"] or
                                       row["sim_ns"] < self.trace[-1]["sim_ns"]):
                        raise RuntimeError("trajectory discontinuity")
                    self.trace.append(row)
                    print(json.dumps(row), file=log, flush=True)
                    self.first.set()
                    if row["collision"] or finish:
                        break
                    # Outdoors the 50 ms duplicate-tick check must retain
                    # scheduling margin. Log every read, including repeats.
                    hz = 25 if self.kinematics else BUDGET["sample_hz"]
                    self.stop.wait(max(.012 if self.kinematics else 0.,1./hz-(time.monotonic()-when)))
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


def execute(a, flight, instruction, folder, log, *, smoke_probe=None):
    if smoke_probe is not None and (a.stage != "smoke" or a.motion != "ego" or
                                    a.controller != "px4_sitl" or a.call_limit != 0):
        raise ValueError("only unscored local EGO smoke probes without model calls")
    flight.stationary()
    if a.stage == "stationary":
        flight.mapping()
        return dict(stage=a.stage, snapshots=3, mavros=bool(flight.telemetry),
                    guarded_map=bool(flight.planner), armed=False, scored=False)
    spawn = launch(flight, log)
    return operate(a, flight, instruction, folder, log, spawn, smoke_probe)


def launch(flight, log):
    """Identical setup gates for fixed-route SITL trials and existing episodes."""
    # Setup only. The local EKF origin can move when the terrain loads.
    # Supply just the prescribed vertical displacement from the settled ground.
    climb = None
    if flight.telemetry:
        position = xyz(flight.rpc.simGetObjectPose(DRONE).position)
        climb = flight.stack.pose.ned[2] - position[2]
        if not -80. < climb < -.8:
            raise RuntimeError("invalid benchmark launch clearance")
        # AirSim latches ground contacts until read. Establish the baseline
        # before enabling API control, never mask an in-flight collision.
        ground_contact = flight.rpc.simGetCollisionInfo(vehicle_name=DRONE)
        log("setup_clearance", climb_m=-climb, ground_contact=ground_contact.has_collided,
            ground_stamp=int(ground_contact.time_stamp))
    flight.enable(climb)
    if flight.telemetry:
        before = flight.rpc.simGetCollisionInfo(vehicle_name=DRONE)
        state = flight.rpc.getMultirotorState(vehicle_name=DRONE)
        log("ascent_contact", collided=before.has_collided, stamp=int(before.time_stamp),
            object=before.object_name, sim=int(state.timestamp), height_ned=before.position.z_val)
        if before.has_collided and (not before.time_stamp or abs(before.position.z_val-position[2]) > .3 or
                                   state.timestamp-before.time_stamp < 2_000_000_000):
            raise RuntimeError("recent contact during setup")
    flight.mapping()
    spawn = check_spawn(flight.rpc, flight.stack.pose, flight.api)
    log("spawn_check", **spawn)
    return spawn


def operate(a, flight, instruction, folder, log, spawn, smoke_probe):
    calls = Meter(a.call_limit if a.stage == "mission" else 0, log)
    camera = Camera(instruction, flight.registration, flight.telemetry, log)
    with Recorder(flight.telemetry, folder) as recording:
        start = time.monotonic()-log.start
        flight.monitor = Limits(recording)
        if smoke_probe is not None:
            smoke_probe(flight, camera, folder, log)
            flight.check()
            reason = "smoke"
        elif a.stage == "smoke":
            camera.out = folder/"camera"
            camera.out.mkdir()
            camera.survey()
            x, y, z, yaw = flight.pose()
            flight.move([x+1.2*math.cos(yaw), y+1.2*math.sin(yaw), z], 1)
            flight.check()
            if flight.planner and os.environ.get("UAV_EGO_SMOKE_CHAIN") == "1":
                # Exercise a second capture, control during a wait, an actual
                # right-angle turn and a full-horizon leg. No task decisions.
                for _ in range(40):
                    flight.check()
                    time.sleep(.1)
                flight.turn(yaw+math.pi/2)
                camera.out = folder/"turned"
                camera.out.mkdir()
                camera.survey()
                x, y, z, yaw = flight.pose()
                flight.move([x+2.4*math.cos(yaw), y+2.4*math.sin(yaw), z], 2)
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


def trial(a, pose, instruction, folder, *, smoke_probe=None):
    log = Journal(folder/"events.jsonl")
    with Monitor(folder/"resources.jsonl") as monitor, Stack(a, pose, folder) as stack:
        flight = Motion(stack, log)
        try:
            result = execute(a, flight, instruction, folder, log, smoke_probe=smoke_probe)
        finally:
            flight.close()
    result["load_summary"] = monitor.summary()
    write_json(folder/"host.json", monitor.summary())
    return result
