"""Read-only independent CabinLake flight scoring. No ROS, AirSim or controller imports.

Usage: python -B -m tools.outdoor.flight_score MANIFEST.json RUNS_ROOT
The input run directories are never modified. stdout is JSON.
"""
import argparse
from collections import Counter, defaultdict
import hashlib
import json
import math
from pathlib import Path

import numpy as np


MODES = ("E0", "E1", "E2")
KINDS = {"straight", "turn", "detour", "forest", "unknown", "dynamic"}
DROPS = {"planner_timeout", "stale_map", "stale_odom", "planner_stall"}
FAULT_REASONS = {
    "cancel": {"cancelled"},
    "emergency_stop": {"emergency_stop"},
    "planner_timeout": {"planner_timeout"},
    "planner_stall": {"planner_heartbeat_stale"},
    "stale_map": {"stale_map_or_session"},
    "stale_odom": {"stale_map_or_odometry", "map_or_odometry_stale", "stale_map_or_session",
                   "missing_fresh_ego_map", "planner_heartbeat_stale", "emergency_stop"},
}
REQUEST_KEYS = ("generation", "mode", "gateway", "mission", "planner")
NS = 10**9
MAX_GAP = .4
MAX_RPC_IDLE = .22
ARRIVAL = .5
SPEED = .1
DWELL = .5
INVALID = (KeyError, ValueError, TypeError, IndexError, AttributeError, OverflowError, FloatingPointError)


def digest(value):
    data = json.dumps(value, sort_keys=True, separators=(",", ":"), ensure_ascii=True, allow_nan=False)
    return hashlib.sha256(data.encode()).hexdigest()


def stats(values):
    a = np.asarray(values, float)
    if not a.size:
        return {"n": 0}
    if a.ndim != 1 or not np.isfinite(a).all():
        raise ValueError("invalid metric")
    p50, p95, p99 = map(float, np.percentile(a, [50, 95, 99]))
    return dict(n=len(a), min=float(a.min()), max=float(a.max()), mean=float(a.mean()),
                p50=p50, p95=p95, p99=p99, rms=float(np.sqrt(np.mean(a*a))))


def number(v):
    if type(v) not in (float, int) or not math.isfinite(v):
        raise ValueError("invalid number")
    return float(v)


def stamp(v):
    if type(v) is not int or not 0 < v < 2**63:
        raise ValueError("invalid stamp")
    return v


def array(x, width=3):
    a = np.asarray(x, dtype=float)
    if a.ndim not in (1, 2) or a.shape[-1] != width or not np.isfinite(a).all():
        raise ValueError("invalid coordinates")
    return a


def norm(v):
    return np.linalg.norm(v, axis=-1)


def enu(ned):
    return ned[:, [1, 0, 2]] * [1., 1., -1.]


def runs(mask):
    """Inclusive intervals of adjacent measured samples, with no time extrapolation."""
    changes = np.flatnonzero(np.diff(np.r_[False, mask, False]))
    return [(int(i), int(j-1)) for i, j in changes.reshape(-1, 2)]


def events_of(events, name):
    return [e for e in events if e.get("event") == name]


def one(events, name):
    event, = events_of(events, name)
    return event


def _bad_constant(value):
    raise ValueError("nonfinite JSON")


def read(folder, name, out, lines=False, *, array_root=False):
    try:
        data = (folder/name).read_bytes()
    except OSError:
        out["errors"].append("missing_"+name)
        return [] if lines else {}
    out["files"][name] = hashlib.sha256(data).hexdigest()
    result = []
    for line in data.splitlines() if lines else [data]:
        try:
            row = json.loads(line, parse_constant=_bad_constant)
            if not isinstance(row, list if array_root else dict):
                raise ValueError("not an object")
            if name=="events.jsonl" and (not isinstance(row.get("event"),str) or not row["event"]):
                raise ValueError("event name required")
            result.append(row)
        except ValueError:
            out["errors"].append("malformed_"+name)
    if not result:
        out["errors"].append("empty_"+name)
    return result if lines else (result[0] if result else {})


def sha256_string(value):
    return isinstance(value, str) and len(value) == 64 and all(c in "0123456789abcdef" for c in value)


def provenance(route, mode, folder, attempt, processes, out):
    """Bind a run to archived bytes, a single frozen task and actual launch artifacts."""
    errors = out["errors"]
    manifest = read(folder, "manifest.json", out, array_root=True)
    recorded = read(folder, "route.json", out)
    settings = read(folder, "settings.json", out)
    builds = attempt.get("builds")
    if (not isinstance(builds, dict) or set(builds) != {"release", "ego", "px4"} or
            not all(sha256_string(x) for x in builds.values()) or digest(builds) != out["build_sha"]):
        errors.append("build_mismatch")
    if (not manifest or digest(manifest) != out["files"].get("manifest.json") or
            digest(manifest) != out["manifest_sha"] or len({r["id"] for r in manifest}) != len(manifest) or
            not any(digest(r) == out["route_sha"] for r in manifest) or digest(recorded) != out["route_sha"]):
        errors.append("manifest_mismatch")
    if (attempt.get("mode") != mode or attempt.get("route_id") != route["id"] or
            attempt.get("split") != route["split"] or
            attempt.get("stage") != ("video" if route["kind"] == "video" else "route") or
            type(attempt.get("complete")) is not bool or
            attempt["complete"] != (attempt.get("reason") == "completed") or
            (attempt["complete"] and "error" in attempt)):
        errors.append("attempt_identity")
    if stamp(attempt["started_ns"]) >= stamp(attempt["ended_ns"]):
        errors.append("attempt_clock")
    if not route.get("fault") and attempt.get("complete") is not True:
        errors.append("execution_failed")
    executables = dict(ue="CabinLake-Linux-Shipping", px4="px4", mavros="roslaunch", planner="roslaunch")
    if (not set(executables) <= {r["role"] for r in processes} or
            len({(r["pid"], r["ticks"]) for r in processes}) != len(processes) or
            any(r["role"] in executables and r["executable"] != executables[r["role"]] or type(r["pid"]) is not int or
                r["pid"] <= 0 or not str(r["ticks"]).isdigit() for r in processes)):
        errors.append("missing_process")
    if not settings or out["files"].get("settings.json") != out["config_sha"]:
        errors.append("settings_mismatch")
        return
    vehicle = settings["Vehicles"]["Drone_1"]
    sensor = vehicle["Sensors"]["ego_lidar"]
    expected = dict(Enabled=True, SensorType=6, ExternalController=False, DataFrame="SensorLocalFrame",
                    NumberOfChannels=40, RotationsPerSecond=10, PointsPerSecond=200000, Range=70,
                    HorizontalFOVStart=0., HorizontalFOVEnd=359.999, VerticalFOVUpper=7., VerticalFOVLower=-52.)
    if (vehicle.get("VehicleType") != "PX4Multirotor" or vehicle.get("UseTcp") is not True or
            vehicle.get("UseSerial") is not False or "ego_depth" in vehicle["Cameras"] or
            settings.get("ClockSpeed") != 1 or
            math.dist([vehicle["Y"], vehicle["X"], vehicle["Z"]], [*route["start_enu"][:2], 0.]) > 1.e-5 or
            abs(math.remainder(math.radians(vehicle["Yaw"])+route["yaw_enu"]-math.pi/2, 2*math.pi)) > 1.e-5 or
            any(sensor.get(k) != v or isinstance(v, bool) and sensor[k] is not v for k, v in expected.items())):
        errors.append("settings_profile")
    out["lidar_z_frd"] = number(sensor["Z"])
    out["sensor_sha"] = digest(vehicle["Sensors"])


def launch_receipts(route, mode, attempt, events, out):
    errors = out["errors"]
    begin, end, tail = (one(events, name) for name in ("flight_begin", "flight_end", "post_hold"))
    dual = "wall_ns" in begin
    utc = "wall_ns" if dual else "ros_ns"
    if not dual and route["split"] != "D":
        errors.append("missing_wall_clock")
    if route["kind"] != "video" and digest(begin["vertices"]) != digest(route["vertices"]):
        errors.append("wrong_task")
    if end["completed"] is not attempt["complete"]:
        errors.append("completion_mismatch")
    if (not stamp(attempt["started_ns"]) <= stamp(begin[utc]) < stamp(end[utc]) <
            stamp(tail[utc]) <= stamp(attempt["ended_ns"]) or
            not stamp(begin["ros_ns"]) < stamp(end["ros_ns"]) < stamp(tail["ros_ns"]) or
            stamp(tail["sim_ns"])-stamp(end["sim_ns"]) < 1_200_000_000 or
            stamp(tail["mono_ns"]) <= stamp(end["mono_ns"])):
        errors.append("clock_or_tail")
    done = events_of(events, "rolling_complete")
    if (len(done) != int(end["completed"]) or done and
            (not begin["s"] <= done[0]["s"] <= end["s"] or done[0]["mode"] != mode or
             done[0]["generation"] != attempt["generation"] or
             done[0]["generation"] != (2 if route["kind"] == "dynamic" else 1))):
        errors.append("completion_mismatch")
    expected = {"fsm/managed_control": True, "fsm/require_known_space": True,
                "fsm/outdoor_rolling": mode, "grid_map/airsim_lidar": True, "grid_map/outdoor_lidar": True,
                "grid_map/lidar_model": 2, "grid_map/resolution": .1, "grid_map/max_ray_length": 7.5,
                "grid_map/local_update_range_x": 8., "grid_map/local_update_range_z": 4.,
                "manager/max_vel": .52, "manager/max_acc": .52, "manager/stop_to_stop": mode == "E0"}
    if mode != "E0":
        expected["fsm/planning_horizon"] = route.get("horizon",2.8)
        if expected["fsm/planning_horizon"] not in (2.,2.8):
            errors.append("invalid_guarded_horizon")
    configs = events_of(events, "map_config")
    if not configs or configs[0]["s"] > begin["s"]:
        errors.append("missing_map_config")
        return
    extra = {"grid_map/local_update_range_y": 8., "grid_map/enable_independent_cloud": False,
             "grid_map/virtual_ceil_height": 3.8}
    for row in configs:
        vals, laser, session = row["settings"], row["laser_receipts"], row["session"]
        if ((dual and type(row.get("use_sim_time")) is not bool) or
                (dual and abs(number(row["mount_z"])+out["lidar_z_frd"]) > 1.e-5) or
                (route["split"] != "D" and route.get("mount_z") is not None and
                 abs(number(row["mount_z"])-number(route["mount_z"])) > 1.e-5)):
            errors.append("map_clock_or_mount")
        limits = dict(expected, **{k: v for k, v in extra.items() if k in vals or route["split"] != "D"})
        if mode != "E0" and ("manager/planning_horizon" in vals or route["split"] != "D"):
            limits["manager/planning_horizon"]=expected["fsm/planning_horizon"]
        if (any(vals.get(k) != v or isinstance(v, bool) and vals[k] is not v for k, v in limits.items()) or
                number(vals["grid_map/obstacles_inflation"]) < .35 or number(vals["fsm/planning_horizon"]) <= 0 or
                row["depth_publisher"] is not False or session["ready"] is not True or
                not session["planner_session_id"] or not session["gateway_session_id"] or
                not 18 <= laser["current_map_fused"] <= laser["fused"] <= laser["published"] or
                laser["points_fused"] < 8*laser["fused"]):
            errors.append("map_profile")
    out["use_sim_time"] = configs[0].get("use_sim_time", False)
    out["map_sha"] = digest([configs[0]["settings"], out["use_sim_time"]])
    if any(digest([c["settings"], c.get("use_sim_time", False)]) != out["map_sha"] for c in configs):
        errors.append("changed_map_profile")
    spawn = one(events, "spawn_check")
    if (not 0 <= number(spawn["start_error_m"]) <= ARRIVAL or
            not 0 <= number(spawn["yaw_error_deg"]) <= 3. or spawn["s"] > begin["s"]):
        errors.append("spawn_mismatch")
    summary = one(events, "lidar_summary")
    if (not summary["published"] >= summary["fused"] >= configs[0]["laser_receipts"]["fused"] or
            summary["maps"] != len(events_of(events, "map_reset"))):
        errors.append("fusion_mismatch")


def video_close(route, attempt, events, rows, frames):
    """Bind the extra recorded confirmation to the actual end of the camera session."""
    if (route["kind"] != "video" or route["split"] != "D" or route["vertices"] != [] or
            attempt["stage"] != "video" or not frames or not rows):
        raise ValueError("not a development video")
    begin, hold, close, clock = (one(events, k) for k in
                                  ("flight_begin", "post_hold", "video_end", "clock_summary"))
    captures = events_of(events, "demo_exposure")
    replies = events_of(events, "demo_detection")
    if (len(captures) != 2 or len(replies) != 2 or
            any(f["index"] != i or type(f["index"]) is not int or
                f["file"] != "%06d.png" % i for i, f in enumerate(frames)) or
            any(stamp(a[k]) >= stamp(b[k]) for a, b in zip(frames, frames[1:])
                for k in ("sim_ns", "mono_ns"))):
        raise ValueError("missing video timestamps")
    for exp, reply, phase in zip(captures, replies, ("start", "finish")):
        i = exp["index"]
        if (type(i) is not int or not 0 <= i < len(frames) or
                exp["phase"] != phase or reply["phase"] != phase or reply["index"] != i or
                reply["cached"] is not False or reply["status"] != "ok" or not reply["box"] or
                stamp(reply["stamp_ns"]) != exp["sim_ns"] or
                stamp(reply["received_mono_ns"]) <= exp["mono_ns"] or
                any(exp[k] != frames[i][k] for k in ("sim_ns", "mono_ns", "file", "sha256"))):
            raise ValueError("unbound confirmation")
    ns = int(MAX_GAP*NS)
    if (replies[0]["ledger_id"] == replies[1]["ledger_id"] or
            not replies[0]["received_mono_ns"] <= stamp(begin["mono_ns"]) < stamp(hold["mono_ns"]) <
            captures[1]["mono_ns"] < replies[1]["received_mono_ns"] < stamp(close["mono_ns"]) or
            not stamp(hold["sim_ns"]) < captures[1]["sim_ns"] < stamp(close["sim_ns"]) <= stamp(clock["sim_ns"]) or
            not stamp(hold["wall_ns"]) < stamp(close["wall_ns"]) <= stamp(attempt["ended_ns"]) or
            not stamp(hold["ros_ns"]) < stamp(close["ros_ns"]) <= clock["sim_ns"] or
            abs(close["ros_ns"]-close["sim_ns"]) > ns or
            abs((close["wall_ns"]-hold["wall_ns"])-(close["mono_ns"]-hold["mono_ns"])) > ns or
            abs((number(close["s"])-number(hold["s"]))*NS-(close["mono_ns"]-hold["mono_ns"])) > ns or
            any(abs(stamp(r[k])-close[k]) > ns for r in (frames[-1], rows[-1])
                for k in ("mono_ns", "sim_ns")) or
            abs(stamp(rows[-1]["ros_ns"])-close["ros_ns"]) > ns or
            abs(stamp(rows[-1]["wall_ns"])-close["wall_ns"]) > ns):
        raise ValueError("unbound video close")
    return min(close["ros_ns"]+ns, clock["sim_ns"])


class Trace:
    """Relate Journal seconds to the recorder's monotonic samples via the begin event."""
    def __init__(self, rows, events, out):
        begin, end = one(events, "flight_begin"), one(events, "flight_end")
        self.begin = stamp(begin["sim_ns"])
        self.end = stamp(end["sim_ns"])
        self.wall = number(begin["s"])
        self.end_wall = number(end["s"])
        mono = stamp(begin["mono_ns"])
        if (self.end <= self.begin or stamp(end["mono_ns"]) <= mono or
                abs((end["mono_ns"]-mono)/NS - (self.end_wall-self.wall)) > MAX_GAP):
            raise ValueError("invalid markers")
        self.sim = np.array([stamp(row["sim_ns"]) for row in rows], np.int64)
        monotonic = np.array([stamp(row["mono_ns"]) for row in rows], np.int64)
        ros = np.array([stamp(row["ros_ns"]) for row in rows], np.int64)
        odom = np.array([stamp(row["odom_ns"]) for row in rows], np.int64)
        read_end = np.array([stamp(row["read_end_ns"]) for row in rows], np.int64)
        dual = "wall_ns" in begin
        simulated = out.get("use_sim_time") is True
        wall = np.array([stamp(row["wall_ns"]) for row in rows], np.int64) if dual else ros
        if dual:
            left = np.array([stamp(row["sim_begin_ns"]) for row in rows], np.int64)
            right = np.array([stamp(row["sim_end_ns"]) for row in rows], np.int64)
            repeated = np.r_[False, np.diff(self.sim) == 0]
            if (np.any(left > right) or np.any(right[:-1] > left[1:]) or
                    np.any(left+(right-left)//2 != self.sim) or
                    any(row["repeated"] is not bool(repeated[k]) or
                        row["slow_read"] is not bool(read_end[k]-monotonic[k] > 100_000_000)
                        for k, row in enumerate(rows))):
                raise ValueError("invalid sampling brackets")
            out["metrics"]["sim_read_ms"] = stats((right-left)/1e6)
        # Wall time binds the launch ledger. ROS may progress at the much
        # slower AirSim rate, or remain unchanged between /clock messages.
        expected = self.sim if simulated else wall
        if not len(rows):
            raise ValueError("empty clock")
        if (np.any(abs(ros-expected) > MAX_GAP*NS) or
                np.any(abs((wall-wall[0])-(monotonic-monotonic[0])) > MAX_GAP*NS) or
                np.any(np.diff(ros) < 0) or np.any(np.diff(read_end) <= 0)):
            raise ValueError("clock domains")
        for i, j in runs(np.diff(ros) == 0):
            if monotonic[j+1]-monotonic[i] > MAX_GAP*NS:
                raise ValueError("ROS clock stalled")
        out["raw_samples"] = len(rows)
        out["repeated_ros_ns"] = int(np.sum(np.diff(ros) == 0))
        out["repeated_sim_ns"] = int(np.sum(np.diff(self.sim) == 0))
        out["reversed_sim_ns"] = int(np.sum(np.diff(self.sim) < 0))
        if (len(rows) < 2 or any(np.any(np.diff(t) <= 0) for t in (monotonic, wall)) or
                out["reversed_sim_ns"] or
                np.any(read_end < monotonic) or np.any(np.diff(odom) < 0)):
            raise ValueError("clock order")
        self.pos = enu(array([r["ned"] for r in rows]))
        self.local = array([r["local_enu"] for r in rows])
        self.vel = enu(array([r["velocity_ned"] for r in rows]))
        self.acc = enu(array([r["acceleration_ned"] for r in rows]))
        quat = array([r["quaternion_xyzw"] for r in rows], 4)
        if np.any(abs(norm(quat)-1.) > .01):
            raise ValueError("invalid orientation")
        # A slow multi-RPC read can be followed immediately by a second poll
        # of the same simulation tick. Never grant time or distance twice.
        # Audit all raw contacts, ages and duplicate discrepancies before
        # selecting the final sample at each timestamp for derivatives.
        repeats = []
        for i in np.flatnonzero(np.diff(self.sim) == 0):
            dp = math.dist(self.pos[i], self.pos[i+1])
            dv = math.dist(self.vel[i], self.vel[i+1])
            idle = (int(monotonic[i+1])-int(read_end[i]))/NS
            repeats.append(dict(index=int(i), sim_ns=int(self.sim[i]), dp_m=dp, dv_mps=dv, idle_s=idle))
            if dp > .05 or dv > .1 or idle > .05:
                out["errors"].append("inconsistent_repeat")
        out["tick_repeats"] = repeats
        same_tick = np.r_[np.diff(self.sim) == 0, False]
        if np.any(same_tick):
            self.sim, self.pos, self.local, self.vel, self.acc = (
                a[~same_tick] for a in (self.sim, self.pos, self.local, self.vel, self.acc))
        self.speed = norm(self.vel)
        anchor = events_of(events, "recorder_start")
        offset = mono/NS-number(anchor[0]["journal_mono_s"]) if anchor else self.wall
        if abs(offset-self.wall) > MAX_GAP:
            raise ValueError("recorder anchor")
        self.ros_s = (monotonic-mono)/NS+offset
        self.s = (self.ros_s+(read_end-monotonic)/(2*NS) if dual else self.ros_s)[~same_tick]
        self.t = (self.sim-self.begin)/NS
        self.ros = ros
        self.path = np.r_[0., np.cumsum(norm(np.diff(self.pos, axis=0)))]
        self.local_path = np.r_[0., np.cumsum(norm(np.diff(self.local, axis=0)))]
        self.first = int(np.searchsorted(self.sim, self.begin))
        self.last = int(np.searchsorted(self.sim, self.end, side="right")-1)
        if self.last <= self.first:
            raise ValueError("empty flight window")
        dt = np.diff(self.t)
        wall_dt = np.diff(self.s)
        self.covered = ("inconsistent_repeat" not in out["errors"] and
                        max(dt.max(), wall_dt.max(), self.t[0], self.s[0]-self.wall,
                            number(end["s"])-self.s[-1], float((read_end-monotonic).max())/NS,
                            (self.end-int(self.sim[-1]))/NS) <= MAX_GAP and
                        min(self.s[-1], end["s"]) > self.wall and int(self.sim[-1])-self.end >= 1_200_000_000)
        if not self.covered:
            out["errors"].append("sample_gap")
        # odom is sampled after the RPCs. Bound it in its own ROS clock,
        # not by subtracting the simulation stamp from a wall duration.
        # Only a video has a separately logged confirmation after post_hold.
        # Keep every adjacent ROS bound and the same per-sample age limits.
        bound = stamp(one(events, "post_hold")["ros_ns"])+int(MAX_GAP*NS) if simulated else None
        latest = np.r_[ros[1:], out.get("video_final_bound_ns", bound)] if simulated else (
            ros+(read_end-monotonic))
        if np.any(ros-odom > .25*NS) or np.any(odom > latest) or np.any(odom-ros > .25*NS):
            out["errors"].append("stale_telemetry")
        out["samples"] = len(self.sim)
        out["begin_mono_ns"] = mono
        out["metrics"].update(max_gap_s=float(dt.max()), max_wall_gap_s=float(wall_dt.max()),
                              hz=float(1./dt.mean()), read_ms=stats((read_end-monotonic)/1e6),
                              odom_age_ms=stats((ros-odom)/1e6),
                              sim_per_wall=float(dt.sum()/wall_dt.sum()),
                              tail_s=float((int(self.sim[-1])-self.end)/NS))
        self.dynamics(out, events)

    def dynamics(self, out, events):
        i, j = self.first, self.last
        section = slice(i, j+1)
        dt = np.diff(self.t[section])
        pos_v = np.diff(self.pos[section], axis=0)/dt[:, None]
        v_mid = (self.vel[i:j]+self.vel[i+1:j+1])*.5
        jerk = np.diff(self.acc[section], axis=0)/dt[:, None]
        # Compare integrated truth velocity and independent object displacement
        # over full 0.5 s windows. Finite-difference spikes from uneven RPC
        # spacing alone are a poor test of a missing displacement.
        integrated = np.vstack((np.zeros(3), np.cumsum(v_mid*dt[:, None], axis=0)))
        t = self.sim[section]
        finish = np.searchsorted(t, t+int(DWELL*NS))
        start = np.flatnonzero(finish < len(t))
        finish = finish[start]
        residual = norm((integrated[finish]-integrated[start]) -
                        (self.pos[i+finish]-self.pos[i+start]))
        out["motion_conflicts"] = [
            dict(start_ns=int(t[start[a]]), end_ns=int(t[finish[b]]),
                 max_residual_m=float(residual[a:b+1].max()))
            for a, b in runs(residual > .12)]
        if np.any(residual > .12):
            out["errors"].append("position_velocity_conflict")
        out["metrics"].update(
            flight_s=(self.end-self.begin)/NS, path_m=float(self.path[j]-self.path[i]),
            speed_mps=stats(self.speed[section]), acceleration_mps2=stats(norm(self.acc[section])),
            jerk_mps3=stats(norm(jerk)), position_speed_mps=stats(norm(pos_v)),
            displacement_residual_m=stats(residual),
            velocity_crosscheck_mps=stats(norm(pos_v-v_mid)),
            derived_acceleration_mps2=stats(norm(np.diff(self.vel[section], axis=0))/dt))
        registered = events_of(events, "registered")
        if len(registered) != 1:
            out["errors"].append("missing_registration")
            return
        rotation = array(registered[0]["transform"])
        translation = array(registered[0]["translation"])
        if (rotation.shape != (3, 3) or translation.ndim != 1 or
                not np.allclose(rotation, np.eye(3), atol=1.e-6)):
            raise ValueError("registration")
        estimated = self.local @ rotation.T + translation
        out["metrics"]["estimator_error_m"] = stats(norm(estimated-self.pos))

    def at(self, wall):
        if not self.s[0]-MAX_GAP <= wall <= self.s[-1]+MAX_GAP:
            raise ValueError("event outside recording")
        idx = int(np.searchsorted(self.s, wall))
        return min(max(self.first, idx), len(self.s)-1)

    def visit(self, route, events, out):
        """Score ordered world gates from truth samples. A superseded goal earns no visit."""
        start = array(route["start_enu"])
        goals = route["vertices"]
        after = self.first
        if route["kind"] == "video":
            begin=one(events,"flight_begin")
            target=one(events,"demo_observation")
            if (goals or target["s"]>=begin["s"] or
                    digest([target["goal"]])!=digest(begin["vertices"])):
                raise ValueError("unverified observation vertex")
            goals=begin["vertices"]
        if route["kind"] == "dynamic":
            after = self.at(number(one(events, "rolling_retarget")["s"]))
            goals = route["retarget_route"]
        points = array(goals)
        radius = number(route["gate_m"])
        if points.ndim != 2 or start.ndim != 1 or radius <= 0.:
            raise ValueError("invalid gates")
        out["metrics"]["start_error_m"] = math.dist(start, self.pos[self.first])
        if out["metrics"]["start_error_m"] > ARRIVAL:
            out["errors"].append("start_mismatch")
        gates = []
        for n, point in enumerate(points):
            gate = ARRIVAL if n == len(points)-1 else radius
            gaps = norm(self.pos[after:self.last+1]-point)
            inside = np.flatnonzero(gaps <= gate)
            hit = int(after+inside[0]) if len(inside) else None
            gates.append(dict(point=point.tolist(), gate_m=gate,
                              closest_m=float(gaps.min()) if gaps.size else None,
                              sim_ns=int(self.sim[hit]) if hit is not None else None))
            if hit is None:
                break
            after = hit+1
        out["gates"] = gates
        hit_all = len(gates) == len(points) and gates[-1]["sim_ns"] is not None
        final = norm(self.pos-points[-1])
        out["metrics"]["final_error_m"] = float(final[-1])
        out["metrics"]["at_end_error_m"] = float(final[self.last])
        outside = np.flatnonzero(final > ARRIVAL)
        terminal = max(after-1, int(outside[-1])+1 if outside.size else 0) if hit_all else len(final)
        if not route.get("fault"):
            if not hit_all:
                out["errors"].append("missed_gate")
            if final[-1] > ARRIVAL:
                out["errors"].append("outside_endpoint")
            last_fast = np.flatnonzero(self.speed >= SPEED)
            stable = max(terminal, int(last_fast[-1])+1 if last_fast.size else 0)
            stable_s = (int(self.sim[-1])-int(self.sim[stable]))/NS if stable < len(final) else 0.
            out["metrics"]["settled_s"] = stable_s
            if stable_s < DWELL:
                out["errors"].append("unsettled_endpoint")
        if route["kind"] == "straight" and terminal < len(final):
            departure = np.flatnonzero((self.speed >= SPEED) & (self.sim >= self.begin))
            if departure.size and departure[0] < terminal:
                first = int(departure[0])
                d = points[-1]-start
                along = float((self.pos[terminal]-self.pos[first]) @ d)
                out["metrics"]["straight_effective_mps"] = along / max(1e-9, float(norm(d))) / float(
                    self.t[terminal]-self.t[first])
        return terminal

    def stops(self, terminal, route, events, out):
        """Only the contiguous departure and terminal intervals are regular exemptions."""
        idx = np.arange(len(self.t))
        active = (idx >= self.first) & (idx <= self.last)
        if not np.any(active & (self.speed >= SPEED)):
            out["errors"].append("no_departure")
        phase = np.full(len(self.t), "cruise", dtype="<U16")
        phase[self.last+1:] = "post_hold"
        moving = np.flatnonzero(active & (self.speed >= SPEED))
        phase[:int(moving[0]) if moving.size else self.last+1] = "departure"
        phase[terminal:] = "terminal"
        if route.get("fault"):
            brake = events_of(events, "rolling_brake")
            if brake:
                phase[self.at(brake[0]["s"]):] = "fault"
                recovery = events_of(events, "rolling_recovery")
                if recovery:
                    phase[self.at(recovery[0]["s"]):] = "cruise"
                    phase[terminal:] = "terminal"
        context = [e for e in events if e["event"] in (
            "rolling_request", "rolling_cancel", "rolling_inject", "rolling_brake", "rolling_recovery",
            "rolling_retarget", "rolling_handover", "settled_leg", "map_reset", "local_goal", "replan")]
        stops = []
        for label in ("departure", "terminal", "fault", "cruise", "post_hold"):
            for i, j in runs((self.speed < SPEED) & (phase == label) & (idx >= self.first)):
                elapsed = int(self.sim[j])-int(self.sim[i])
                stops.append(dict(phase=label, start_ns=int(self.sim[i]), end_ns=int(self.sim[j]),
                                  duration_s=elapsed/NS, qualifies=elapsed >= int(DWELL*NS),
                                  minimum_mps=float(self.speed[i:j+1].min()),
                                  position=self.pos[i].tolist(), progress_m=float(self.path[i]-self.path[self.first]),
                                  nearby=[dict(event=e["event"], s=e["s"], goal=e.get("goal"),
                                               reason=e.get("reason")) for e in context
                                          if self.s[i]-.5 <= e["s"] <= self.s[j]+.5]))
        out["stops"] = sorted(stops, key=lambda r: r["start_ns"])
        counts = {}
        cruise = (phase == "cruise") & (idx >= self.first)
        for threshold in (.05, .10, .15):
            intervals = runs(cruise & (self.speed < threshold))
            for duration in (.25, .5, 1.):
                counts["%.2f@%.2f" % (threshold, duration)] = sum(
                    int(self.sim[j])-int(self.sim[i]) >= int(duration*NS) for i, j in intervals)
        out["stop_sensitivity"] = counts
        if self.covered:
            out["cruise_stops"] = counts["0.10@0.50"]
        out["metrics"]["cruise_low_s"] = sum(s["duration_s"] for s in stops if s["phase"] == "cruise")
        if self.covered and out["metrics"]["path_m"] > 0.:
            out["metrics"]["stops_per_100m"] = 100*out["cruise_stops"]/out["metrics"]["path_m"]
        # Secondary check on actual position increments, including both bracketing samples.
        dv = norm(np.diff(self.pos, axis=0))/np.diff(self.t)
        secondary = [(i, j+1) for i, j in runs(cruise[:-1] & cruise[1:] & (dv < SPEED))
                     if int(self.sim[j+1])-int(self.sim[i]) >= int(DWELL*NS)]
        out["metrics"]["position_cruise_stops"] = len(secondary)
        out["position_stops"] = []
        for i, j in secondary:
            conflict = bool(np.all(self.speed[i:j+1] >= SPEED))
            out["position_stops"].append(dict(start_ns=int(self.sim[i]), end_ns=int(self.sim[j]),
                                               duration_s=float(self.t[j]-self.t[i]), conflict=conflict))
            if conflict:
                out["errors"].append("contradictory_stop")

    def intervention(self, route, mode, events, commands, out):
        fault = route.get("fault")
        expected = "retarget" if route["kind"] == "dynamic" else fault
        injections = events_of(events, "rolling_inject")
        if not expected:
            if injections or route["kind"] == "fault":
                out["errors"].append("unexpected_intervention")
            return
        if len(injections) != 1 or injections[0]["kind"] != expected:
            out["errors"].append("missing_intervention")
            return
        event, = injections
        i = self.at(event["s"])
        detail = dict(kind=expected, trigger_m=number(route["trigger_m"]),
                      distance_m=number(event["distance_m"]), speed_mps=float(self.speed[i]),
                      estimated_travel_m=float(self.local_path[i]-self.local_path[self.first]),
                      sim_ns=int(self.sim[i]), goal=event["goal"])
        out["intervention"] = detail
        if abs(detail["distance_m"]-detail["estimated_travel_m"]) > .4:
            out["errors"].append("trigger_travel_mismatch")
        old = [c for c in commands if c["goal"] == event["goal"]]
        if (not old or event["trajectory"] is None or detail["speed_mps"] < SPEED or
                detail["distance_m"] < detail["trigger_m"] or
                not any(c["sent_s"] <= event["s"] for c in old)):
            out["errors"].append("not_triggered_in_motion")
        if old:
            detail["last_old_ms_from_trigger"] = (old[-1]["sent_s"]-event["s"])*1000
        if not any(e["goal"] == event["goal"] and e["trajectory"] == event["trajectory"] and
                   e["s"] <= event["s"] and e["emergency"] is False for e in events_of(events, "raw_spline")):
            out["errors"].append("unmatched_injection")
        if expected == "retarget":
            change = one(events, "rolling_retarget")
            new = [c for c in commands if c["generation"] == change["generation"]]
            if (not new or change["retired_goal"] != event["goal"] or
                    not event["s"] <= change["s"] <= self.end_wall or
                    change["generation"] != event["generation"]+1 or
                    change["route"] != route["retarget_route"] or
                    new[0]["goal"] <= event["goal"] or new[0]["sent_s"] < change["s"] or
                    any(c["sent_s"] > change["s"] for c in old)):
                out["errors"].append("invalid_retarget")
            if new:
                detail["first_new_ms"] = (new[0]["sent_s"]-event["s"])*1000
            return
        response = out["fault_response"] = dict(kind=expected, verified=False)
        brakes = [e for e in events_of(events, "rolling_brake") if e["s"] >= event["s"]]
        stopped = [e for e in events_of(events, "rolling_stopped") if e["s"] >= event["s"]]
        if not brakes or not stopped or events_of(events, "rolling_stop_unverified"):
            out["errors"].append("unverified_brake")
            return
        b, stop = brakes[0], stopped[0]
        brake_i = self.at(b["s"])
        if (b["reason"] not in FAULT_REASONS.get(fault, ()) or
                not b["s"] <= stop["s"] <= self.end_wall or
                stop["reason"] != b["reason"] or
                any(e[k] != event[k] for e in (b, stop) for k in ("goal", "generation", "mode"))):
            out["errors"].append("unobserved_fault")
        holds = [e for e in events_of(events, "velocity_command")
                 if e["holding"] is True and b["s"] <= e["sent_s"] <= stop["s"]]
        if not holds or float(norm(array(stop["velocity"]))) >= SPEED:
            out["errors"].append("no_brake_command")
        if fault in DROPS:
            drops, restores = events_of(events, "rolling_drop"), events_of(events, "rolling_restore")
            if not (len(drops) == len(restores) == 1 and
                    all(e.get("kind") == fault and e.get("goal") == event["goal"] for e in drops+restores) and
                    event["s"] <= drops[0]["s"] <= b["s"] <= restores[0]["s"] <= stop["s"] and
                    type(restores[0].get("dropped")) is int and restores[0]["dropped"] > 0):
                out["errors"].append("no_drop_receipt")
        if b["reason"] == "emergency_stop" and not any(e.get("emergency") is True and
                e["goal"] == event["goal"] and event["s"] <= e["s"] <= b["s"]
                for e in events_of(events, "raw_spline")):
            out["errors"].append("missing_emergency_packet")
        if fault == "cancel" and b["reason"] != "cancelled":
            out["errors"].append("missing_cancellation")
        # E0 has no rolling_cancel marker. Its real through_goal_id publication
        # precedes rolling_brake, which still fences all old-generation commands.
        if mode != "E0" and not any(e["goal"] == event["goal"] and event["s"] <= e["s"] <= b["s"]
                                   for e in events_of(events, "rolling_cancel")):
            out["errors"].append("missing_revoke")
        if any(c["sent_s"] > b["s"] for c in old):
            out["errors"].append("retired_command")
        fresh = [c for c in commands if c["sent_s"] > b["s"]]
        recovery = events_of(events, "rolling_recovery")
        if (bool(fresh) != bool(recovery) or bool(fresh) != one(events, "flight_end")["completed"] or
                (not fresh and out["reason"] != b["reason"]) or
                any(e["goal"] != event["goal"] or e["reason"] != b["reason"] for e in recovery)):
            out["errors"].append("recovery_mismatch")
        if fresh and (mode != "E2" or fault in ("cancel", "emergency_stop", "planner_stall") or
                      len(recovery) != 1 or not stop["s"] <= recovery[0]["s"] <= fresh[0]["sent_s"] or
                      any(c["goal"] <= event["goal"] for c in fresh)):
            out["errors"].append("unauthorized_recovery")
        response.update(reason=b["reason"], recovered=bool(fresh),
                        brake_wall_ms=(b["s"]-event["s"])*1000,
                        brake_sim_s=float(self.t[brake_i]-self.t[i]))
        last = self.at(fresh[0]["sent_s"]) if fresh else len(self.t)
        windows = runs((np.arange(len(self.t)) >= brake_i) & (np.arange(len(self.t)) < last)
                       & (self.speed < SPEED))
        steady = [u for u, v in windows if int(self.sim[v])-int(self.sim[u]) >= int(DWELL*NS)]
        if not steady:
            out["errors"].append("no_measured_fault_stop")
            return
        k = steady[0]
        response.update(stop_sim_s=float(self.t[k]-self.t[i]), stop_m=float(self.path[k]-self.path[i]),
                        braking_m=float(self.path[k]-self.path[brake_i]),
                        peak_after_brake_mps=float(self.speed[brake_i:k+1].max()))


def _spline(raw):
    control = array(raw["xyz"])
    knots = np.asarray(raw["knots"], float)
    n = len(control)
    if (raw["degree"] != 3 or control.ndim != 2 or not 4 <= n <= 256 or knots.shape != (n+4,) or
            not np.isfinite(knots).all() or np.any(np.diff(knots) < 0) or
            not .01 <= knots[n]-knots[3] <= 25.):
        raise ValueError("malformed spline")
    stamp(raw["start_ns"])
    return control, knots


def _pva(raw, ns):
    """Independently evaluate cubic endpoint derivatives on the original knot vector."""
    q, knots = _spline(raw)
    t = knots[3]+(ns-raw["start_ns"])/NS
    if t < knots[3] or t > knots[-4]:
        raise ValueError("no spline overlap")
    result = []
    for d in (3, 2, 1):
        j = min(len(q)-1, int(np.searchsorted(knots, t, side="right"))-1)
        v = q[j-d:j+1]
        for level in range(1, d+1):
            k = np.arange(j-d+level, j+1)
            alpha = ((t-knots[k])/(knots[k+d-level+1]-knots[k]))[:, None]
            v = (1-alpha)*v[:-1] + alpha*v[1:]
        result.append(v[0])
        if d > 1:
            span = knots[d+1:-1]-knots[1:-d-1]
            q = d*np.diff(q, axis=0)/span[:, None]
            knots = knots[1:-1]
    return np.array(result)


def _timings(events, out):
    # Solver timings are meaningful even when the map rejects both attempts
    # before the first motion RPC. Do not condition latency on flight success.
    plans = events_of(events, "plan")
    solves = events_of(events, "rolling_plan")
    timings = dict(plan_ms=[number(e["ms"]) for e in plans],
                   failed_plan_ms=[number(e["ms"]) for e in plans if e["ok"] is False],
                   solver_ms=[number(e["ms"]) for e in solves],
                   failed_solver_ms=[number(e["ms"]) for e in solves if e["ok"] is False])
    if any(n < 0 for values in timings.values() for n in values):
        out["errors"].append("negative_latency")
    out["timings"] = timings
    out["metrics"].update({k: stats(v) for k, v in timings.items()})
    out["plans"] = len(plans)
    out["solves"] = len(solves)


def _command_timings(commands, requests, first, out):
    arrival = {}
    for c in commands:
        arrival.setdefault(c["goal"], c["sent_s"])
    segments = list(first.values())
    timings = dict(first_command_ms=[1000*(at-requests[g]["s"]) for g, at in arrival.items()],
                   switch_ms=[1000*(b["sent_s"]-a["sent_s"]) for a,b in zip(segments, segments[1:])
                              if a["goal"] == b["goal"]],
                   goal_switch_ms=[1000*(b["sent_s"]-a["sent_s"]) for a,b in zip(segments, segments[1:])
                                   if a["goal"] != b["goal"]],
                   command_ms=[1000*(b["sent_s"]-a["sent_s"]) for a,b in zip(commands, commands[1:])
                               if b["goal"] == a["goal"]])
    if any(n < 0 for values in timings.values() for n in values):
        out["errors"].append("negative_latency")
    out["timings"].update(timings)
    out["metrics"].update({k: stats(v) for k, v in timings.items()})


def stream(events, mode, trace, out):
    """Inspect the continuous RPC stream, including command-free turns and brakes."""
    sent = sorted(events_of(events, "velocity_command"), key=lambda c: number(c["sent_s"]))
    command, gaps, idle, rpc = [], [], [], []
    ros_relative = (trace.ros-trace.ros[0])/NS
    last = finished = trace.wall
    for c in sent:
        at, delay = number(c["sent_s"]), number(c["rpc_s"])
        gaps.append(at-last)
        idle.append(at-finished)
        rpc.append(delay)
        speed = float(norm(array(c["command"])))
        if (type(c["holding"]) is not bool or c["mode"] != mode or delay <= 0. or
                c["s"]+1.e-5 < at+delay or at < finished-1.e-5 or at > trace.end_wall+1.e-5 or
                abs((stamp(c["ros_ns"])-int(trace.ros[0]))/NS-
                    np.interp(at, trace.ros_s, ros_relative)) > MAX_GAP):
            out["errors"].append("invalid_command")
        if speed > (.241 if c["holding"] else .651):
            out["errors"].append("command_limit")
        if c["holding"]:
            if c["goal"] is not None or c["trajectory"] is not None:
                out["errors"].append("command_lease_expired")
        else:
            command.append(c)
        last, finished = at, at+delay
    gaps.append(trace.end_wall-last)
    idle.append(max(0., trace.end_wall-finished))
    out["metrics"].update(dispatch_gap_s=stats(gaps), rpc_idle_s=stats(idle), rpc_duration_s=stats(rpc))
    out["hold_count"] = len(sent)-len(command)
    if not sent or max(gaps) > MAX_GAP or max(idle) > MAX_RPC_IDLE:
        out["errors"].append("command_gap")
    # Holding RPCs during a turn are normal, but cannot substitute for a
    # continuous set of actual tracking commands for the same active goal.
    if any(b["goal"] == a["goal"] and b["sent_s"]-a["sent_s"] > MAX_GAP
           for a, b in zip(command, command[1:])):
        out["errors"].append("tracking_gap")
    return command


def authority(route, mode, events, commands, trace, out):
    """Require a real request, matching raw curve, acceptance and dispatched command."""
    errors = out["errors"]
    requests = {}
    resets = events_of(events, "map_reset")
    configs = events_of(events, "map_config")
    registration = one(events, "registered")
    session_by_map = {}
    mission = None
    original = one(events, "flight_begin")["vertices"]
    local = events_of(events, "local_goal")
    for e in events_of(events, "rolling_request"):
        g = e["goal"]
        if (type(g) is not int or g != len(requests)+1 or e["mode"] != mode or
                not trace.wall <= e["s"] <= trace.end_wall or
                any(not isinstance(e[k], str) or not e[k] for k in ("mission", "planner", "gateway"))):
            raise ValueError("request order")
        mission = mission or e["mission"]
        reset = [r for r in resets if r["s"] <= e["s"]][-1]
        session = e["gateway"], e["planner"]
        current = [c for c in configs if reset["s"] <= c["s"] <= e["s"]]
        if current:
            bound = current[-1]["session"]
            if session != (bound["gateway_session_id"], bound["planner_session_id"]):
                raise ValueError("wrong map session")
        else:
            raise ValueError("unbound map session")
        if (mission != e["mission"] or session_by_map.setdefault(reset["s"], session) != session or
                len(set(session_by_map.values())) != len(session_by_map)):
            raise ValueError("session changed")
        origin = array(registration["translation"])+array(reset["local_origin"])
        if math.dist(array(e["local_goal"])+origin, e["target"]) > 1.e-5:
            errors.append("request_frame")
        active = route["kind"] == "dynamic" and e["s"] >= one(events, "rolling_retarget")["s"]
        points = route["retarget_route"] if active else original
        if type(e["generation"]) is not int or e["generation"] != 1+int(active):
            errors.append("request_generation")
        if mode == "E0":
            leg = [leg for leg in local if leg["s"] <= e["s"]][-1]
            if leg["generation"] != e["generation"] or math.dist(leg["goal"], e["target"]) > 1.e-5:
                errors.append("invalid_e0_segment")
            aim = leg["destination"]
        else:
            aim = e["target"]
        if not any(math.dist(aim, p) <= 1.e-5 for p in points):
            errors.append("wrong_planner_target")
        requests[g] = e
    if not requests or not commands:
        errors.append("missing_execution")
        return
    if mode == "E0":
        if not local or any(math.dist(e["start"], e["goal"]) > 2.40001 for e in local):
            errors.append("invalid_e0_segment")
    tagged = {"rolling_plan", "rolling_accept", "rolling_reference", "rolling_handover",
              "rolling_recovery", "rolling_cancel", "raw_spline"}
    for e in events:
        if e["event"] in tagged:
            request = requests[e["goal"]]
            if (e["s"] < request["s"] or
                    any(e[k] != request[k] or type(e[k]) is not type(request[k]) for k in REQUEST_KEYS)):
                raise ValueError("planner identity")
    raw = {}
    for e in events_of(events, "raw_spline"):
        if e["emergency"] is True:
            continue
        key = e["goal"], e["trajectory"]
        if key in raw or e["emergency"] is not False:
            raise ValueError("spline identity")
        _spline(e)
        raw[key] = e
    accepts = events_of(events, "spline" if mode == "E0" else "rolling_accept")
    plans = [e for e in events_of(events, "rolling_plan") if e["ok"] is True]
    cancels = events_of(events, "rolling_cancel")
    accepted = {(e["goal"], e["trajectory"]): e for e in accepts}
    solved = {(e["goal"], e["trajectory"]): e for e in plans}
    revoked = {e["goal"]: e["s"] for e in cancels}
    planned = {e["goal"] for e in events_of(events, "plan") if e["ok"] is True}
    if len(accepted) != len(accepts) or len(solved) != len(plans) or len(revoked) != len(cancels):
        errors.append("duplicate_authority")
    if mode != "E0" and set(revoked) != set(requests):
        errors.append("missing_revoke")
    for key, accept in accepted.items():
        if (key not in raw or key[0] not in planned or
                not raw[key]["s"] <= accept["s"] <= revoked.get(key[0], math.inf) or
                (mode == "E0" and abs(number(accept["stamp"])-raw[key]["start_ns"]/NS) > 1.e-5)):
            errors.append("acceptance_mismatch")
    if any(e["goal"] != max(requests) for e in events_of(events, "rolling_complete")):
        errors.append("incomplete_authority")
    references = defaultdict(list)
    for e in events_of(events, "rolling_reference"):
        references[(e["goal"], e["trajectory"], tuple(e["command"]))].append(stamp(e["ros_ns"]))
    first = {}
    previous = (0, 0)
    errors_truth, errors_estimate, dispatch_delay = [], [], []
    for c in commands:
        g, tid = key = c["goal"], c["trajectory"]
        t = number(c["sent_s"])
        if (key < previous or key not in raw or key not in accepted or
                c["generation"] != requests[g]["generation"] or c["mode"] != mode or
                t < accepted[key]["s"]-1.e-5 or t > revoked.get(g, math.inf)+1.e-5 or
                number(c["s"]) < t-1.e-5 or float(norm(array(c["command"]))) > .651):
            errors.append("unauthorized_command")
            return
        if mode != "E0" and key not in solved:
            errors.append("missing_solver_receipt")
            return
        when = stamp(c["ros_ns"])
        if mode != "E0":
            # More than one reference may be produced during a single RPC.
            # Match by actual command, goal, curve and lease in ROS time.
            candidates = references[(g, tid, tuple(c["command"]))]
            latencies = [(when-s)/1.e6 for s in candidates if s <= when]
            if not latencies or min(latencies) > 350.:
                errors.append("command_reference_mismatch")
                return
            dispatch_delay.append(min(latencies))
        # Independently reconstruct the world reference at dispatch time.
        # A final issued RPC can live slightly past its last spline knot.
        knots = raw[key]["knots"]
        end_ns = raw[key]["start_ns"]+int((knots[-4]-knots[3])*NS)
        if not raw[key]["start_ns"] <= when <= end_ns+220_000_000:
            errors.append("expired_command")
            return
        origin = array(requests[g]["target"])-array(requests[g]["local_goal"])
        point = _pva(raw[key], min(when, end_ns))[0]+origin
        truth = [np.interp(t, trace.s, axis) for axis in trace.pos.T]
        errors_truth.append(math.dist(point, truth))
        errors_estimate.append(math.dist(point, array(c["position"])))
        first.setdefault(key, c)
        previous = key
    if not any(float(norm(array(c["command"]))) >= SPEED for c in commands):
        errors.append("no_motion_command")
    if not route.get("fault") and len(events_of(events, "rolling_complete")) != 1:
        errors.append("missing_completion")
    if not events_of(events, "plan"):
        errors.append("missing_plan_timing")
    _command_timings(commands, requests, first, out)
    out["metrics"].update(truth_tracking_m=stats(errors_truth), estimate_tracking_m=stats(errors_estimate),
                          reference_to_command_ms=stats(dispatch_delay))
    out["executed_splines"] = len(first)
    out["request_count"] = len(requests)
    out["command_count"] = len(commands)
    joins = []
    keys = list(first)
    for old, new in zip(keys, keys[1:]):
        if old[0] != new[0]:
            continue
        old_curve, new_curve, cmd = raw[old], raw[new], first[new]
        t = new_curve["start_ns"]
        delta = norm(_pva(old_curve, t)-_pva(new_curve, t))
        speed = float(trace.speed[trace.at(cmd["sent_s"])])
        duration = old_curve["knots"][-4]-old_curve["knots"][3]
        remaining = duration - (stamp(cmd["ros_ns"])-old_curve["start_ns"])/NS
        joins.append(dict(goal=new[0], previous=old[1], trajectory=new[1], truth_mps=speed,
                          position_m=float(delta[0]), velocity_mps=float(delta[1]),
                          acceleration_mps2=float(delta[2]), exact_c2=bool(delta.max() < 1.e-4),
                          remaining_s=remaining, moving=speed >= SPEED and remaining > 0.,
                          dispatch_ms=(cmd["ros_ns"]-t)/1.e6))
    out["handover"] = joins
    out["moving_replans"] = sum(j["moving"] for j in joins)
    if (mode != "E0" and route["kind"] in ("straight","video") and
            math.dist(route["start_enu"], one(events,"flight_begin")["vertices"][-1]) > 3.5
            and not out["moving_replans"]):
        errors.append("missing_moving_replan")


def score(route, mode, folder):
    """Return a JSON-safe row, preserving failed attempts and incomplete evidence."""
    if mode not in MODES:
        raise ValueError("unknown mode")
    folder = Path(folder)
    out = dict(route_id=route["id"], kind=route["kind"], split=route["split"], mode=mode,
               route_sha=digest(route), errors=[], metrics={}, files={}, cruise_stops=None,
               collision=None, stops=[], completed=False, passed=False, fault_response=None,
               fault=route.get("fault"))
    err = out["errors"]
    attempt = read(folder, "attempt.json", out)
    events = read(folder, "events.jsonl", out, True)
    rows = read(folder, "trajectory.jsonl", out, True)
    processes = read(folder, "processes.jsonl", out, True)
    for name in ("reason", "stage", "run_id", "manifest_sha", "config_sha", "build_sha"):
        value = attempt.get(name)
        out[name] = value if isinstance(value, str) and value else None
        if not out[name]:
            err.append("missing_"+name)
    out["started_ns"] = attempt.get("started_ns")
    out["ended_ns"] = attempt.get("ended_ns")
    if attempt.get("start_ok") is not True:
        err.append("startup_failed")
    for check, args in ((provenance, (route, mode, folder, attempt, processes, out)),
                        (launch_receipts, (route, mode, attempt, events, out)),
                        (_timings, (events, out))):
        try:
            check(*args)
        except INVALID as exc:
            err.append(check.__name__+":"+str(exc)[:120])
    has_native=any(isinstance(e,dict) and e.get("event") in ("boot_sample","timesync_arm")
                   for e in events)
    if route["split"]!="D" or "native_clock" in attempt or has_native:
        from .verify_boot import verify
        if ("native_clock" in attempt or route["split"]!="D") and (
                attempt.get("native_clock")!="passthrough_epoch_uint32_ms"):
            err.append("invalid_clock_profile")
        else:
            try:
                out["native_clock"]=verify(folder,min_age_ms=15)
            except INVALID:
                err.append("unverified_clock")
    out["run_verified"] = all(e == "execution_failed" for e in err)
    if route["kind"] in ("detour", "forest", "unknown"):
        from .evidence import bound_receipt
        proof = read(folder, "evidence.json", out)
        field = "unknown_verified" if route["kind"] == "unknown" else "obstacle_verified"
        if proof.get(field) is not True or not bound_receipt(folder, route, mode, proof):
            err.append(field+"_missing")
    contact = [r for r in rows if r.get("collision") is True]
    if contact:
        out["collision"] = True
        out["first_collision"] = {name: contact[0].get(name) for name in ("collision_ns", "object", "sim_ns", "ned")}
        err.append("collision")
    collision_ok = bool(rows) and all(type(r.get("collision")) is bool and
        type(r.get("collision_ns")) is int and isinstance(r.get("object"), str) for r in rows)
    if not collision_ok:
        err.append("collision_data_missing")
    try:
        with np.errstate(all="raise"):
            times = [number(row["s"]) for row in events]
            if times != sorted(times):
                err.append("event_order")
            if route["kind"] == "video" or attempt.get("stage") == "video":
                out["video_final_bound_ns"] = video_close(
                    route, attempt, events, rows, read(folder, "frames.jsonl", out, True))
            elif events_of(events, "video_end"):
                raise ValueError("unexpected video marker")
            trace = Trace(rows, events, out)
            if (not contact and collision_ok and trace.covered and
                    "malformed_trajectory.jsonl" not in err):
                out["collision"] = False
            finish = events_of(events, "rolling_complete") or [one(events, "flight_end")]
            elapsed = number(finish[-1]["s"])-trace.wall
            out["metrics"]["wall_s"] = elapsed
            if elapsed < 0 or elapsed > number(route["timeout_s"]):
                err.append("timeout")
            terminal = trace.visit(route, events, out)
            trace.stops(terminal, route, events, out)
            commands = stream(events, mode, trace, out)
            trace.intervention(route, mode, events, commands, out)
            authority(route, mode, events, commands, trace, out)
    except INVALID as exc:
        err.append("invalid_evidence:"+str(exc)[:120])
    if any(k in err for k in ("malformed_trajectory.jsonl", "position_velocity_conflict", "contradictory_stop")):
        out["velocity_only_cruise_stops"] = out["cruise_stops"]
        out["cruise_stops"] = None
    out["errors"] = list(dict.fromkeys(err))
    verified = not err and out["collision"] is False
    if route.get("fault"):
        if out["fault_response"] is not None:
            out["fault_response"]["verified"] = verified
            out["passed"] = verified
    else:
        out["completed"] = verified
        out["passed"] = verified and out["cruise_stops"] == 0
    return out


def geometry_key(route):
    """Only measured route geometry distinguishes two formal opportunities."""
    paths = [route["start_enu"], route["vertices"]]
    if route.get("retarget_route") and route["retarget_route"] != route["vertices"]:
        paths.append(route["retarget_route"])
    # Normalize integer inputs and negative zero before hashing.
    return digest([(np.round(array(p), 2)+0.).tolist() for p in paths])


def _group(routes, mode, scores, manifest_sha, ambiguous, reused):
    regular = [r for r in routes if not r.get("fault") and r["kind"] not in ("fault", "video")]
    faults = [r for r in routes if r.get("fault") or r["kind"] == "fault"]
    missing, incompatible, invalid, rows = [], [], [], []
    den = Counter(r["kind"] for r in regular)
    completed = Counter()
    build = set()
    sensors, maps = set(), set()
    for route in regular:
        key = route["id"]
        row = scores.get((key, mode))
        if row is None:
            missing.append(key)
            continue
        rows.append(row)
        if row.get("build_sha"):
            build.add(row["build_sha"])
        sensors.add(row.get("sensor_sha"))
        maps.add(row.get("map_sha"))
        if (row.get("route_sha") != digest(route) or row.get("manifest_sha") != manifest_sha or
                row.get("split") != route["split"] or row.get("kind") != route["kind"] or
                row.get("run_verified") is not True or (key, mode) in ambiguous or
                row.get("run_id") in reused or not all(sha256_string(row.get(k)) for k in
                    ("build_sha", "config_sha", "sensor_sha", "map_sha"))):
            incompatible.append(key)
        elif row.get("completed") is True:
            completed[route["kind"]] += 1
        else:
            invalid.append(key)
    n, k = len(regular), sum(completed.values())
    hits = [r["route_id"] for r in rows if r["collision"] is True]
    stopped = sum(r["cruise_stops"] or 0 for r in rows)
    incomplete = [r["route_id"] for r in rows if r["collision"] is None or r["cruise_stops"] is None]
    evidence_ok = not (incompatible or missing or incomplete) and len(build) == len(sensors) == len(maps) == 1
    conditions = n > 0 and 100*k >= 95*n and not hits and not stopped and evidence_ok
    independent = {geometry_key(r) for r in regular}
    formal = routes[0]["split"] in ("H", "holdout") and len(independent) >= 20 and KINDS <= set(den)
    fault_pass = []
    for route in faults:
        row = scores.get((route["id"], mode))
        if (row and row.get("passed") is True and row.get("manifest_sha") == manifest_sha and
                row.get("route_sha") == digest(route) and row.get("run_verified") is True and
                row.get("kind") == "fault" and row.get("fault") == route["fault"] and
                (row.get("fault_response") or {}).get("verified") is True and
                (route["id"], mode) not in ambiguous and row.get("run_id") not in reused and
                (not regular or row["build_sha"] in build and row["sensor_sha"] in sensors and row["map_sha"] in maps)):
            fault_pass.append(route["id"])
    fault_ok = bool(faults) and len(fault_pass) == len(faults)
    pool = defaultdict(list)
    for r in rows:
        for key, values in r.get("timings", {}).items():
            pool[key].extend(values)
    metrics = {k: stats(values) for k, values in pool.items()}
    for key in ("flight_s", "wall_s", "path_m", "straight_effective_mps", "final_error_m"):
        metrics[key] = stats([r["metrics"][key] for r in rows if key in r["metrics"]])
    return dict(planned=n, completed=k, completion_rate=k/n if n else None,
                by_kind={name: dict(planned=den[name], completed=completed[name]) for name in sorted(den)},
                distinct_routes=len(independent), collision_ids=hits,
                collisions=len(hits) if not (missing or incomplete) else None,
                cruise_stops=stopped if not (missing or incomplete) else None,
                observed_collisions=len(hits), observed_cruise_stops=stopped,
                missing=missing, failed=invalid, incompatible=incompatible, indeterminate=incomplete,
                builds=sorted(build), complete_safety_coverage=evidence_ok,
                fault_planned=len(faults), fault_verified=len(fault_pass), fault_verified_ids=fault_pass,
                fault_unverified=[r["id"] for r in faults if r["id"] not in fault_pass], faults_passed=fault_ok,
                metrics=metrics, meets_targets=conditions, formal_eligible=formal,
                routes_passed=conditions and formal, passed=conditions and formal and (not faults or fault_ok))


def summarize(manifest, records):
    """Use the frozen denominator. File names and caller order never choose the primary attempt."""
    if not isinstance(manifest, list) or not manifest:
        raise ValueError("need a nonempty frozen manifest")
    by_id = {r["id"]: r for r in manifest}
    if len(by_id) != len(manifest):
        raise ValueError("duplicate route id")
    sha = digest(manifest)
    first, duplicates, unexpected, ambiguous = {}, [], [], set()
    records = list(records)
    reused = {k for k, n in Counter(row.get("run_id") for row in records).items() if n > 1}
    def order(row):
        value = row.get("started_ns")
        return value if type(value) is int and 0 < value < 2**63 else 0
    for row in sorted(records, key=order):
        key = row["route_id"], row["mode"]
        if key[0] not in by_id or key[1] not in MODES:
            unexpected.append(row.get("run_id"))
        elif key in first:
            if order(row) == order(first[key]):
                ambiguous.add(key)
            duplicates.append(dict(route_id=key[0], mode=key[1], run_id=row.get("run_id"),
                                   selected=first[key].get("run_id")))
        else:
            first[key] = row
            if not order(row):
                ambiguous.add(key)
    splits = defaultdict(list)
    for route in manifest:
        splits[route["split"]].append(route)
    return dict(manifest_sha=sha, duplicates=duplicates, unexpected=unexpected,
                ambiguous=sorted(ambiguous), reused_run_ids=sorted(reused, key=str),
                splits={name: {mode: _group(items, mode, first, sha, ambiguous, reused) for mode in MODES}
                        for name, items in splits.items()})


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("manifest", type=Path)
    parser.add_argument("runs_root", type=Path)
    args = parser.parse_args()
    data = args.manifest.read_bytes()
    manifest = json.loads(data)
    if hashlib.sha256(data).hexdigest() != digest(manifest):
        parser.error("expected the original canonical manifest bytes")
    routes = {r["id"]: r for r in manifest}
    records, unreadable = [], []
    for path in sorted(args.runs_root.rglob("attempt.json")):
        try:
            meta = json.loads(path.read_bytes())
            record = score(routes[meta["route_id"]], meta["mode"], path.parent)
        except (OSError, *INVALID):
            unreadable.append(str(path.relative_to(args.runs_root)))
        else:
            records.append(record)
    summary = summarize(manifest, records)
    if unreadable:
        for modes in summary["splits"].values():
            for group in modes.values():
                group["passed"] = group["meets_targets"] = group["routes_passed"] = group["faults_passed"] = False
    result = dict(records=records, unreadable=unreadable, summary=summary)
    print(json.dumps(result, ensure_ascii=True, allow_nan=False, sort_keys=True))


if __name__ == "__main__":
    main()
