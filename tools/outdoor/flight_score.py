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
NS = 10**9
MAX_GAP = .4
ARRIVAL = .5
SPEED = .1
DWELL = .5
INVALID = (KeyError, ValueError, TypeError, IndexError, OverflowError, FloatingPointError)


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
    return [e for e in events if e["event"] == name]


def one(events, name):
    event, = events_of(events, name)
    return event


def _bad_constant(value):
    raise ValueError("nonfinite JSON")


def read(folder, name, out, lines=False):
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
            if not isinstance(row, dict):
                raise ValueError("not an object")
            result.append(row)
        except ValueError:
            out["errors"].append("malformed_"+name)
    if not result:
        out["errors"].append("empty_"+name)
    return result if lines else (result[0] if result else {})


class Trace:
    """Relate Journal seconds to the recorder's monotonic samples via the begin event."""
    def __init__(self, rows, events, out):
        begin, end = one(events, "flight_begin"), one(events, "flight_end")
        self.begin = stamp(begin["sim_ns"])
        self.end = stamp(end["sim_ns"])
        self.wall = number(begin["s"])
        mono = stamp(begin["mono_ns"])
        if self.end <= self.begin or stamp(end["mono_ns"]) <= mono:
            raise ValueError("invalid markers")
        self.sim = np.array([stamp(row["sim_ns"]) for row in rows], np.int64)
        monotonic = np.array([stamp(row["mono_ns"]) for row in rows], np.int64)
        ros = np.array([stamp(row["ros_ns"]) for row in rows], np.int64)
        odom = np.array([stamp(row["odom_ns"]) for row in rows], np.int64)
        read_end = np.array([stamp(row["read_end_ns"]) for row in rows], np.int64)
        if (len(rows) < 2 or any(np.any(np.diff(t) <= 0) for t in (self.sim, monotonic, ros)) or
                np.any(read_end < monotonic) or np.any(np.diff(odom) < 0)):
            raise ValueError("clock order")
        self.s = (monotonic-mono)/NS+self.wall
        self.t = (self.sim-self.begin)/NS
        self.pos = enu(array([r["ned"] for r in rows]))
        self.local = array([r["local_enu"] for r in rows])
        self.vel = enu(array([r["velocity_ned"] for r in rows]))
        self.acc = enu(array([r["acceleration_ned"] for r in rows]))
        self.speed = norm(self.vel)
        quat = array([r["quaternion_xyzw"] for r in rows], 4)
        if np.any(abs(norm(quat)-1.) > .01):
            raise ValueError("invalid orientation")
        self.path = np.r_[0., np.cumsum(norm(np.diff(self.pos, axis=0)))]
        self.local_path = np.r_[0., np.cumsum(norm(np.diff(self.local, axis=0)))]
        self.first = int(np.searchsorted(self.sim, self.begin))
        self.last = int(np.searchsorted(self.sim, self.end, side="right")-1)
        if self.last <= self.first:
            raise ValueError("empty flight window")
        dt = np.diff(self.t)
        wall_dt = np.diff(self.s)
        self.covered = (max(dt.max(), wall_dt.max(), self.t[0], self.s[0]-self.wall,
                            number(end["s"])-self.s[-1], float((read_end-monotonic).max())/NS,
                            (self.end-int(self.sim[-1]))/NS) <= MAX_GAP and
                        min(self.s[-1], end["s"]) > self.wall)
        if not self.covered:
            out["errors"].append("sample_gap")
        if np.any(ros-odom > .25*NS) or np.any(odom-ros > read_end-monotonic):
            out["errors"].append("stale_telemetry")
        out["samples"] = len(rows)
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
        out["metrics"].update(
            flight_s=(self.end-self.begin)/NS, path_m=float(self.path[j]-self.path[i]),
            speed_mps=stats(self.speed[section]), acceleration_mps2=stats(norm(self.acc[section])),
            jerk_mps3=stats(norm(jerk)), position_speed_mps=stats(norm(pos_v)),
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
        for label in ("departure", "terminal", "fault", "cruise"):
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
        out["metrics"]["position_cruise_stops"] = sum(
            int(self.sim[j+1])-int(self.sim[i]) >= int(DWELL*NS)
            for i, j in runs(cruise[:-1] & cruise[1:] & (dv < SPEED)))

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
        if expected == "retarget":
            change = one(events, "rolling_retarget")
            new = [c for c in commands if c["generation"] == change["generation"]]
            if (not new or change["retired_goal"] != event["goal"] or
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
        if b["reason"] == "injection_not_observed" or stop["s"] < b["s"]:
            out["errors"].append("unobserved_fault")
        if fault in DROPS:
            if not (any(e.get("kind") == fault and event["s"] <= e["s"] <= b["s"]
                        for e in events_of(events, "rolling_drop")) and
                    any(e.get("kind") == fault and e.get("dropped", 0) > 0
                        for e in events_of(events, "rolling_restore"))):
                out["errors"].append("no_drop_receipt")
        if fault == "emergency_stop" and not any(e.get("emergency") is True and
                e["goal"] == event["goal"] and e["s"] >= event["s"] for e in events_of(events, "raw_spline")):
            out["errors"].append("missing_emergency_packet")
        if fault == "cancel" and b["reason"] != "cancelled":
            out["errors"].append("missing_cancellation")
        # E0 has no rolling_cancel marker. Its real through_goal_id publication
        # precedes rolling_brake, which still fences all old-generation commands.
        if mode != "E0" and not any(e["goal"] == event["goal"] and e["s"] >= event["s"]
                                   for e in events_of(events, "rolling_cancel")):
            out["errors"].append("missing_revoke")
        if any(c["sent_s"] > b["s"] for c in old):
            out["errors"].append("retired_command")
        fresh = [c for c in commands if c["sent_s"] > b["s"]]
        recovery = events_of(events, "rolling_recovery")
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


def _timings(events, commands, requests, first, out):
    plans = events_of(events, "plan")
    solves = events_of(events, "rolling_plan")
    arrival = {}
    for c in commands:
        arrival.setdefault(c["goal"], c["sent_s"])
    segments = list(first.values())
    timings = dict(plan_ms=[number(e["ms"]) for e in plans],
                   failed_plan_ms=[number(e["ms"]) for e in plans if e["ok"] is False],
                   solver_ms=[number(e["ms"]) for e in solves],
                   failed_solver_ms=[number(e["ms"]) for e in solves if e["ok"] is False],
                   first_command_ms=[1000*(at-requests[g]["s"]) for g, at in arrival.items()],
                   switch_ms=[1000*(b["sent_s"]-a["sent_s"]) for a,b in zip(segments, segments[1:])
                              if a["goal"] == b["goal"]],
                   goal_switch_ms=[1000*(b["sent_s"]-a["sent_s"]) for a,b in zip(segments, segments[1:])
                                   if a["goal"] != b["goal"]],
                   command_ms=[1000*(b["sent_s"]-a["sent_s"]) for a,b in zip(commands, commands[1:])
                               if b["goal"] == a["goal"]])
    if any(n < 0 for values in timings.values() for n in values):
        out["errors"].append("negative_latency")
    out["timings"] = timings
    out["metrics"].update({k: stats(v) for k, v in timings.items()})
    out["plans"] = len(plans)
    out["solves"] = len(solves)


def authority(route, mode, events, commands, trace, out):
    """Require a real request, matching raw curve, acceptance and dispatched command."""
    errors = out["errors"]
    requests = {}
    for e in events_of(events, "rolling_request"):
        g = e["goal"]
        if (type(g) is not int or g <= max(requests, default=0) or e["mode"] != mode or
                not all(e[k] for k in ("mission", "planner", "gateway", "generation"))):
            raise ValueError("request order")
        requests[g] = e
    if not requests or not commands:
        errors.append("missing_execution")
        return
    if mode == "E0":
        local = events_of(events, "local_goal")
        if not local or any(math.dist(e["start"], e["goal"]) > 2.40001 for e in local):
            errors.append("invalid_e0_segment")
    raw = {}
    for e in events_of(events, "raw_spline"):
        if e["emergency"] is True:
            continue
        key = e["goal"], e["trajectory"]
        request = requests[e["goal"]]
        if (key in raw or e["emergency"] is not False or e["s"] < request["s"] or
                any(e[k] != request[k] for k in ("mode", "generation", "gateway", "mission", "planner"))):
            raise ValueError("spline identity")
        _spline(e)
        raw[key] = e
    accepted = {(e["goal"], e["trajectory"]): e for e in
                events_of(events, "spline" if mode == "E0" else "rolling_accept")}
    solved = {(e["goal"], e["trajectory"]): e for e in events_of(events, "rolling_plan") if e["ok"] is True}
    revoked = {e["goal"]: e["s"] for e in events_of(events, "rolling_cancel")}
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
    _timings(events, commands, requests, first, out)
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
    if (mode != "E0" and route["kind"] == "straight" and
            math.dist(route["start_enu"], route["vertices"][-1]) > 3.5 and not out["moving_replans"]):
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
        out[name] = attempt.get(name)
        if not isinstance(out[name], str) or not out[name]:
            err.append("missing_"+name)
    if attempt.get("mode") != mode or attempt.get("route_id") != route["id"]:
        err.append("attempt_identity")
    if attempt.get("start_ok") is not True:
        err.append("startup_failed")
    if not route.get("fault") and attempt.get("complete") is not True:
        err.append("execution_failed")
    roles = {p.get("role") for p in processes if type(p.get("pid")) is int and p["pid"] > 0
             and isinstance(p.get("role"), str)}
    if not {"ue", "px4", "mavros", "planner"} <= roles:
        err.append("missing_process")
    if route["kind"] in ("detour", "forest", "unknown"):
        proof = read(folder, "evidence.json", out)
        field = "unknown_verified" if route["kind"] == "unknown" else "obstacle_verified"
        if proof.get(field) is not True:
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
            sent = events_of(events, "velocity_command")
            if any(type(c.get("holding")) is not bool for c in sent):
                err.append("invalid_command")
            if any(float(norm(array(c["command"]))) > .651 for c in sent):
                err.append("command_limit")
            commands = sorted([c for c in sent if c.get("holding") is False], key=lambda c: number(c["sent_s"]))
            trace.intervention(route, mode, events, commands, out)
            authority(route, mode, events, commands, trace, out)
    except INVALID as exc:
        err.append("invalid_evidence:"+str(exc)[:120])
    if "malformed_trajectory.jsonl" in err:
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


def _group(routes, mode, scores, manifest_sha):
    regular = [r for r in routes if not r.get("fault") and r["kind"] not in ("fault", "video")]
    faults = [r for r in routes if r.get("fault") or r["kind"] == "fault"]
    missing, incompatible, invalid, rows = [], [], [], []
    den = Counter(r["kind"] for r in regular)
    completed = Counter()
    build = set()
    for route in regular:
        key = route["id"]
        row = scores.get((key, mode))
        if row is None:
            missing.append(key)
            continue
        rows.append(row)
        if row.get("build_sha"):
            build.add(row["build_sha"])
        if (row.get("route_sha") != digest(route) or row.get("manifest_sha") != manifest_sha or
                row.get("split") != route["split"] or row.get("kind") != route["kind"]):
            incompatible.append(key)
        elif row.get("completed") is True:
            completed[route["kind"]] += 1
        else:
            invalid.append(key)
    n, k = len(regular), sum(completed.values())
    hits = [r["route_id"] for r in rows if r["collision"] is True]
    stopped = sum(r["cruise_stops"] or 0 for r in rows)
    incomplete = [r["route_id"] for r in rows if r["collision"] is None or r["cruise_stops"] is None]
    evidence_ok = not (incompatible or missing or incomplete) and len(build) == 1
    conditions = n > 0 and 100*k >= 95*n and not hits and not stopped and evidence_ok
    independent = {digest([r.get(k) for k in ("start_enu", "vertices", "retarget_route",
                                                "trigger_m", "obstacle", "unknown")]) for r in regular}
    formal = routes[0]["split"] in ("H", "holdout") and len(independent) >= 20 and KINDS <= set(den)
    fault_pass = []
    for route in faults:
        row = scores.get((route["id"], mode))
        if (row and row.get("passed") is True and row.get("manifest_sha") == manifest_sha and
                row.get("route_sha") == digest(route)):
            fault_pass.append(route["id"])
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
                metrics=metrics, meets_targets=conditions, formal_eligible=formal, passed=conditions and formal)


def summarize(manifest, records):
    """Use the frozen denominator for each split. Input order is the attempt ledger order."""
    if not isinstance(manifest, list) or not manifest:
        raise ValueError("need a nonempty frozen manifest")
    by_id = {r["id"]: r for r in manifest}
    if len(by_id) != len(manifest):
        raise ValueError("duplicate route id")
    sha = digest(manifest)
    first, duplicates, unexpected = {}, [], []
    for row in records:
        key = row["route_id"], row["mode"]
        if key[0] not in by_id or key[1] not in MODES:
            unexpected.append(row.get("run_id"))
        elif key in first:
            duplicates.append(dict(route_id=key[0], mode=key[1], run_id=row.get("run_id")))
        else:
            first[key] = row
    splits = defaultdict(list)
    for route in manifest:
        splits[route["split"]].append(route)
    return dict(manifest_sha=sha, duplicates=duplicates, unexpected=unexpected,
                splits={name: {mode: _group(items, mode, first, sha) for mode in MODES}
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
                group["passed"] = group["meets_targets"] = False
    result = dict(records=records, unreadable=unreadable, summary=summary)
    print(json.dumps(result, ensure_ascii=True, allow_nan=False, sort_keys=True))


if __name__ == "__main__":
    main()
