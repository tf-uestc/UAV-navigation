"""Post-flight scene evidence from a frozen route, real trajectory and OGW1 bindings.

No ROS or simulator access. Optional output files are exclusive-create only.
"""
import argparse
from collections import Counter
from hashlib import sha256
import json
import math
from pathlib import Path

import numpy as np

from tools.outdoor import flight_score as motion
from tools.outdoor.witness import Grid, Witness


VERSION = "cabinlake-scene-v2"
STATIC_FILE = "scene-verification.json"
FILES = ("attempt.json", "route.json", "manifest.json", "settings.json", "processes.jsonl",
         "events.jsonl", "trajectory.jsonl")
KINDS = ("detour", "forest", "unknown")
NS = 10**9
FAILURES = motion.INVALID + (OSError, ArithmeticError, StopIteration)


def require(ok, message):
    if not ok:
        raise ValueError(message)


def xyz(v):
    a = motion.array(v)
    require(a.ndim == 1, "expected ENU point")
    return a


def file_sha(path):
    h = sha256()
    with path.open("rb") as source:
        for chunk in iter(lambda: source.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def hashes(folder):
    paths = sorted((folder/"witness").glob("*.ogw"))
    require(paths, "no OGW1 sessions")
    return {k: file_sha(folder/k) for k in (*FILES, *("witness/"+p.name for p in paths))}


def load(path):
    return json.loads(path.read_bytes(), parse_constant=motion._bad_constant)


def reference(route):
    return route["unknown"] if route["kind"] == "unknown" else route["obstacle"]


def verification_file(root, supplied):
    if supplied is not None:
        return Path(supplied)
    full = root/"verified-raw.json"
    return full if full.exists() else root/"compact-verification.json"


def scene_source(root, verification, route, manifest_sha):
    """Bind a static replay receipt to immutable route and private witness bytes."""
    record = load(root/"design.json")
    roster = load(root/"manifest.json")
    proofs = load(root/"witnesses.json")
    summary = load(verification)
    for key, data in (("design",record), ("manifest",roster), ("witnesses",proofs)):
        require(motion.digest(data) == summary[key+"_sha"] == file_sha(root/(key+".json")),
                "static receipt changed: "+key)
    require(record["schema"] == "cabinlake-routes-v1" and record["manifest_sha"] == manifest_sha and
            record["witnesses_sha"] == summary["witnesses_sha"] and
            record["split"] == route["split"] and len(roster) == len(proofs), "wrong static replay")
    if route["split"] != "D":
        require(record["prior_bounds"] and record["exclusions"] and not record["missing"],
                "missing holdout exclusion proof")
    detail = proofs[route["id"]]
    require(detail["patch"] in {s["patch"] for s in record["sources"]}, "wrong survey patch")
    return detail, static_binding(roster,route,detail,summary)


def static_binding(roster, route, detail, summary):
    """Only the frozen route reference may authorize the single witness in a flight."""
    require(motion.digest(roster) == summary["manifest_sha"] and summary["split"] == route["split"] and
            summary["geometry_replayed"] is True and type(summary["raw_replayed"]) is bool and
            (route["split"] == "D" or summary["raw_replayed"]) and
            [r for r in roster if r["id"] == route["id"]] == [route] and len(roster) == summary["routes"],
            "wrong static replay")
    counts = Counter(r["kind"] for r in roster)
    require(summary["by_kind"] == dict(counts) and
            all(motion.sha256_string(summary[k]) for k in ("design_sha","witnesses_sha")),
            "invalid verification summary")
    if route["split"] != "D":
        require(route["split"] == "H" and set(counts) == motion.KINDS and min(counts.values()) >= 4 and
                len({motion.geometry_key(r) for r in roster}) == len(roster), "invalid holdout panel")
    ref = reference(route)
    require(ref == (dict(id=route["id"], sha256=motion.digest(detail)) if route["kind"] in KINDS else None) and
            all(motion.digest(route[k]) == motion.digest(detail[k]) for k in
                ("id","kind","mount_z","horizon","start_enu","yaw_enu","vertices","retarget_route","trigger_m")),
            "route witness mismatch")
    return dict(verification=summary, verification_sha=motion.digest(summary), route_ref=ref,
                source_patch=detail["patch"], witness=detail)


def bound_receipt(folder, route, mode, proof):
    """Replay every field, including the static receipt sealed outside the flight verdict."""
    try:
        folder = Path(folder)
        if (route["kind"] not in KINDS or proof["schema"] != VERSION or proof["scene_verified"] is not True or
                proof["route_sha"] != motion.digest(route) or proof["mode"] != mode or
                proof["receipt_sha"] != motion.digest({k:v for k,v in proof.items() if k != "receipt_sha"})):
            return False
        # Read the independent static replay summary, never hints from the verdict.
        # The only input from the verdict is authenticated by the frozen manifest.
        detail = proof["static"]["witness"]
        require(motion.digest(detail) == reference(route)["sha256"], "unbound scene witness")
        path = folder/STATIC_FILE
        summary = load(path)
        require(motion.digest(summary) == file_sha(path), "noncanonical verification archive")
        rebuilt = evaluate(None,folder,sealed=(summary,detail))
        field = "unknown_verified" if route["kind"] == "unknown" else "obstacle_verified"
        return (rebuilt[field] is True and rebuilt["scene_verified"] is True and
                motion.digest(proof) == motion.digest(rebuilt))
    except FAILURES:
        return False


def crossing(trace, point, normal, after_ns):
    """First forward intersection of consecutive measured ENU samples."""
    ref = xyz(point)
    n = np.array(normal, float)
    require(n.shape == (2,) and abs(np.linalg.norm(n)-1.) < 1.e-4, "invalid cross section")
    n /= np.linalg.norm(n)
    along = (trace.pos[:,:2]-ref[:2]) @ n
    for i in np.flatnonzero((along[:-1] < 0.) & (along[1:] >= 0.)):
        t0, t1 = map(int, trace.sim[i:i+2])
        if t0 < trace.begin or t1 > trace.end or t1 < after_ns:
            continue
        require(0 < t1-t0 <= motion.MAX_GAP*NS, "passage trace gap")
        f = -along[i]/(along[i+1]-along[i])
        # Only the bracket duration enters floating point arithmetic.
        stamp = t0+int(round(float(f)*(t1-t0)))
        if stamp < after_ns:
            continue
        position = trace.pos[i]+f*(trace.pos[i+1]-trace.pos[i])
        require(abs(position[2]-ref[2]) <= .55, "outside measured height band")
        side = float((position[:2]-ref[:2]) @ np.array([-n[1],n[0]]))
        return dict(point=point, normal=n.tolist(), position=position.tolist(), sim_ns=stamp,
                    bracket_ns=[t0,t1], lateral_m=side, samples=[int(i),int(i+1)])
    raise ValueError("missing forward passage")


def closest_xy(trace, landmark):
    """Distance to segments, not merely the nearest recorded row."""
    pts = trace.pos[trace.first:trace.last+1,:2]
    start, delta = pts[:-1], np.diff(pts, axis=0)
    projection = np.sum((np.asarray(landmark[:2])-start)*delta, axis=1)
    fraction = np.clip(projection/np.maximum((delta**2).sum(axis=1), 1.e-15), 0., 1.)
    return float(np.linalg.norm(start+fraction[:,None]*delta-landmark[:2], axis=1).min())


def passages(route, detail, trace, commands):
    kind, geometry = route["kind"], detail["geometry"]
    result = []
    if kind == "detour":
        target = geometry["blocker"]["point"]
        hit = crossing(trace, target, geometry["normal"], trace.begin)
        hit["nearest_xy_m"] = closest_xy(trace,target)
        require(abs(hit["lateral_m"]) >= .4 and hit["nearest_xy_m"] >= .35, "no horizontal bypass")
        result.append(dict(**hit, landmarks=[target]))
    elif kind == "forest":
        after = trace.begin
        for gate in geometry["pairs"]:
            hit = crossing(trace, gate["point"], gate["normal"], after)
            a, b = (np.array(gate[k]["center"]) for k in ("left","right"))
            length = np.linalg.norm(b-a)
            progress = float((np.array(hit["position"][:2])-a) @ (b-a)/length)
            nearest = min(closest_xy(trace, v) for v in (a,b))
            require(.4 <= progress <= length-.4 and nearest >= .35, "missed tree gate")
            points = [[*xy,gate["point"][2]] for xy in (a.tolist(),b.tolist())]
            result.append(dict(**hit, landmarks=points, along_gate_m=progress, nearest_xy_m=nearest))
            after = hit["sim_ns"]+1
        require(len(result) == 2, "need two distinct tree gates")
    elif kind == "unknown":
        vertex = route["vertices"][0]
        inside = ((trace.sim >= trace.begin) & (trace.sim < trace.end) &
                  (np.linalg.norm(trace.pos-vertex, axis=1) <= .5))
        require(inside.any(), "missing turn before unknown strip")
        hit = crossing(trace, geometry["strip"][1], geometry["normal"], int(trace.sim[np.argmax(inside)]))
        require(math.dist(hit["point"],hit["position"]) <= .5, "missed unknown strip")
        result.append(dict(**hit, landmarks=[q["point"] for q in geometry["blockers"]]))
    for hit in result:
        c = next(c for c in reversed(commands) if c["ros_ns"] <= hit["sim_ns"])
        require(hit["sim_ns"]-c["ros_ns"] <= .25*NS and c["holding"] is False, "no command at crossing")
        hit.update(command_ns=c["ros_ns"], goal=c["goal"], trajectory=c["trajectory"],
                   occupied=[None]*len(hit["landmarks"]), passage_binding=None, verified=False)
    return result


def rotation(xyzw):
    x,y,z,w = np.asarray(xyzw, float)
    require(abs(x*x+y*y+z*z+w*w-1.) < 1.e-5, "non-unit attitude")
    v = np.array([[0.,-z,y], [z,0.,-x], [-y,x,0.]])
    return np.eye(3)+2.*(w*v+v@v)


def sessions(events, route, mode):
    """The SITL-ENU check deliberately precedes all direct vector addition."""
    registration = motion.one(events, "registered")
    matrix = motion.array(registration["transform"])
    translation = xyz(registration["translation"])
    require(matrix.shape == (3,3) and np.linalg.norm(matrix-np.eye(3)) <= 1.e-6 and
            math.dist(xyz(registration["origin"])+translation, route["start_enu"]) < 1.e-5,
            "invalid SITL-ENU registration")
    refs = {}
    resets, origins, configs = (motion.events_of(events, kind) for kind in
                               ("map_reset","outdoor_map_session","map_config"))
    require(0 < len(resets) == len(origins) == len(configs), "missing session receipts")
    for reset, row, cfg in zip(resets, origins, configs):
        session = row["session"]["planner_session_id"]
        offset = xyz(row["origin"])
        require(session not in refs and cfg["session"] == row["session"] and
                registration["s"] <= reset["s"] <= row["s"] <= cfg["s"] and
                cfg["use_sim_time"] is True and row["session"]["ready"] is True and
                row["mode"] == mode and row["mount_z"] == cfg["mount_z"] == route["mount_z"] and
                math.dist(offset, reset["local_origin"]) < 1.e-6, "map frame mismatch")
        refs[session] = dict(local=offset, enu=offset+translation, gateway=row["session"]["gateway_session_id"])
    return refs


def check_scan(grid, laser, frame, mount):
    m = grid.metadata
    require(m["resolution"] == .1 and m["max_ray_m"] == 7.5 and m["inflation_m"] == .35 and
            m["inflation_cells"] == 4 and m["shape"][2] > 0, "unsupported OGW grid")
    require(m["scan_ns"] == laser["stamp_ns"] == laser["sim_ns"] and m["point_count"] == laser["n"] and
            0 <= m["fusion_ros_ns"]-m["scan_ns"] <= .6*NS, "wrong acquisition or fusion time")
    attitude = motion.array(laser["rotation"])
    require(attitude.shape == (3,3) and np.linalg.norm(rotation(m["laser_xyzw"])-attitude) < 1.e-5 and
            math.dist(m["laser_xyz"], xyz(laser["body"])-frame["local"]+mount*attitude[:,2]) <= 1.e-5,
            "scan pose mismatch")


def occupied(grid, point, radius=.35):
    """A retained occupied voxel. Inflation and unknown alone never qualify."""
    m = grid.metadata
    n = int(math.ceil(radius/m["resolution"]))
    index = np.asarray(grid.index(point))-m["lo"]
    lower, upper = np.maximum(index-n,0), np.minimum(index+n+1,m["shape"])
    if np.any(upper <= lower):
        return None
    block = tuple(slice(a,b) for a,b in zip(lower,upper))
    labels = grid.voxels[block] & 7
    cells = np.argwhere(labels >= 2)
    if not len(cells):
        return None
    absolute = cells+lower+m["lo"]
    centers = m["origin"]+(absolute+.5)*m["resolution"]
    distances = np.linalg.norm(centers-point,axis=1)
    i = int(np.argmin(distances))
    if distances[i] > radius:
        return None
    return dict(index=absolute[i].tolist(), evidence=int(labels[tuple(cells[i])]), delta_m=float(distances[i]),
                local_center=centers[i].tolist())


def sample_curve(raw, step):
    """Cubic de Boor over the raw knots, from zero through the exact endpoint."""
    q, knots = motion._spline(raw)
    duration = float(knots[-4]-knots[3])
    t = np.minimum(np.arange(int(math.ceil(duration/step))+1)*step,duration)+knots[3]
    t[-1] = knots[-4]
    j = np.clip(np.searchsorted(knots,t,side="right")-1, 3, len(q)-1)
    data = q[j[:,None]+np.arange(-3,1)]
    for level in range(1,4):
        k = j[:,None]+np.arange(-3+level,1)
        scale = knots[k+4-level]-knots[k]
        require(np.all(scale > 0.), "degenerate raw curve")
        ratio = ((t[:,None]-knots[k])/scale)[:,:,None]
        data = (1.-ratio)*data[:,:-1]+ratio*data[:,1:]
    return data[:,0]


def replay_curve(binding, raw, frame, trace):
    m, grid = binding.metadata, binding.grid
    step = .04 if raw["mode"] == "E0" else .01
    val = m["validation_ros_ns"]
    require(grid is not None and m["fresh"] and grid.metadata["fresh"] and
            grid.metadata["fusion_ros_ns"] <= val <= m["scan_ns"]+600_000_000 and
            val <= raw["ros_ns"] <= val+400_000_000 and trace.begin <= val <= trace.end and
            m["sample_step_s"] == step and m["body_half"] == [.235,.235,.055] and
            raw["gateway"] == frame["gateway"] and raw["planner"] == m["session"] and
            raw["goal"] == m["goal"] and raw["trajectory"] == m["trajectory"],
            "stale or mismatched trajectory binding")
    rotation(m["body_xyzw"])
    t = (val-trace.begin)/NS
    anchor = np.array([np.interp(t,trace.t,col) for col in trace.local.T])-frame["local"]
    require(math.dist(anchor,m["body_xyz"]) <= .2, "body exemption not tied to vehicle")
    positions = sample_curve(raw,step)
    labels = Counter(binding.sample(point) for point in positions)
    valid = {"free","unknown_at_anchor","unknown_in_body"}
    require(not set(labels)-valid, "unsafe spline samples "+str(dict(labels)))
    return positions, dict(labels)


class Reveal:
    """Track three prespecified absolute cells across every intervening grid."""
    def __init__(self, strip, until, report):
        self.strip, self.until, self.report = motion.array(strip), until, report
        require(self.strip.shape == (3,3), "missing occlusion witnesses")
        self.active = False
        self.bound = False
        self.observed = np.zeros(3,bool)
        self.last = np.zeros(3,bool)
        self.prior = np.zeros(3,np.uint8)
        report.update(strip=strip, transitions=[], losses=[], observed_before_execution=False)

    def start(self, binding, origin):
        g = binding.grid
        self.positions = self.strip-origin
        self.session = g.metadata["session"]
        self.ids = [g.index(point) for point in self.positions]
        values = [g.voxel(point) for point in self.positions]
        self.report.update(session=self.session, initial_scan_ns=g.metadata["scan_ns"], indices=self.ids,
                           initial=values, first_validation_ns=binding.metadata["validation_ros_ns"])
        require(len(set(self.ids)) == 3 and all(value and value[0] == 0 for value in values),
                "strip not initially unknown")
        self.active = True
        self.last_scan = g.metadata["scan_ns"]

    def update(self, grid):
        m = grid.metadata
        if not self.active or m["fusion_ros_ns"] > self.until:
            return
        require(m["session"] == self.session and self.ids == [grid.index(point) for point in self.positions] and
                m["fresh"] and m["previous_fresh"] and self.last_scan < m["scan_ns"] <= self.last_scan+.6*NS,
                "gap or session shift in observation")
        values = [grid.voxel(point) for point in self.positions]
        require(all(values), "witness outside common window")
        for i, (code,inflated) in enumerate(values):
            free = code == 1 and not inflated
            event = dict(slot=i, previous_scan_ns=self.last_scan, scan_ns=m["scan_ns"],
                         fusion_ns=m["fusion_ros_ns"], evidence=code, inflated=inflated)
            if code == 1 and self.prior[i] == 0:
                self.report["transitions"].append(event)
                self.observed[i] = True
            if not free and self.last[i]:
                self.report["losses"].append(event)
            self.last[i] = free
            self.prior[i] = code
        self.last_scan = m["scan_ns"]

    def passage(self, binding):
        require(self.active and self.session == binding.metadata["session"] and
                self.last_scan == binding.metadata["scan_ns"] and self.observed.all() and self.last.all() and
                all(binding.sample(p) == "free" for p in self.positions), "strip not proven free at validation")
        self.bound = True
        self.report.update(passage_scan_ns=self.last_scan, validation_ns=binding.metadata["validation_ros_ns"])

    def finish(self):
        self.report["last_scan_ns"] = self.last_scan
        require(self.bound and self.last.all() and 0 <= self.until-self.last_scan <= .6*NS,
                "strip not continuously witnessed to passage")
        self.report["observed_before_execution"] = True


def key(row):
    return row["planner"], row["goal"], row["trajectory"]


def check_references(raw, events, frames):
    """Evaluate all logged P/V references and recompute acceleration at each ROS stamp."""
    samples = []
    for r in motion.events_of(events,"rolling_reference"):
        curve = raw[key(r)]
        end = curve["start_ns"]+int((curve["knots"][-4]-curve["knots"][3])*NS)
        stamp = min(end,max(curve["start_ns"],r["ros_ns"]))
        require(abs(r["ros_ns"]-stamp) <= 220_000_000, "reference outside commanded curve")
        p,v,a = motion._pva(curve,stamp)
        dp = math.dist(p+frames[r["planner"]]["enu"],r["reference"])
        dv = math.dist(v,r["reference_velocity"])
        require(dp <= .01 and dv <= .01 and np.isfinite(a).all(), "reference inconsistent with raw knots")
        samples.append((dp,dv,float(np.linalg.norm(a))))
    return dict(n=len(samples), max_abs_position_velocity_errors_and_acceleration=(
                np.max(samples,axis=0).tolist() if samples else None))


def stamp_binding(m):
    return {k:m[k] for k in ("session","goal","trajectory","validation_ros_ns","scan_ns")}


class Replay:
    def __init__(self, route, mode, events, commands, trace, detail, report):
        self.route, self.mode, self.trace, self.out = route, mode, trace, report
        self.frames = sessions(events,route,mode)
        self.summary = motion.one(events,"lidar_summary")
        self.laser = {x["stamp_ns"]:x for x in motion.events_of(events,"lidar_sent")}
        require(len(self.laser) == len(motion.events_of(events,"lidar_sent")) == self.summary["published"],
                "published scan ledger mismatch")
        splines = motion.events_of(events,"raw_spline")
        self.raw = {key(x):x for x in splines if x["emergency"] is False}
        emergency = [key(x) for x in splines if x["emergency"] is True]
        require(len(self.raw)+len(emergency) == len(splines), "duplicate or unclassified spline")
        requests = {x["goal"]:x["planner"] for x in motion.events_of(events,"rolling_request")}
        self.used = {}
        for cmd in commands:
            k = requests[cmd["goal"]],cmd["goal"],cmd["trajectory"]
            self.used.setdefault(k,cmd["ros_ns"])
        require(set(self.used) <= set(self.raw), "unbound command context")
        if not self.used:
            report["errors"].append("no_executed_spline")
        report.update(sessions=[], bindings=[], emergency=emergency, uncommanded=sorted(set(self.raw)-set(self.used)),
                      failed_plans=[dict(goal=x["goal"],reason=x.get("reason")) for x in
                                    motion.events_of(events,"rolling_plan") if x["ok"] is False],
                      extra_bindings=[], commanded_splines=len(self.used), replayed_splines=0)
        report["references"] = check_references(self.raw,events,self.frames)
        self.names, self.scans, self.counts = set(), set(), Counter()
        all_commands = sorted(motion.events_of(events,"velocity_command"),key=lambda x:x["sent_s"])
        try:
            self.hits = passages(route,detail,trace,all_commands) if detail else []
        except FAILURES as exc:
            # A missed gate must not erase the evidence for the part flown.
            report["errors"].append("unverified_passage:"+str(exc))
            self.hits = []
        report["crossings"] = self.hits
        for hit in self.hits:
            hit["session"] = requests[hit["goal"]]
        self.reveal = None
        if self.hits and route["kind"] == "unknown":
            self.reveal = Reveal(detail["geometry"]["strip"], self.hits[0]["sim_ns"],
                                 report.setdefault("unknown",{}))

    def check_passage(self, binding, frame, positions):
        m = binding.metadata
        for hit in self.hits:
            if m["session"] != hit["session"] or m["validation_ros_ns"] > hit["command_ns"]:
                continue
            for i, world in enumerate(hit["landmarks"]):
                if hit["occupied"][i]:
                    continue
                support = occupied(binding.grid, xyz(world)-frame["enu"])
                if support:
                    hit["occupied"][i] = dict(**support, **stamp_binding(m))
            if (hit["goal"],hit["trajectory"]) != (m["goal"],m["trajectory"]):
                continue
            aim = xyz(hit["position"])-frame["enu"]
            near = float(np.linalg.norm(positions-aim,axis=1).min())
            require(near <= .55, "passage outside executing spline")
            if self.reveal:
                self.reveal.passage(binding)
            hit["passage_binding"] = dict(**stamp_binding(m), distance_m=near)

    def binding(self, item, frame):
        m = item.metadata
        k = m["session"],m["goal"],m["trajectory"]
        require(k not in self.names, "duplicate trajectory binding")
        self.names.add(k)
        if k not in self.used:
            self.out["extra_bindings"].append(stamp_binding(m))
            return
        require(m["validation_ros_ns"] <= self.used[k], "command predates validation")
        positions, distribution = replay_curve(item,self.raw[k],frame,self.trace)
        self.out["bindings"].append(dict(**stamp_binding(m), samples=distribution))
        self.counts.update(distribution)
        if self.reveal and not self.reveal.active:
            require(k == next(iter(self.used)), "observation must start with the first executing spline")
            self.reveal.start(item,frame["enu"])
        self.check_passage(item,frame,positions)
        self.out["replayed_splines"] += 1

    def run(self, folder):
        paths = {p.stem:p for p in (folder/"witness").glob("*.ogw")}
        require(set(paths) == set(self.frames), "OGW session inventory mismatch")
        for name,frame in self.frames.items():
            log = Witness(paths[name])
            last, source, clouds = 0, None, 0
            for item in log:
                m = item.metadata
                require(m["session"] == name, "wrong OGW session")
                if isinstance(item,Grid):
                    require((item.cloud_xyz is not None) == (log.grids == 1),
                            "each OGW session needs exactly one first-grid cloud")
                    require(m["scan_ns"] not in self.scans and last <= m["fusion_ros_ns"],
                            "duplicate or delayed fusion")
                    self.scans.add(m["scan_ns"])
                    check_scan(item,self.laser[m["scan_ns"]],frame,self.route["mount_z"])
                    last = m["fusion_ros_ns"]
                    if source is None:
                        source = m["origin"]
                    require(source == m["origin"], "grid reference changed")
                    clouds += int(item.cloud_xyz is not None)
                    if self.reveal:
                        self.reveal.update(item)
                else:
                    self.binding(item,frame)
            row = dict(session=name, local_origin=frame["local"].tolist(), world_origin=frame["enu"].tolist(),
                       grids=log.grids, splines=log.splines, embedded=clouds,
                       dropped_grids=log.dropped_grids, dropped_splines=log.dropped_splines,
                       complete=log.complete, tail_error=log.tail_error, unbound=log.unbound)
            self.out["sessions"].append(row)
            require(log.complete and log.grids >= 18 and clouds == 1 and not log.dropped_grids and
                    not log.dropped_splines and not log.unbound, "incomplete OGW session")
        self.out["samples"] = dict(self.counts)
        require(len(self.scans) == self.summary["fused"] and
                sum(self.laser[s]["n"] for s in self.scans) == self.summary["points_fused"],
                "fusion acknowledgements disagree with OGW archive")
        require(set(self.used) <= self.names, "missing executed spline binding")
        if self.reveal:
            self.reveal.finish()
        for hit in self.hits:
            require(hit["passage_binding"] and all(hit["occupied"]), "no bound physical observation")
            hit["verified"] = True


def flight(folder, report):
    """Apply the ordinary flight integrity checks without consuming an evidence verdict."""
    audit = dict(errors=[], files={}, metrics={})
    attempt, route = (motion.read(folder,k,audit) for k in ("attempt.json","route.json"))
    events, rows, processes = (motion.read(folder,k,audit,True) for k in
                               ("events.jsonl","trajectory.jsonl","processes.jsonl"))
    mode = attempt["mode"]
    require(mode in motion.MODES and route["kind"] in motion.KINDS, "expected fixed-route attempt")
    audit.update(route_sha=motion.digest(route), build_sha=attempt["build_sha"],
                 manifest_sha=attempt["manifest_sha"], config_sha=attempt["config_sha"])
    report.update(mode=mode, kind=route["kind"], route_id=route["id"], run_id=attempt["run_id"],
                  reason=attempt["reason"],
                  route_sha=audit["route_sha"], manifest_sha=attempt["manifest_sha"])
    motion.provenance(route,mode,folder,attempt,processes,audit)
    motion.launch_receipts(route,mode,attempt,events,audit)
    motion._timings(events,audit)
    require(attempt["start_ok"] is True and audit["use_sim_time"] is True and
            all(a["s"] <= b["s"] for a,b in zip(events,events[1:])), "incomplete clock or setup")
    require(all(r["collision"] is False and type(r["collision_ns"]) is int for r in rows),
            "collision or unknown contact")
    trace = motion.Trace(rows,events,audit)
    trace.visit(route,events,audit)
    report["gates"] = audit["gates"]
    commands = motion.stream(events,mode,trace,audit)
    motion.authority(route,mode,events,commands,trace,audit)
    trace.intervention(route,mode,events,commands,audit)
    if route["kind"] == "dynamic":
        report["retarget"] = dict(event=motion.one(events,"rolling_retarget"),
                                  trigger=motion.one(events,"rolling_inject"),
                                  measured=audit.get("intervention"))
    if audit["errors"]:
        report["errors"].extend(audit["errors"])
    report["files"] = hashes(folder)
    require(all(audit["files"][name] == report["files"][name] for name in FILES), "flight changed during replay")
    return route,mode,events,commands,trace


def evaluate(root, folder, verification=None, *, sealed=None):
    """Evaluate a survey, a sealed post-flight record, or an OGW-only diagnostic."""
    folder = Path(folder)
    diagnostic = root is None and sealed is None
    report = dict(schema=VERSION, errors=[], scene_verified=False, obstacle_verified=False,
                  unknown_verified=False, grid_only=diagnostic)
    try:
        with np.errstate(all="raise"):
            route,mode,events,commands,trace = flight(folder,report)
            detail = None
            if sealed is not None:
                summary, detail = sealed
                report["static"] = static_binding(load(folder/"manifest.json"),route,detail,summary)
            elif root is not None:
                root = Path(root)
                check = verification_file(root,verification)
                detail, report["static"] = scene_source(root,check,route,report["manifest_sha"])
            replay = Replay(route,mode,events,commands,trace,detail,report)
            replay.run(folder)
            require(hashes(folder) == report["files"], "archive changed during replay")
            report["grid_replayed"] = True
            if not report["errors"] and not diagnostic:
                report["scene_verified"] = True
                if route["kind"] in KINDS:
                    field = "unknown_verified" if route["kind"] == "unknown" else "obstacle_verified"
                    report[field] = True
    except FAILURES as exc:
        report["errors"].append(type(exc).__name__+": "+str(exc)[:200])
    report["errors"] = list(dict.fromkeys(report["errors"]))
    report["receipt_sha"] = motion.digest(report)
    return report


def canonical(data):
    return json.dumps(data,sort_keys=True,separators=(",",":"),ensure_ascii=True,allow_nan=False).encode()


def archive(folder, report, verification):
    """Seal the verified static summary separately, including on partial failures."""
    require(report["grid_only"] is False, "cannot archive diagnostics as a verdict")
    verdict = folder/"evidence.json"
    source = folder/STATIC_FILE
    if verdict.exists() or source.exists():
        raise FileExistsError("flight evidence already archived")
    if "static" in report:
        summary = load(verification)
        require(motion.digest(summary) == report["static"]["verification_sha"] ==
                motion.digest(report["static"]["verification"]), "static verification changed during replay")
        with source.open("xb") as output:
            output.write(canonical(summary))
    with verdict.open("xb") as output:
        output.write(canonical(report))


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("design",type=Path,help="frozen route-D/ or route-H/ directory")
    parser.add_argument("runs",nargs="+",type=Path)
    parser.add_argument("--verification",type=Path,help="JSON output from corridors verify --raw")
    parser.add_argument("--write",action="store_true",help="seal static summary and verdict once per flight")
    parser.add_argument("--grid-only",action="store_true",help="OGW diagnostic only, no scene verdict")
    args = parser.parse_args(argv)
    if args.write and args.grid_only:
        parser.error("diagnostic results cannot be used as a scene receipt")
    verification = verification_file(args.design,args.verification)
    success = True
    for folder in args.runs:
        report = evaluate(None if args.grid_only else args.design,folder,verification)
        if args.write:
            archive(folder,report,verification)
        print(canonical(report).decode(),flush=True)
        success &= not report["errors"] and (args.grid_only or report["scene_verified"])
    return 0 if success else 1


if __name__ == "__main__":
    raise SystemExit(main())
