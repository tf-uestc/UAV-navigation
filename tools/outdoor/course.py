"""One-shot, serial CabinLake route batches. No simulator import for freeze/status."""
import argparse
from collections import Counter
from contextlib import contextmanager
from dataclasses import dataclass, field
import math
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import tempfile
import time

from . import flight_bundle as bundle
from . import flight_score
from .flight_bundle import canonical, digest, exists, identifier, measure, read_json, require, safe


ROOT = Path(__file__).resolve().parents[2]
LOCK_FILE = Path("/tmp/uav-outdoor-course.lock")
SCHEMA = "cabinlake-course-v1"
# Finish the bounded attempt, teardown and both audit passes before this time.
CUTOFF = 1798720200  # 2026-12-31 12:30 UTC
STARTUP, CLEANUP, AUDIT, RESERVE = 600, 110, 90, 60
GIB = 1 << 30
KINDS = ("straight", "turn", "detour", "forest", "unknown", "dynamic")
ORDERS = ("012", "120", "201", "021", "210", "102")
STAGES = ("claim", "flight", "scene", "seal")
FIELDS = {"id", "kind", "split", "start_enu", "yaw_enu", "vertices", "retarget_route",
          "trigger_m", "gate_m", "timeout_s", "fault", "mount_z", "horizon", "unknown", "obstacle"}
SCENE = {"scene-verification.json", "evidence.json"}
PINS = ("manifest_sha", "release_sha", "jobs_sha")


def sha(path):
    return measure(path)["sha256"]


def exact(path):
    value = read_json(path)
    require(digest(value) == sha(path), "noncanonical control file")
    return value


def once(path, data):
    # No replace, append or partial-record repair. A torn record closes admission.
    with path.open("xb") as fp:
        fp.write(data)
        fp.flush()
        os.fsync(fp.fileno())
    if os.name == "posix":
        fd = os.open(path.parent, os.O_RDONLY | os.O_DIRECTORY)
        try:
            os.fsync(fd)
        finally:
            os.close(fd)


def disjoint(batch, *sources):
    dest = batch.resolve()
    for src in (ROOT, *sources):
        path = src.resolve()
        require(dest != path and path not in dest.parents and dest not in path.parents,
                "batch overlaps a source tree")


def number(x):
    return type(x) in (float, int) and math.isfinite(x)


def point(p):
    return isinstance(p, list) and len(p) == 3 and all(map(number, p))


def route_rules(route, split):
    # The flight process can see precisely this public task schema. In particular
    # a reference has no coordinates, labels, geometry or survey attachment.
    require(isinstance(route, dict) and set(route) == FIELDS and route["split"] == split and
            route["kind"] in KINDS and route["fault"] is None and route["gate_m"] == .5 and
            number(route["timeout_s"]) and 0 < route["timeout_s"] <= 205 and
            route["horizon"] in (2., 2.8) and number(route["mount_z"]) and
            -.2 <= route["mount_z"] <= .4 and number(route["yaw_enu"]) and point(route["start_enu"]),
            "unexpected route schema")
    name = identifier(route["id"])
    for key in ("vertices", "retarget_route"):
        if key == "retarget_route" and route["kind"] != "dynamic":
            require(route[key] is None and route["trigger_m"] is None, "unexpected intervention")
            continue
        points = route[key]
        require(isinstance(points, list) and points and all(map(point, points)), "invalid waypoints")
    if route["kind"] == "dynamic":
        require(number(route["trigger_m"]) and route["trigger_m"] > 0 and
                route["vertices"] != route["retarget_route"], "invalid dynamic task")
    for key, kinds in (("obstacle", ("forest", "detour")), ("unknown", ("unknown",))):
        ref = route[key]
        if route["kind"] in kinds:
            require(isinstance(ref, dict) and set(ref) == {"id", "sha256"} and ref["id"] == name
                    and flight_score.sha256_string(ref["sha256"]), "invalid scene reference")
        else:
            require(ref is None, "unexpected scene data")


def modes_for(split, e2_only, modes):
    require(type(e2_only) is bool and not (e2_only and modes is not None), "specify one mode selection")
    if modes is None:
        modes = ["E2"] if e2_only else list(bundle.MODES)
    require(isinstance(modes, (list, tuple)) and modes and len(set(modes)) == len(modes) and
            set(modes) <= set(bundle.MODES) and (split == "D" or len(modes) == 3),
            "only D permits a mode subset")
    return [m for m in bundle.MODES if m in modes]


def schedule(roster, e2_only=False, *, modes=None):
    require(isinstance(roster, list) and roster and type(e2_only) is bool, "invalid roster")
    split = roster[0]["split"]
    require(split in ("D", "H"), "invalid course split")
    chosen = modes_for(split, e2_only, modes)
    rounds = 4 if split == "H" else 1
    for route in roster:
        route_rules(route, split)
    require(Counter(r["kind"] for r in roster) == {k: rounds for k in KINDS} and
            len({r["id"].lower() for r in roster}) == len(roster) and
            len({flight_score.geometry_key(r) for r in roster}) == len(roster) and
            len({(r["mount_z"], r["horizon"]) for r in roster}) == 1,
            "unbalanced, duplicated or mixed course")
    groups = [sorted(r["id"] for r in roster if r["kind"] == k) for k in KINDS]
    jobs = []
    for j in range(rounds):
        for position in range(6):
            i = (position + j) % 6
            # Two Latin squares. Each round uses all six permutations, and in
            # the first three rounds every mode occupies every position per kind.
            block = i//3 if j < 3 else 1-i//3
            for digit in ORDERS[3*block+(i+j)%3]:
                if "E"+digit not in chosen:
                    continue
                run = "%s-%03d-e%s" % (split.lower(), len(jobs)+1, digit)
                jobs.append(dict(run_id=run, route_id=groups[i][j], mode="E"+digit))
    return jobs


def static_files(design, roster):
    # Only byte commitments and the public verification summary are needed.
    # The private scene files are never copied or sent to flight.py.
    safe(design, True)
    manifest_sha = digest(roster)
    require(sha(design/"manifest.json") == manifest_sha, "design manifest changed")
    name = "verified-raw.json" if exists(design/"verified-raw.json") else "compact-verification.json"
    check = read_json(design/name)
    result = {key:sha(design/key) for key in ("design.json", "witnesses.json", name)}
    require(check["manifest_sha"] == manifest_sha and check["split"] == roster[0]["split"] and
            check["routes"] == len(roster) and check["by_kind"] == dict(Counter(r["kind"] for r in roster))
            and check["design_sha"] == result["design.json"] and
            check["witnesses_sha"] == result["witnesses.json"] and check["geometry_replayed"] is True and
            (roster[0]["split"] == "D" or check["raw_replayed"] is True), "unverified survey")
    return result


def release_bytes(path):
    from .pack import ALLOW
    publications = bundle.releases([path])
    release_sha, = publications
    names = bundle.parse(publications[release_sha])
    require({"tools/outdoor/"+k+".py" for k in
             ("course", "flight", "evidence", "flight_score", "flight_bundle", "verify_boot")} <= set(names),
            "incomplete release")
    for name in names:
        require(any(name.startswith(p) if p.endswith("/") else name == p for p in ALLOW)
                or name in ("outside/UAV_ON/airsim_plugin/AirVLNSimulatorServerTool.py",
                            "outside/UAV-ON-data/valset/CabinLake.json"), "unexpected release member")
    return release_sha, publications[release_sha]


def panel_jobs(roster, modes):
    """Unbalanced D pressure probes only. Never reorder the original manifest."""
    require(modes == ["E2"] and isinstance(roster, list) and 0 < len(roster) <= 72,
            "development panels require a bounded E2 roster")
    for row in roster:
        route_rules(row, "D")
    require({r["kind"] for r in roster} < set(KINDS) and
            len({r["id"].lower() for r in roster}) == len(roster) and
            len({flight_score.geometry_key(r) for r in roster}) == len(roster) and
            len({(r["mount_z"], r["horizon"]) for r in roster}) == 1,
            "development panels require missing categories and distinct tasks")
    return [dict(run_id="d-panel-%03d-e2" % i, route_id=route["id"], mode="E2")
            for i,route in enumerate(roster, 1)]


def freeze(design, batch, release, *, e2_only=False, modes=None, development_panel=False):
    design, batch, release = Path(design), Path(batch), Path(release)
    disjoint(batch, design, release)
    roster = exact(design/"manifest.json")
    if development_panel:
        chosen = modes_for("D", e2_only or modes is None, modes)
        jobs = panel_jobs(roster, chosen)
    else:
        jobs = schedule(roster, e2_only, modes=modes)
        chosen = modes_for(roster[0]["split"], e2_only, modes)
    release_sha, data = release_bytes(release)
    frozen = dict(schema=SCHEMA, split=roster[0]["split"], modes=chosen, total=len(jobs),
                  manifest_sha=digest(roster), jobs_sha=digest(jobs), release_sha=release_sha,
                  static=static_files(design, roster), cutoff=CUTOFF)
    if development_panel:
        frozen["development_panel"] = True
    batch.mkdir(mode=0o700, parents=True, exist_ok=False)
    (batch/"runs").mkdir()
    (batch/"ledger").mkdir()
    (batch/"logs").mkdir()
    (batch/"pauses").mkdir()
    once(batch/"manifest.json", canonical(roster))
    once(batch/"release.json", data)
    once(batch/"jobs.json", canonical(jobs))
    once(batch/"freeze.json", canonical(frozen))
    return frozen


@dataclass
class Batch:
    root: Path
    frozen: dict
    routes: dict
    jobs: list
    head: str
    done: list = field(default_factory=list)
    active: list = field(default_factory=list)
    builds: dict = field(default_factory=dict)
    history: set = field(default_factory=set)
    startup_failures: int = 0

    @property
    def ordinal(self):
        return len(self.done)+1

    @property
    def job(self):
        return self.jobs[self.ordinal-1]

    @property
    def folder(self):
        return self.root/"runs"/self.job["run_id"]

    @property
    def route(self):
        return self.routes[self.job["route_id"]]

    def file(self, stage):
        return self.root/"ledger"/("%03d.%s.json" % (self.ordinal, stage))

    def check_builds(self, builds):
        require(set(builds) == {"release", "ego", "px4"} and
                all(map(flight_score.sha256_string, builds.values())) and
                builds["release"] == self.frozen["release_sha"] and
                (not self.builds or builds == self.builds), "build drift in ledger")

    def record(self, payload):
        stage = STAGES[len(self.active)]
        data = dict(stage=stage, number=self.ordinal, job=self.job, previous=self.head,
                    wall_ns=time.time_ns(), payload=payload)
        once(self.file(stage), canonical(dict(**data, receipt_sha=digest(data))))
        self.accept(data)

    def accept(self, data):
        stage = STAGES[len(self.active)]
        require(data["stage"] == stage and data["number"] == self.ordinal and
                data["job"] == self.job and data["previous"] == self.head and
                type(data["wall_ns"]) is int and data["wall_ns"] > 0, "broken course ledger")
        body = data["payload"]
        if stage == "claim":
            self.check_builds(body["builds"])
            self.builds = body["builds"]
            if body["resumed"]:
                marker = identifier(body["resumed"]["name"])
                require(sha(self.root/"pauses"/marker) == body["resumed"]["sha"], "stop archive changed")
                self.startup_failures = 0
        self.history.add(self.head)
        self.head = digest(data)
        self.active.append(body)
        if stage == "seal":
            self.done.append(body["verdict"])
            self.startup_failures = 0 if body["verdict"]["start_ok"] else self.startup_failures+1
            self.active = []

    def pinned(self, design=None):
        require(digest(exact(self.root/"freeze.json")) == digest(self.frozen), "freeze changed")
        for name in ("release", "manifest", "jobs"):
            require(sha(self.root/(name+".json")) == self.frozen[name+"_sha"], "batch input changed")
        if design is not None:
            require(static_files(design, list(self.routes.values())) == self.frozen["static"],
                    "survey changed")


def inventory(b, stage):
    if not exists(b.folder):
        return {}
    if stage == "flight":
        return {k:v for k,v in bundle.inventory(b.folder).items() if k not in SCENE | {"score.json"}}
    safe(b.folder, True)
    names = SCENE if stage == "scene" else {"score.json"}
    return {k:b.folder/k for k in names if exists(b.folder/k)}


def attempt(b):
    """Partial launches may be missing. A contradictory identity is a hard stop."""
    if not exists(b.folder):
        return {}
    safe(b.folder, True)
    if not exists(b.folder/"attempt.json"):
        for name, expected in (("manifest.json", b.frozen["manifest_sha"]), ("route.json", digest(b.route))):
            if exists(b.folder/name):
                require(digest(read_json(b.folder/name)) == expected, "foreign run input")
        return {}
    meta = bundle.identity(b.folder, b.job, b.route, b.frozen["manifest_sha"])
    require(meta is not None, "foreign attempt")
    require(not meta or type(meta.get("slot")) is int and meta["slot"] == 0, "foreign simulator slot")
    if meta.get("build_sha") is not None or "builds" in meta:
        require(meta.get("builds") == b.builds and meta.get("build_sha") == digest(b.builds),
                "flight ran a different build")
    return meta


def outcome(state, code=None):
    return dict(state=state, code=code)


def capture(b, stage, result):
    log = b.root/"logs"/("%03d.%s.log" % (b.ordinal, stage))
    members = {key:measure(path) for key, path in inventory(b, stage).items()}
    return dict(exit=result, members=members, present=exists(b.folder),
                log=measure(log) if exists(log) else None)


def verify_capture(b, stage, data, fast):
    require(data["present"] is exists(b.folder), "attempt directory changed")
    files = inventory(b, stage)
    require(set(files) == set(data["members"]), "attempt file set changed")
    for name, source in files.items():
        expected = data["members"][name]
        if fast and not name.endswith(".json"):
            require(safe(source).st_size == expected["size"], "run length changed")
        else:
            require(expected == measure(source), "sealed flight file changed")
    log = b.root/"logs"/("%03d.%s.log" % (b.ordinal, stage))
    require(data["log"] == (measure(log) if exists(log) else None), "worker log changed")
    result = data["exit"]
    require(set(result) == {"state", "code"} and
            (result["state"] == "exited" and type(result["code"]) is int or
             result["state"] in ("timeout", "unavailable", "interrupted", "not_required", "spawn_error")
             and result["code"] is None), "invalid stage result")


def verdict(b, final):
    """Distinguish program failure from missing evidence and policy failure."""
    from .evidence import FILES, VERSION
    _, flight, scene = b.active
    scene_needed = b.route["kind"] in bundle.SCENES
    meta = attempt(b)
    missing = []
    members = {**flight["members"], **scene["members"], **final["members"]}
    def bound_files(record, names):
        # Derive the full key set here. Empty or incomplete caller-supplied
        # dictionaries must not authorize a pass through an all() over no keys.
        return record["files"] == {k:members[k]["sha256"] for k in names}

    sessions = {name for name in members if bundle.SESSION.fullmatch(name)}
    required = bundle.REQUIRED | {"telemetry.launch", "score.json"}
    if scene_needed:
        required |= SCENE
    if meta.get("complete") is True:
        required.add("host.json")
    for key in sorted(required):
        if not members.get(key, {}).get("size"):
            missing.append(key)
    if not any(members.get(key, {}).get("size") for key in ("ue.log", "ue-tail.log")):
        missing.append("renderer_log")
    if not sessions or not all(members[key]["size"] for key in sessions):
        missing.append("ogw")
    interrupted = (flight["exit"]["state"] != "exited" or flight["exit"]["code"] < 0 or
                   type(meta.get("ended_ns")) is not int or type(meta.get("complete")) is not bool)
    if meta.get("start_ok") is not True:
        missing.append("startup")
    if interrupted:
        missing.append("flight_exit")
    if scene_needed and scene["exit"] not in (outcome("exited", 0), outcome("exited", 1)):
        missing.append("scene_exit")
    if final["exit"] != outcome("exited", 0):
        missing.append("score_exit")
    if meta.get("builds") != b.builds:
        missing.append("builds")
    if not interrupted and (flight["exit"]["code"] == 0) != meta["complete"]:
        missing.append("flight_result")
    if "processes.jsonl" in members:
        try:
            with (b.folder/"processes.jsonl").open("rb") as fp:
                roles = {bundle.parse(row)["role"] for row in fp}
            if not {"ue", "px4", "mavros", "planner"} <= roles:
                missing.append("process_roles")
        except bundle.INVALID:
            missing.append("process_records")
    if "evidence.json" in members:
        try:
            proof = exact(b.folder/"evidence.json")
            if not (scene_needed and proof["schema"] == VERSION and
                    proof["receipt_sha"] == digest({k:v for k,v in proof.items() if k != "receipt_sha"})
                    and proof["static"]["verification_sha"] == members["scene-verification.json"]["sha256"]
                    == digest(proof["static"]["verification"])
                    and all(proof[key] == val for key,val in b.job.items())
                    and proof["manifest_sha"] == b.frozen["manifest_sha"] and proof["route_sha"] == digest(b.route)
                    and bound_files(proof, set(FILES) | sessions)
                    and proof["scene_verified"] is (scene["exit"]["code"] == 0)):
                missing.append("scene_binding")
        except bundle.INVALID:
            missing.append("scene_binding")
    passed = None
    if "score.json" in members:
        try:
            row = exact(b.folder/"score.json")
            score_inputs = set(FILES) | ({"evidence.json"} if scene_needed else set())
            if (not all(row[key] == value for key,value in b.job.items()) or
                    row["route_sha"] != digest(b.route) or row["manifest_sha"] != b.frozen["manifest_sha"] or
                    row["build_sha"] != digest(b.builds) or row["run_verified"] is not True or
                    type(row["passed"]) is not bool or row["collision"] is None or row["cruise_stops"] is None or
                    not bound_files(row, score_inputs)):
                missing.append("score_binding")
            if b.frozen["split"] != "D" or "native_clock" in meta or "native_clock" in row:
                clock = row["native_clock"]
                if (clock["run"] != b.job["run_id"] or clock["stage"] != "route" or
                        clock["closure_verified"] is not True or clock["release_min_ms"] != 15 or
                        not bound_files(clock, bundle.CLOCK_FILES)):
                    missing.append("clock_binding")
            passed = row["passed"] if type(row["passed"]) is bool else None
            if passed and (row.get("errors") != [] or row.get("completed") is not True or
                           row["collision"] is not False or row["cruise_stops"] != 0 or
                           scene_needed and scene["exit"] != outcome("exited", 0)):
                missing.append("contradictory_score")
        except bundle.INVALID:
            missing.append("score_binding")
    program = "interrupted" if interrupted else "completed" if meta["complete"] else "failed"
    status = "missing" if missing else "passed" if passed and program == "completed" else "failed"
    return dict(program=program, status=status, score_passed=passed, missing=missing,
                start_ok=meta.get("start_ok") is True)


def inspect(batch, pins=None, *, fast=False, checkpoint=None):
    """Read-only admission and progress. Never infer prior attempts from directory order."""
    root = Path(batch)
    for path in (root, root/"runs", root/"ledger", root/"logs", root/"pauses"):
        safe(path, True)
    frozen = exact(root/"freeze.json")
    require(frozen["schema"] == SCHEMA and frozen["cutoff"] == CUTOFF and
            (pins is None or pins == {k:frozen[k] for k in PINS}), "course pins differ")
    roster, routes, jobs = bundle.load_jobs(root/"manifest.json", root/"runs", root/"jobs.json",
                                            None, frozen["manifest_sha"])
    if "development_panel" in frozen:
        require(frozen["development_panel"] is True and frozen["split"] == "D" and
                len(jobs) == frozen["total"] and panel_jobs(roster, frozen["modes"]) == jobs,
                "changed development panel")
    else:
        require(frozen["split"] == roster[0]["split"] and len(jobs) == frozen["total"] and
                schedule(roster, modes=frozen["modes"]) == jobs, "changed task order")
    require(frozen["release_sha"] == release_bytes(root/"release.json")[0], "wrong release")
    b = Batch(root, frozen, routes, jobs, digest(frozen))
    b.pinned()
    records = {p.name for p in (root/"ledger").iterdir()}
    runs = {p.name for p in (root/"runs").iterdir()}
    logs = {p.name for p in (root/"logs").iterdir()}
    while len(b.done) < len(jobs) and b.file("claim").name in records:
        runs.discard(b.job["run_id"])
        for stage in STAGES:
            path = b.file(stage)
            if path.name not in records:
                # The in-progress worker may be writing only its own log.
                logs.discard("%03d.%s.log" % (b.ordinal, stage))
                break
            records.remove(path.name)
            item = exact(path)
            require(item.pop("receipt_sha") == digest(item), "receipt checksum")
            if stage != "claim":
                logs.discard("%03d.%s.log" % (b.ordinal, stage))
                verify_capture(b, stage, item["payload"], fast)
                if stage == "seal":
                    require(item["payload"]["verdict"] == verdict(b, item["payload"]), "result mismatch")
            b.accept(item)
        if b.active:
            break
    require(not records and not runs and not logs, "non-contiguous or unbound attempts")
    require(checkpoint is None or checkpoint == b.head or checkpoint in b.history,
            "previously exported receipt no longer present")
    return b


def mark_stop(batch, reason="operator"):
    """No scheduler lock needed. The active worker keeps its own deadline."""
    root = Path(batch)
    safe(root, True)
    require(exact(root/"freeze.json")["schema"] == SCHEMA, "not a course")
    marker = root/"STOP"
    try:
        once(marker, canonical(dict(reason=reason, wall_ns=time.time_ns())))
    except FileExistsError:
        pass
    return dict(stop_requested=True, stop_sha=sha(marker))


def archive_stop(b, token):
    marker = b.root/"STOP"
    require(exists(marker) and sha(marker) == token, "incorrect stop acknowledgement")
    target = b.root/"pauses"/("%03d-%d.stop" % (b.ordinal, time.time_ns()))
    require(not exists(target), "stop archive already exists")
    marker.rename(target)
    require(sha(target) == token, "stop marker changed")
    return dict(name=target.name, sha=token)


def summary(b, fast=False):
    counts = Counter(row["status"] for row in b.done)
    started = len(b.done)+bool(b.active)
    disclose = b.frozen["split"] == "D" or len(b.done) == len(b.jobs)
    marker = b.root/"STOP"
    result = dict(schema=SCHEMA, **{k:b.frozen[k] for k in PINS}, head=b.head,
                  hard_remaining_s=max(0., CUTOFF-time.time()), free_bytes=shutil.disk_usage(b.root).free,
                  verification="ledger_and_sizes" if fast else "file_hashes",
                  total=len(b.jobs), claimed=started, sealed=len(b.done), unclaimed=len(b.jobs)-started,
                  active=dict(number=b.ordinal, next_stage=STAGES[len(b.active)]) if b.active else None,
                  next_number=started+1 if started < len(b.jobs) else None,
                  stop_requested=exists(marker), stop_sha=sha(marker) if exists(marker) else None,
                  startup_failures=b.startup_failures, missing=counts["missing"], results_locked=not disclose)
    if disclose:
        result.update(passed=counts["passed"], failed=counts["failed"],
                      program=dict(Counter(r["program"] for r in b.done)),
                      unverified=[i for i,r in enumerate(b.done,1) if r["missing"]])
    return result


@contextmanager
def exclusive(batch):
    """Linux flock is held by the worker too if the coordinator dies."""
    import fcntl
    safe(batch, True)
    safe(batch/"freeze.json")
    slot = LOCK_FILE
    with (batch/"freeze.json").open("rb") as local, os.fdopen(
            os.open(slot, os.O_CREAT | os.O_RDWR | os.O_NOFOLLOW, 0o600), "r+b") as machine:
        safe(slot)
        fds = (machine.fileno(), local.fileno())
        for fd in fds:
            fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        yield fds  # close on return, never unlock a living child's description


def live_builds(b):
    """This callback is reachable only from explicit serial execution."""
    require(sys.platform == "linux" and Path.cwd().resolve() == ROOT and os.environ.get("SITL_BUILD")
            and os.environ.get("UAV_EGO_SLOT", "0") == "0" and not os.environ.get("UAV_EGO_POOL"),
            "use the installed project root and a dedicated slot zero")
    disjoint(b.root, Path(os.environ["SITL_BUILD"]))
    release, data = release_bytes(b.root/"release.json")
    require(release == b.frozen["release_sha"], "release changed")
    for name, expected in bundle.parse(data).items():
        source = ROOT/name
        require(source.resolve() == source and sha(source) == expected, "released source changed")
    # Same installed paths as flight.build_hash. No simulator imports or setup.
    import rospkg
    package = Path(rospkg.RosPack().get_path("ego_planner"))
    ego = package.parent.parent/"lib/ego_planner/ego_planner_node"
    px4 = Path(os.environ["SITL_BUILD"])/"bin/px4"
    def binary(path):
        require(path.is_file(), "missing simulator executable")
        with path.open("rb") as fp:
            return bundle.fingerprint(fp)["sha256"]
    return dict(release=release, ego=binary(ego), px4=binary(px4))


def idle(folder):
    # Stack reacquires this lease itself for the entire simulation. No physical
    # ports, no network endpoints and no killing other workers on conflict.
    from adapters.airsim.instances import lease
    from adapters.airsim.stack import idle as check_ports
    with lease(folder, 0):
        check_ports(True)


@dataclass
class Window:
    wall_s: float
    free_gib: float
    stop_requested: object = None
    start: float = field(default_factory=time.monotonic)
    epoch: float = field(default_factory=lambda: time.time())

    def left(self):
        elapsed = time.monotonic()-self.start
        require(elapsed >= 0., "monotonic clock reversed")
        return min(self.wall_s-elapsed, CUTOFF-max(time.time(), self.epoch+elapsed))

    def guard(self, b, resume_stop=None):
        if (self.stop_requested and self.stop_requested()) or (resume_stop is None and exists(b.root/"STOP")):
            return "stop"
        if self.left() <= b.route["timeout_s"] + STARTUP + CLEANUP + 2*AUDIT + RESERVE:
            return "time"
        if (shutil.disk_usage(b.root).free < (self.free_gib+2)*GIB or
                shutil.disk_usage(tempfile.gettempdir()).free < 2*GIB):
            return "disk"
        return None


def command(b, design, stage):
    args = [sys.executable, "-B", "-m"]
    if stage == "flight":
        return args+["tools.outdoor.flight", b.job["route_id"], b.job["mode"],
                     "--folder", str(b.folder), "--release", str(b.root/"release.json"),
                     "--manifest", str(b.root/"manifest.json"), "--frozen-sha", b.frozen["manifest_sha"],
                     "--execute"]
    if stage == "scene":
        return args+["tools.outdoor.evidence", str(design), str(b.folder), "--write"]
    return args+["tools.outdoor.course", "_score", str(b.root), str(b.ordinal)]


def invoke(b, design, stage, fds):
    duration = b.route["timeout_s"]+STARTUP if stage == "flight" else AUDIT
    log = b.root/"logs"/("%03d.%s.log" % (b.ordinal, stage))
    keep = ("PATH", "HOME", "LANG", "PYTHONPATH", "LD_LIBRARY_PATH", "CMAKE_PREFIX_PATH",
            "SITL_BUILD", "TMPDIR", "VIRTUAL_ENV", "USER", "LOGNAME", "CUDA_VISIBLE_DEVICES")
    env = {k:v for k,v in os.environ.items() if k in keep or k.startswith("ROS_")}
    env.update(UAV_EGO_SLOT="0", OPENBLAS_NUM_THREADS="1", OMP_NUM_THREADS="1",
               PYTHONDONTWRITEBYTECODE="1")
    with log.open("xb") as sink:
        try:
            proc = subprocess.Popen(command(b, design, stage), cwd=ROOT, env=env,
                                    stdin=subprocess.DEVNULL, stdout=sink, stderr=subprocess.STDOUT,
                                    start_new_session=True, pass_fds=fds)
        except OSError:
            return outcome("spawn_error")
        try:
            return outcome("exited", proc.wait(timeout=duration))
        except subprocess.TimeoutExpired:
            # Signal only this owned direct child. Stack handles its own fixture.
            proc.send_signal(signal.SIGINT)
            try:
                proc.wait(timeout=CLEANUP-10 if stage == "flight" else 5)
            except subprocess.TimeoutExpired:
                proc.terminate()
                try:
                    proc.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    proc.kill()
                    proc.wait(timeout=5)
            return outcome("timeout")


def save_score(root, number):
    # The private scorer runs in its own bounded process after both exit
    # receipts. A concurrent or already sealed evaluation cannot be replaced.
    b = inspect(root, fast=True)
    require(number == b.ordinal and len(b.active) == 3 and attempt(b), "no pending score")
    row = flight_score.score(b.route, b.job["mode"], b.folder)
    once(b.folder/"score.json", canonical(row))


def finish(b, design, window, fds, new):
    """A receipt commits the intent for the next phase before starting it.

    Following unclean termination the first unfinished phase is recorded as
    interrupted, even if files exist. Only later phases may still run once.
    """
    lost = None if new else STAGES[len(b.active)]
    folder = b.folder
    if not new:
        idle(folder)
    for stage in STAGES[len(b.active):]:
        if stage == "scene" and b.route["kind"] not in bundle.SCENES:
            result = outcome("not_required")
        elif stage == lost:
            result = outcome("interrupted")
        elif stage != "flight" and not attempt(b):
            result = outcome("unavailable")
        else:
            b.pinned(design)
            if stage == "flight":
                require(not exists(folder), "prior run directory")
                allowed = not window.guard(b)
            else:
                require(not inventory(b, stage), "unscheduled analysis result")
                allowed = window.left() > AUDIT+RESERVE
            result = invoke(b, design, stage, fds) if allowed else outcome("unavailable")
        if stage == "flight":
            idle(folder)  # do not allow a score or another flight before exit
        if stage != "seal":
            b.record(capture(b, stage, result))
        else:
            final = capture(b, stage, result)
            final["verdict"] = verdict(b, final)
            # A postprocessor or late writer may have changed earlier inputs
            # since exit. Re-read the live chain, all raw bytes and the three
            # worker logs now, before committing this seal or issuing a new job.
            chain = b.head
            for key, prior in reversed(list(zip(STAGES, b.active))):
                item = exact(b.file(key))
                require(item.pop("receipt_sha") == chain == digest(item)
                        and item["payload"] == prior, "active receipt changed")
                chain = item["previous"]
                if key != "claim":
                    verify_capture(b, key, prior, False)
            verify_capture(b, "seal", final, False)
            b.pinned(design)
            b.record(final)


def run(design, batch, pins, *, max_jobs=6, wall_s=7200, min_free_gib=8, progress=None,
        stop_requested=None, checkpoint=None, resume_stop=None):
    require(type(max_jobs) is int and 1 <= max_jobs <= 72 and number(wall_s) and wall_s > 0
            and number(min_free_gib) and min_free_gib >= 2 and isinstance(pins, dict)
            and set(pins) == set(PINS), "invalid batch limits or missing pins")
    window = Window(wall_s, min_free_gib, stop_requested)
    design, batch = Path(design).absolute(), Path(batch).absolute()
    disjoint(batch, design)
    with exclusive(batch) as fds:
        b = inspect(batch, pins, checkpoint=checkpoint)
        b.pinned(design)
        started = 0
        reason = "finished"
        if resume_stop is not None:
            require(exists(batch/"STOP") and sha(batch/"STOP") == resume_stop, "incorrect stop acknowledgement")
        while len(b.done) < len(b.jobs):
            new = not b.active
            if new:
                if b.startup_failures >= 2 and resume_stop is None:
                    mark_stop(batch, "startup")
                    reason = "startup"
                    break
                if started >= max_jobs:
                    reason = "limit"
                    break
                refusal = window.guard(b, resume_stop)
                if refusal:
                    reason = refusal
                    break
            b.pinned(design)
            builds = live_builds(b)
            b.check_builds(builds)
            if new:
                idle(b.folder)
                require(not exists(b.folder), "run directory already exists")
                refusal = window.guard(b, resume_stop)
                if refusal:
                    reason = refusal
                    break
                resumed = archive_stop(b, resume_stop) if resume_stop is not None else None
                b.record(dict(builds=builds, resumed=resumed, wall_left_s=window.left(),
                              free_bytes=shutil.disk_usage(batch).free))
                resume_stop = None
                started += 1
            finish(b, design, window, fds, new)
            if progress:
                record = b.done[-1]
                visible = record if b.frozen["split"] == "D" else {"start_ok":record["start_ok"]}
                progress(dict(number=len(b.done), head=b.head, **visible))
        b.pinned(design)
        return dict(**summary(b), reason=reason, launched_claims=started,
                    wall_left_s=max(0., window.left()), min_free_gib=min_free_gib)


def emit(value):
    print(canonical(value).decode("ascii"), flush=True)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    argv = list(sys.argv[1:] if argv is None else argv)
    if argv[:1] == ["--stop"]:
        argv[0] = "stop"
    sub = parser.add_subparsers(dest="action", required=True)
    freeze_cmd = sub.add_parser("freeze")
    freeze_cmd.add_argument("design", type=Path)
    freeze_cmd.add_argument("batch", type=Path)
    freeze_cmd.add_argument("--release", type=Path, required=True)
    freeze_cmd.add_argument("--development-panel", action="store_true",
                            help="D only: incomplete category panel, E2 in manifest order")
    group = freeze_cmd.add_mutually_exclusive_group()
    group.add_argument("--e2-only", action="store_true")
    group.add_argument("--modes", nargs="+", choices=bundle.MODES)
    start = sub.add_parser("run")
    start.add_argument("design", type=Path)
    start.add_argument("batch", type=Path)
    start.add_argument("--max-jobs", type=int, default=6)
    start.add_argument("--wall-s", type=float, default=7200.)
    start.add_argument("--min-free-gib", type=float, default=8.)
    start.add_argument("--resume-stop", help="archive the exact STOP marker SHA after repair")
    sub.add_parser("stop").add_argument("batch", type=Path)
    status = sub.add_parser("status")
    status.add_argument("batch", type=Path)
    status.add_argument("--fast", action="store_true")
    for cmd in (status, start):
        cmd.add_argument("--checkpoint", help="require a previously exported head in the verified chain")
    for name in PINS:
        start.add_argument("--"+name.replace("_", "-"), required=True)
        status.add_argument("--"+name.replace("_", "-"))
    child = sub.add_parser("_score")
    child.add_argument("batch", type=Path)
    child.add_argument("number", type=int)
    args = parser.parse_args(argv)
    try:
        if args.action == "freeze":
            emit(freeze(args.design, args.batch, args.release, e2_only=args.e2_only, modes=args.modes,
                        development_panel=args.development_panel))
        elif args.action == "stop":
            emit(mark_stop(args.batch))
        elif args.action == "_score":
            save_score(args.batch, args.number)
        else:
            pins = {name:getattr(args, name) for name in PINS if getattr(args, name) is not None}
            if args.action == "status":
                emit(summary(inspect(args.batch, pins or None, fast=args.fast, checkpoint=args.checkpoint), args.fast))
            else:
                stopping = False
                def stop(*_):
                    nonlocal stopping
                    stopping = True
                for sig in (signal.SIGINT, signal.SIGTERM):
                    signal.signal(sig, stop)
                emit(run(args.design, args.batch, pins, max_jobs=args.max_jobs, wall_s=args.wall_s,
                         min_free_gib=args.min_free_gib, progress=emit, stop_requested=lambda: stopping,
                         checkpoint=args.checkpoint, resume_stop=args.resume_stop))
    except (OSError, RuntimeError, ImportError, subprocess.SubprocessError, *bundle.INVALID) as exc:
        # Never print simulator output, uncontrolled filenames or the environment.
        emit(dict(error=type(exc).__name__, reason=str(exc) if type(exc) is bundle.AuditError else "blocked"))
        return 2
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
