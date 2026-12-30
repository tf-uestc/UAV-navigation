"""Durable attempt accounting for isolated primary, revisit and lateral fixtures."""
from contextlib import contextmanager
from hashlib import sha256
import json
import math
import os
from pathlib import Path
import re
import time

from adapters.airsim.outdoor import NAME, profile
from adapters.airsim.stream import DRONE
from .design import GROUPS, VIEWS, canonical


MAX_ATTEMPTS = 3
# Side plans deliberately omit dataset labels. Recognise the pre-journal D
# format using only public development indices, never the object catalogue.
LEGACY_D = frozenset(sha256(("cl-v1/D/%d/%d" % (i, k)).encode()).hexdigest()[:16]
                     for i in GROUPS["D"] for k in range(len(VIEWS)))


def digest(path):
    if path.is_symlink() or not path.is_file():
        raise ValueError("missing or linked fixture evidence")
    return sha256(path.read_bytes()).hexdigest()


def create(path, data):
    with path.open("xb") as fp:
        fp.write(data)
        fp.flush()
        os.fsync(fp.fileno())
    sync_dir(path.parent)


def sync_dir(folder):
    if os.name != "nt":
        fd = os.open(folder, os.O_DIRECTORY | os.O_RDONLY)
        try:
            os.fsync(fd)
        finally:
            os.close(fd)


@contextmanager
def exclusive(out):
    """One writer. The OS releases the lock when the collector exits."""
    out.mkdir(parents=True, exist_ok=True)
    with (out/".capture.lock").open("a+b") as fp:
        if os.name == "nt":
            import msvcrt
            fp.seek(0)
            msvcrt.locking(fp.fileno(), msvcrt.LK_NBLCK, 1)
        else:
            import fcntl
            fcntl.flock(fp.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
        yield


def session(run, reported=False):
    if not re.fullmatch(r"ue-[0-9]+", run.name) or run.is_symlink():
        raise ValueError("bad fixture session")
    files = {name: digest(run/name) for name in ("settings.json", "processes.jsonl")}
    cfg = json.loads((run/"settings.json").read_bytes())
    processes = [json.loads(s) for s in (run/"processes.jsonl").read_bytes().splitlines()]
    vehicle = cfg.get("Vehicles", {}).get(DRONE, {})
    if (cfg.get("PhysicsEngineName") != "ExternalPhysicsEngine" or
            set(cfg.get("Vehicles", {})) != {DRONE} or vehicle.get("VehicleType") != "SimpleFlight" or
            canonical(vehicle.get("Sensors", {}).get(NAME)) != canonical(profile()) or
            len(processes) != 1 or processes[0].get("role") != "ue" or
            processes[0].get("executable") != "CabinLake-Linux-Shipping" or
            type(processes[0].get("pid")) is not int or processes[0]["pid"] <= 0):
        raise ValueError("isolated static fixture required")
    if reported:
        files["reported.json"] = digest(run/"reported.json")
        if (run/"reported.json").read_bytes() != canonical(cfg):
            raise ValueError("running fixture settings mismatch")
    return files


def verify_runtime(run, stack, rpc):
    stack.check()
    if stack.px4 is not False or stack.ego is not False:
        raise RuntimeError("static fixture cannot run PX4 or EGO")
    actual = json.loads(rpc.getSettingsString())
    if canonical(actual) != canonical(json.loads((run/"settings.json").read_bytes())):
        raise RuntimeError("running fixture settings mismatch")
    create(run/"reported.json", canonical(actual))
    return session(run, True)


def members(key, side):
    sensor = "sensor/"+key
    if side:
        return {sensor: ("image.png", "side.json"), "check/"+key+".json": ("",)}
    return {sensor: ("image.png", "rgb.jpg", "sensor.json", "depth.npz", "lidar.npz"),
            "evaluation/"+key: ("before.png", "after.png", "on.png", "repeat_on.png",
                                "mask.png", "plane.npz", "reference.json")}


def check_packet(out, stage, key, side, hashes, *, publish):
    """Verify the whole packet before exposing either directory. Never replace it."""
    moves, found = [], {}
    for relative, files in members(key, side).items():
        target = out/relative
        staged = stage/relative
        if any(p.is_symlink() for p in (target, target.parent, staged, staged.parent)):
            raise ValueError("linked fixture packet")
        source = target
        if staged.exists():
            if target.exists():
                raise ValueError("overlapping fixture evidence")
            source = staged
            moves.append((source, target))
        for name in files:
            found[(Path(relative)/name).as_posix()] = digest(source/name)
    if found != hashes:
        raise ValueError("fixture packet digest changed")
    if publish:
        # The sensor directory is the last publication. Consumers looking
        # for sensor.json/side.json cannot see half a committed pair.
        for source, target in reversed(moves):
            target.parent.mkdir(exist_ok=True)
            source.rename(target)
            sync_dir(target.parent)


def partial(stage, key, side):
    return {(Path(root)/name).as_posix(): digest(stage/root/name)
            for root, files in members(key, side).items() for name in files
            if (stage/root/name).exists()}


class Journal:
    def __init__(self, out, rows, side):
        self.out, self.side = out, side
        self.key, self.ok = ("name", "ok") if side else ("id", "stored")
        self.rows = {r[self.key]: r for r in rows}
        self.jobs = {k: sha256(canonical(row)).hexdigest() for k, row in self.rows.items()}
        if len(self.rows) != len(rows) or any(not re.fullmatch(r"[A-Za-z0-9_-]+", k) for k in self.rows):
            raise ValueError("unknown or duplicate fixture station")
        plan, data = out/"plan.json", canonical(rows)
        self.path, self.work = out/"capture.jsonl", out/".attempts"
        self.plan_sha = sha256(data).hexdigest()
        if not plan.exists():
            if self.path.exists() or self.work.exists():
                raise ValueError("missing frozen fixture plan")
            create(plan, data)
        if digest(plan) != self.plan_sha:
            raise ValueError("refusing to change a frozen fixture plan")
        if self.path.is_symlink() or self.work.is_symlink():
            raise ValueError("linked fixture journal")
        self.done, self.counts = set(), dict.fromkeys(self.rows, 0)
        self.chain = sha256()
        self.resume()

    def stage(self, key, number):
        return self.work/key/str(number)

    def check_start(self, stage):
        if stage.is_symlink() or stage.parent.is_symlink() or (stage/"start.json").is_symlink():
            raise ValueError("linked fixture attempt")
        raw = (stage/"start.json").read_bytes()
        rec = json.loads(raw)
        key, number = rec[self.key], rec["attempt"]
        fields = {self.key, "attempt", "engine", "engine_sha", "started_ns",
                  "plan_sha", "station_sha", "prefix_sha"}
        if (set(rec) != fields or raw != canonical(rec) or key not in self.rows or key in self.done or
                type(number) is not int or number != self.counts[key]+1 or number > MAX_ATTEMPTS or
                stage != self.stage(key, number) or rec["station_sha"] != self.jobs[key] or
                type(rec["started_ns"]) is not int or rec["started_ns"] <= 0 or
                rec["plan_sha"] != self.plan_sha or rec["prefix_sha"] != self.chain.hexdigest()):
            raise ValueError("bad fixture reservation")
        return rec

    def handle(self, rec, line=None):
        key, number = rec[self.key], rec["attempt"]
        if (key not in self.rows or key in self.done or type(number) is not int or
                number != self.counts[key]+1 or number > MAX_ATTEMPTS or type(rec[self.ok]) is not bool or
                type(rec["elapsed_s"]) not in (int, float) or not 0. <= rec["elapsed_s"] < math.inf):
            raise ValueError("invalid cumulative fixture attempt")
        stage = self.stage(key, number)
        modern = "prefix_sha" in rec
        if modern:
            if line is not None and line != canonical(rec)+b"\n":
                raise ValueError("noncanonical fixture journal")
            if key != next((k for k in self.rows if k not in self.done and
                            self.counts[k] < MAX_ATTEMPTS), None):
                raise ValueError("fixture station order changed")
            start = self.check_start(stage)
            if (any(rec.get(k) != v for k, v in start.items()) or
                    (stage/"result.json").is_symlink() or
                    (stage/"result.json").read_bytes() != canonical(rec)):
                raise ValueError("fixture result differs from sealed attempt")
        else:
            row = self.rows[key]
            legacy = (row.get("sensor_id") in LEGACY_D if self.side else
                      row.get("group") == "D" and key in LEGACY_D)
            if (not legacy or stage.exists() or line is None or
                    {"station_sha", "plan_sha", "started_ns", "partial_sha"} & rec.keys()):
                raise ValueError("unbound fixture attempt outside legacy development")
        if modern or self.side or "engine" in rec or "engine_sha" in rec:
            engine = rec["engine"]
            if (not re.fullmatch(r"ue-[0-9]+", engine) or
                    rec["engine_sha"] != session(self.out/engine, modern)):
                raise ValueError("modified fixture session")
        if rec[self.ok]:
            hashes = {k.replace("\\", "/"): v for k, v in rec["hashes"].items()}
            if len(hashes) != len(rec["hashes"]):
                raise ValueError("ambiguous fixture paths")
            check_packet(self.out, stage, key, self.side, hashes, publish=False)
            if modern and not self.side:
                valid = self.reference(stage, key)
                if rec.get("reference_verified") is not valid or rec.get("unscorable_reference") is not (not valid):
                    raise ValueError("fixture reference classification changed")
        elif "hashes" in rec:
            raise ValueError("failed attempt has a published packet")
        elif modern and rec.get("partial_sha") != partial(stage, key, self.side):
            raise ValueError("changed unpublished fixture evidence")
        if line is None:
            line = canonical(rec)+b"\n"
            with self.path.open("ab") as fp:
                fp.write(line)
                fp.flush()
                os.fsync(fp.fileno())
            sync_dir(self.out)
        self.chain.update(line)
        self.counts[key] = number
        if rec[self.ok]:
            check_packet(self.out, stage, key, self.side, hashes, publish=True)
            self.done.add(key)

    def reference(self, stage, key):
        path = Path("evaluation")/key/"reference.json"
        base = stage if (stage/path).is_file() else self.out
        flag = json.loads((base/path).read_bytes())["reference_verified"]
        if type(flag) is not bool:
            raise ValueError("invalid reference flag")
        return flag

    def resume(self):
        records = self.path.read_bytes() if self.path.exists() else b""
        if records and not records.endswith(b"\n"):
            raise ValueError("truncated fixture journal")
        for line in records.splitlines(keepends=True):
            self.handle(json.loads(line), line)
        pending = []
        for stage in self.work.glob("*/*"):
            key = stage.parent.name
            if key not in self.rows or stage.name not in ("1", "2", "3"):
                raise ValueError("unexpected fixture reservation")
            if int(stage.name) > self.counts[key]:
                pending.append(stage)
        if len(pending) > 1:
            raise ValueError("missing fixture journal history")
        if pending:
            stage, = pending
            start = self.check_start(stage)
            result = stage/"result.json"
            if not result.exists():
                # The acquisition may have happened. Spend this number even
                # when the interrupted process never reached a final write.
                elapsed = max(0., (time.time_ns()-start["started_ns"])/1e9)
                create(result, canonical(dict(start, error="interrupted", elapsed_s=elapsed,
                                              partial_sha=partial(stage, start[self.key], self.side),
                                              recovery_wall=True, **{self.ok: False})))
            self.handle(json.loads(result.read_bytes()))
        for area in ("sensor", "check" if self.side else "evaluation"):
            directory = self.out/area
            if directory.is_symlink():
                raise ValueError("linked fixture output")
            if directory.exists():
                actual = {p.name for p in directory.iterdir()}
                expected = {k+".json" if area == "check" else k for k in self.done}
                if actual != expected:
                    raise ValueError("uncommitted fixture output requires inspection")

    def attempt(self, row, run, hashes, capture):
        key = row[self.key]
        number = self.counts[key]+1
        if key in self.done or number > MAX_ATTEMPTS:
            raise ValueError("fixture retry exhausted")
        if (digest(self.out/"plan.json") != self.plan_sha or sha256(canonical(row)).hexdigest() != self.jobs[key]
                or (digest(self.path) if self.path.exists() else sha256().hexdigest()) != self.chain.hexdigest()
                or session(run, True) != hashes):
            raise ValueError("fixture inputs changed before acquisition")
        stage = self.stage(key, number)
        stage.mkdir(parents=True, exist_ok=False)
        start = dict(attempt=number, engine=run.name, engine_sha=hashes, started_ns=time.time_ns(),
                     station_sha=self.jobs[key],
                     plan_sha=self.plan_sha, prefix_sha=self.chain.hexdigest(), **{self.key: key})
        create(stage/"start.json", canonical(start))
        for directory in (stage.parent, self.work, self.out):
            sync_dir(directory)
        begin = time.monotonic()
        rec = dict(start, **{self.ok: False})
        try:
            packet = capture(row, stage, number)
        except Exception as exc:
            rec.update(error=type(exc).__name__, detail=str(exc)[:180],
                       partial_sha=partial(stage, key, self.side))
        else:
            if (packet.get(self.ok) is not True or packet[self.key] != key or packet["attempt"] != number):
                raise ValueError("wrong captured station")
            rec[self.ok] = True
            rec["hashes"] = packet["hashes"]
            if not self.side:
                valid = self.reference(stage, key)
                rec.update(reference_verified=valid, unscorable_reference=not valid)
        rec["elapsed_s"] = time.monotonic()-begin
        create(stage/"result.json", canonical(rec))
        self.handle(rec)
        if not rec[self.ok]:
            print("capture failed", key, number, rec["error"], flush=True)


def collect_rows(out, rows, fixture, connect, capture, *, side=False, prepare=None):
    with exclusive(out):
        journal = Journal(out, rows, side)
        todo = [row for row in rows if row[journal.key] not in journal.done and
                journal.counts[row[journal.key]] < MAX_ATTEMPTS]
        if todo:
            run = out/("ue-"+str(time.time_ns()))
            run.mkdir()
            with fixture(run) as stack:
                rpc = connect(20)
                hashes = verify_runtime(run, stack, rpc)
                if prepare:
                    prepare(rpc)
                for i, row in enumerate(todo, 1):
                    key = row[journal.key]
                    while key not in journal.done and journal.counts[key] < MAX_ATTEMPTS:
                        stack.check()
                        journal.attempt(row, run, hashes, lambda *args: capture(rpc, *args))
                    if i % 10 == 0 or i == len(todo):
                        print("capture", i, len(todo), flush=True)
        missing = sorted(journal.rows.keys()-journal.done)
        if missing:
            raise RuntimeError("incomplete static fixture after three attempts: "+", ".join(missing))
        return len(journal.done)
