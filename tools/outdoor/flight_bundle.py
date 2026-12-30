"""Offline, allowlisted storage and review of a frozen batch of route flights.

Never enumerate the simulation pool. Only explicit job directories are eligible.
No ROS, AirSim, transport or extraction. See docs/outdoor/flight-bundle.md.
"""
import argparse
from collections import Counter
import gzip
import hashlib
import io
import json
from pathlib import Path
import re
import stat
import tarfile
import tempfile
import zlib


SCHEMA = "cabinlake-flight-bundle-v2"
MODES = ("E0", "E1", "E2")
SCENES = {"unknown", "forest", "detour"}
KINDS = SCENES | {"straight", "turn", "dynamic", "fault"}
CLOCK_FILES = {"attempt.json", "telemetry.launch", "trajectory.jsonl", "events.jsonl"}
SHARED = {"attempt.json", "route.json", "processes.jsonl", "settings.json", "telemetry.launch",
          "host.json", "resources.jsonl", "field.json", "ports.json",
          "trajectory.jsonl", "evidence.json", "scene-verification.json"}
LOGS = {"px4.log", "mavros.log", "planner.log", "ue.log", "ue-tail.log"}
ROOT_FILES = SHARED | LOGS | {"events.jsonl", "manifest.json", "score.json", "score_review.json"}
REQUIRED = ROOT_FILES - {"score.json", "score_review.json", "host.json", "ue-tail.log",
                         "ue.log", "evidence.json", "scene-verification.json", "telemetry.launch"}
SESSION = re.compile(r"witness/[0-9a-f]{8}(?:-[0-9a-f]{4}){3}-[0-9a-f]{12}\.ogw")
ULOG = re.compile(r"sitl/(?:rootfs/)?log/(?:(?:\d{4}-\d\d-\d\d|sess\d+)/)?"
                  r"(?:\d\d_\d\d_\d\d|log\d+)(?:_\d+)?\.ulg")
IDENT = re.compile(r"[a-zA-Z0-9][a-zA-Z0-9_.-]{0,95}")
SHA = re.compile(r"[0-9a-f]{64}")
RELEASE_NAME = re.compile(r"(?:[a-zA-Z0-9_+-][a-zA-Z0-9_+.-]*/)*[a-zA-Z0-9_+-][a-zA-Z0-9_+.-]*"
                          r"\.(?:py|yaml|launch|sh|cpp|h|patch|msg|srv|xml|json|cfg|txt|cmake|test)")
BLOCK = re.compile(
    rb"-----BEGIN [A-Z0-9 ]*PRIVATE KEY-----|\b(?:sk|st)-[a-zA-Z0-9_.-]{16,}|"
    rb"\b(?:ghp_|github_pat_|xox[baprs]-)[a-zA-Z0-9_-]{12,}|\b(?:AKIA|ASIA)[A-Z0-9]{16}\b|"
    rb"\b(?:Bearer|Basic)\s+[a-zA-Z0-9_./+=-]{10,}|"
    rb"(?:api[_-]?key|password|passwd|access[_-]?token|auth(?:orization)?[_-]?token|"
    rb"client[_-]?secret|private[_-]?key|authorization|cookie)[\"']?\s*[:=]\s*[\"']?[^\s,}\"']+|"
    rb"(?:https?|sftp|ssh|ftp|wss?)://[^/\s:@]+:[^/\s@]+@", re.I)
CHUNK = 256 * 1024
INVALID = (ValueError, TypeError, KeyError, AttributeError, OverflowError, IndexError, RecursionError)


class AuditError(ValueError):
    """Static diagnostics may be printed. Input text or paths must stay private."""


class Blocked(AuditError):
    """Never include suspicious input bytes, paths or values in diagnostics."""


def require(test, message):
    if not test:
        raise AuditError(message)


def canonical(data):
    return json.dumps(data, ensure_ascii=True, allow_nan=False, sort_keys=True, separators=(",", ":")).encode()


def digest(data):
    return hashlib.sha256(canonical(data)).hexdigest()


def pairs(items):
    obj = dict(items)
    require(len(obj) == len(items), "duplicate JSON key")
    return obj


def parse(data):
    obj = json.loads(data, object_pairs_hook=pairs)
    canonical(obj)  # Reject nonfinite values, including 1e999.
    return obj


def safe(path, directory=False):
    """Reject links even when they resolve inside the work area."""
    s = path.lstat()
    if ((getattr(s, "st_file_attributes", 0) & 0x400) or
            not (stat.S_ISDIR(s.st_mode) if directory else stat.S_ISREG(s.st_mode) and s.st_nlink == 1)):
        raise Blocked("unsafe path")
    return s


def exists(path):
    try:
        path.lstat()
        return True
    except FileNotFoundError:
        return False


def guard(data):
    low = data.lower()
    if any(k in low for k in (b"private", b"sk-", b"st-", b"ghp_", b"github_pat_", b"xox", b"akia",
                               b"asia", b"bearer", b"basic", b"api", b"pass", b"token", b"secret",
                               b"authorization", b"cookie", b"://")) and BLOCK.search(data):
        raise Blocked("sensitive content")


def read_json(path):
    if safe(path).st_size > 32 << 20:
        raise Blocked("oversized control record")
    data = path.read_bytes()
    guard(data)
    return parse(data)


def fingerprint(stream, screen=False):
    h, n, overlap = hashlib.sha256(), 0, b""
    for chunk in iter(lambda: stream.read(CHUNK), b""):
        if screen:
            guard(overlap+chunk)
            overlap = chunk[-512:]
        h.update(chunk)
        n += len(chunk)
    return dict(size=n, sha256=h.hexdigest())


def opened(source):
    if isinstance(source, bytes):
        return io.BytesIO(source)
    safe(source)
    return source.open("rb")


def measure(source, screen=False):
    with opened(source) as f:
        return fingerprint(f, screen)


def approved(name):
    return bool(name in ROOT_FILES or name == "release.json" or SESSION.fullmatch(name) or ULOG.fullmatch(name))


def releases(paths):
    """Only original path-to-digest maps. Listed paths are never resolved or read."""
    result = {}
    for source in paths:
        source = Path(source)
        require(source.suffix == ".json" and safe(source).st_size <= 8 << 20, "invalid release file")
        data = source.read_bytes()
        guard(data)
        rows = parse(data)
        require(isinstance(rows, dict) and rows and all(
            len(name) <= 512 and RELEASE_NAME.fullmatch(name) and isinstance(value, str)
            and SHA.fullmatch(value) for name,value in rows.items()), "invalid release manifest")
        result[hashlib.sha256(data).hexdigest()] = data
    return result


def inventory(folder):
    """Do not descend through UE, ROS homes, copied init scripts, or unrelated files."""
    safe(folder, True)
    files = {name:folder/name for name in sorted(ROOT_FILES) if exists(folder/name)}

    def visit(base, log=False):
        safe(base, True)
        for child in base.iterdir():
            name = child.relative_to(folder).as_posix()
            if approved(name):
                files[name] = child
            elif log and re.fullmatch(r"\d{4}-\d\d-\d\d|sess\d+", child.name):
                visit(child)
            elif child.name.endswith((".ogw", ".ulg")):
                raise Blocked("unrecognized experiment stream")

    if exists(folder/"witness"):
        visit(folder/"witness")
    if exists(folder/"sitl"):
        safe(folder/"sitl", True)
        for base in [folder/"sitl", folder/"sitl/rootfs"]:
            if exists(base):
                safe(base, True)
                if exists(base/"log"):
                    visit(base/"log", True)
    for path in files.values():
        safe(path)
    if "telemetry.launch" in files:
        path = files["telemetry.launch"]
        if path.stat().st_size > 65536 or re.search(
                rb"\$\(|<!DOCTYPE|<(?:include|machine|env|script)\b|(?:launch-prefix|command)\s*=|"
                rb"\b(?:password|passwd|token|secret|credential|api[_-]?key|authorization)\b",
                path.read_bytes(), re.I):
            raise Blocked("unexpected runtime configuration")
    return files


def write_archive(path, files, members):
    """Use a deterministic, flat regular-file tar. Never add a directory recursively."""
    with path.open("xb") as sink, gzip.GzipFile(filename="", mode="wb", fileobj=sink,
                                                mtime=0, compresslevel=6) as gz:
        with tarfile.open(mode="w|", fileobj=gz, format=tarfile.USTAR_FORMAT) as tar:
            for name, source in sorted(files.items()):
                info = tarfile.TarInfo(name)
                info.size = members[name]["size"]
                info.mode = 0o600
                with opened(source) as stream:
                    tar.addfile(info, stream)
                    require(not stream.read(1), "source grew")
    return measure(path)


def replay_archive(path, expected, review=False):
    """Consume every member, both tar end blocks and gzip CRC without extracting."""
    require(measure(path) == expected, "compressed archive changed")
    members, index, offset = {}, None, 0
    with gzip.open(path, "rb") as gz, tarfile.open(fileobj=gz, mode="r:") as tar:
        for entry in tar:
            name = entry.name
            require(entry.type == tarfile.REGTYPE and entry.mode == 0o600 and
                    entry.offset_data == offset+512 and not entry.pax_headers and entry.size >= 0 and
                    name not in members and (review_name(name) if review else approved(name)),
                    "unexpected tar member")
            with tar.extractfile(entry) as stream:
                if review and name == "index.json":
                    require(entry.size <= 32 << 20, "oversized archive index")
                    data = stream.read()
                    index = parse(data)
                    require(data == canonical(index), "index encoding")
                    stream = io.BytesIO(data)
                members[name] = fingerprint(stream)
            require(members[name]["size"] == entry.size, "member truncated")
            offset = entry.offset_data + (entry.size+511)//512*512
        # tarfile consumes the first 512-byte zero block. Read to gzip EOF to
        # force CRC and length validation, even on the last archive member.
        padding = ((offset+1024+10239)//10240)*10240-offset-512
        require(gz.tell() == offset+512 and gz.read(padding+1) == bytes(padding), "invalid archive footer")
    return members, index


def review_name(name):
    if name in {"index.json", "manifest.json", "plan.json", "matrix.json", "scores.jsonl"}:
        return True
    parts = name.split("/")
    return bool(len(parts) == 3 and parts[0] == "attempts" and re.fullmatch(r"\d{6}", parts[1])
                and parts[2] in SHARED | {"events.key.jsonl", "diagnostics.json"})


def identifier(value):
    if not isinstance(value, str) or not IDENT.fullmatch(value) or value.endswith("."):
        raise Blocked("unsafe identifier")
    guard(value.encode())
    return value


def load_jobs(manifest, root, plan, only, frozen_sha=None):
    safe(root, True)
    require(bool(only) != bool(plan), "supply exactly one plan or D selection")
    roster = read_json(manifest)
    sha = digest(roster)
    require(measure(manifest)["sha256"] == sha and isinstance(roster, list) and roster,
            "need canonical nonempty manifest")
    routes = {identifier(r["id"]):r for r in roster}
    require(len(routes) == len(roster) and all(r["kind"] in KINDS for r in roster)
            and len({r["split"] for r in roster}) == 1, "invalid route roster")
    dev = roster[0]["split"] == "D"
    require((dev and frozen_sha is None) or frozen_sha == sha, "frozen manifest SHA required")
    if only:
        require(dev and not plan, "only development supports named selection")
        jobs = []
        for name in only:
            folder = root/identifier(name)
            job = dict(run_id=name, route_id=None, mode=None)
            try:
                safe(folder, True)
                meta = read_json(folder/"attempt.json")
                if meta["route_id"] in routes and meta["mode"] in MODES:
                    job.update(route_id=meta["route_id"], mode=meta["mode"])
            except (OSError, *INVALID):
                pass  # Keep the numbered unbound directory in the inventory.
            jobs.append(job)
    else:
        jobs = read_json(plan)
        require(isinstance(jobs, list) and jobs and all(
            set(j) == {"run_id", "route_id", "mode"} and j["route_id"] in routes and j["mode"] in MODES
            for j in jobs), "invalid jobs")
    require(0 < len(jobs) <= 999999 and len({identifier(j["run_id"]).lower() for j in jobs}) == len(jobs),
            "duplicate attempt")
    return roster, routes, jobs


def identity(folder, job, route, sha):
    """Do not use a failed directory as a pretext to pack unrelated data."""
    safe(folder, True)
    if route is None:
        return None
    try:
        attempt = read_json(folder/"attempt.json")
    except Blocked:
        raise
    except (OSError, *INVALID):
        # Early interruption is only attributable with both frozen files and
        # the explicit job. Never infer mode, success or a start time here.
        if (digest(read_json(folder/"route.json")) == digest(route) and
                digest(read_json(folder/"manifest.json")) == sha):
            return {}
        return None
    bound = dict(**job, manifest_sha=sha, split=route["split"], stage="route")
    if any(attempt.get(k) != v for k,v in bound.items()):
        return None
    if exists(folder/"manifest.json") and digest(read_json(folder/"manifest.json")) != sha:
        return None
    if exists(folder/"route.json") and digest(read_json(folder/"route.json")) != digest(route):
        return None
    return attempt


def key_events(source, dest, issues):
    """Keep exact original lines in order, including malformed and conflicting records."""
    count, kept, boot, last, selected, skip = Counter(), Counter(), {}, None, set(), set()
    sessions, fused, final, conflicts = [], None, None, 0
    wire = hashlib.sha256()
    with opened(source) as stream:
        for i, line in enumerate(stream):
            try:
                row = parse(line)
                event = identifier(row["event"])
                count[event] += 1
                if event in {"lidar_sent", "rolling_reference", "boot_sample"}:
                    skip.add(i)
                if event == "boot_sample":
                    wire.update(canonical({k:v for k,v in row.items() if k not in ("s","event")}))
                    last = i
                    k = row["sysid"], row["header_ns"]
                    prev = boot.get(k)
                    if count[event] == 1 or count[event] % 100 == 0:
                        selected.add(i)
                    if prev and prev[0] != row["payload"]:
                        conflicts += 1
                        selected.update([prev[1], i])
                    if row.get("conflict") or row.get("conflicts") or row.get("error"):
                        selected.add(i)
                    boot[k] = row["payload"], i
                elif event == "map_config":
                    sessions.append(identifier(row["session"]["planner_session_id"]))
                elif event == "lidar_summary":
                    fused = row["fused"]
                elif event == "timesync_final":
                    final = row.get("valid")
                    if not isinstance(final, int):
                        issues.add("malformed_timesync")
                    if row.get("conflicts") or row.get("error"):
                        issues.add("reported_clock_conflict")
            except INVALID:
                issues.add("malformed_events")
                selected.add(i)
    if last is not None:
        selected.add(last)
    if final is not None and final != count["boot_sample"]:
        issues.add("boot_count")
    if conflicts:
        issues.add("boot_conflict")
    kept.update(count)
    kept["boot_sample"] = 0
    kept["rolling_reference"] = kept["lidar_sent"] = 0
    with opened(source) as stream, dest.open("xb") as output:
        for i, line in enumerate(stream):
            if i in selected or i not in skip:
                if i in selected and i in skip:
                    kept["boot_sample"] += 1
                output.write(line)
    return dict(count=dict(count), kept=dict(kept), sessions=sessions, fused=fused, wire_sha=wire.hexdigest(),
                boot_conflicts=conflicts, boot_indices=sorted(selected & skip))


def clock_audit(folder, route, attempt, events, members, scored, issues):
    """Tie a successful complete boot replay to the raw inputs, never the decimated journal."""
    count = events.get("count", {})
    needed = (route["split"] != "D" or attempt.get("native_clock") is not None or
              any(k == "boot_sample" or k == "boot_reject" or k.startswith("timesync_") for k in count))
    files = {k:members[k]["sha256"] for k in CLOCK_FILES if k in members}
    out = dict(required=needed, verified=None, files=files)
    if not needed:
        return out
    out["verified"] = False
    if not count.get("boot_sample") or count.get("timesync_start") != 1 or count.get("timesync_final") != 1:
        issues.add("incomplete_timesync")
    if not members.get("telemetry.launch", {}).get("size"):
        issues.add("missing_or_empty:telemetry.launch")
    if not all(members.get(k, {}).get("size") for k in CLOCK_FILES):
        issues.add("incomplete_clock_inputs")
        return out
    result = (scored or {}).get("native_clock")
    try:
        if result is None:
            from .verify_boot import verify as verify_boot
            result = verify_boot(folder, min_age_ms=15)
        require(result["files"] == files and result["run"] == attempt["run_id"] and result["stage"] == "route"
                and result["wire_sha"] == events["wire_sha"] and result["accepted"] == count["boot_sample"]
                and result["closure_verified"] is True and result["release_min_ms"] == 15,
                "inconsistent native clock proof")
    except (ImportError, OSError, *INVALID):
        issues.add("unverified_clock")
        return out
    out.update(verified=True, result=result)
    return out


def check_witnesses(files, events, issues):
    from .witness import Witness, Grid
    records = []
    for name, source in sorted(files.items()):
        if not SESSION.fullmatch(name):
            continue
        sid = source.stem
        log = Witness(source)
        first = True
        try:
            for item in log:
                if isinstance(item, Grid):
                    first &= (item.cloud_xyz is not None) == (log.grids == 1)
        except (OSError, zlib.error, *INVALID):
            issues.add("malformed_ogw")
        if (not log.complete or log.session != sid or not first or log.grids < 18 or
                log.unbound or log.dropped_grids or log.dropped_splines):
            issues.add("incomplete_ogw")
        records.append(dict(session=sid, grids=log.grids, splines=log.splines, unbound=log.unbound,
                            dropped_grids=log.dropped_grids, dropped_splines=log.dropped_splines,
                            complete=log.complete, first_cloud_only=first and log.grids > 0))
    if not records or [row["session"] for row in records] != sorted(events.get("sessions", [])):
        issues.add("missing_ogw")
    if sum(row["grids"] for row in records) != events.get("fused"):
        issues.add("ogw_count")
    return records


def excerpt(path):
    """Bound the transmitted diagnostic, not the archived log."""
    with opened(path) as f:
        f.seek(max(0, path.stat().st_size-65536))
        lines = f.read().decode("utf-8", "replace").splitlines()
    clean = [re.sub(r"\x1b\[[0-9;]*m", "", row)[:384] for row in lines if row.strip()]
    interesting = [line for line in clean if re.search("error|warn|fatal|abort|reject|fail", line, re.I)]
    return dict(last=clean[-10:], warnings=interesting[-8:])


def diagnose(folder, route, attempt, files, members, tmp, row):
    from .flight_score import score
    issues = set()
    required = set(REQUIRED)
    if attempt.get("complete") is True:
        required.add("host.json")
    if route["kind"] in SCENES or "evidence.json" in files:
        required.update(("evidence.json", "scene-verification.json"))
    for name in required:
        if not members.get(name, {}).get("size"):
            issues.add("missing_or_empty:"+name)
    if not any(members.get(k, {}).get("size") for k in ("ue.log", "ue-tail.log")):
        issues.add("missing_renderer_log")
    if not attempt or type(attempt.get("complete")) is not bool or not attempt.get("ended_ns"):
        issues.add("no_terminal_attempt")
    proof, host = {}, {}
    for name in ("field.json", "ports.json", "host.json", "scene-verification.json", "evidence.json"):
        if name in files:
            try:
                data = read_json(files[name])
                require(isinstance(data, dict) and data, "empty")
                if name == "host.json":
                    host = data
                if name == "evidence.json":
                    proof = data
                    require(proof["receipt_sha"] == digest({k:v for k,v in proof.items() if k != "receipt_sha"})
                            and proof["static"]["verification_sha"] == members["scene-verification.json"]["sha256"]
                            and proof["route_sha"] == digest(route) and proof["run_id"] == row["run_id"] and
                            all(members[k]["sha256"] == v for k,v in proof["files"].items()),
                            "stale receipt")
            except INVALID:
                issues.add("malformed:"+name)
    if "resources.jsonl" in files:
        with opened(files["resources.jsonl"]) as stream:
            try:
                n = 0
                for n,line in enumerate(stream, 1):
                    sample = parse(line)
                    require(all(k in sample for k in ("s", "cpu_pct", "gpu_pct", "ram_mib")),
                            "invalid resource record")
                if host and host.get("n") != n:
                    issues.add("resource_count")
            except INVALID:
                issues.add("malformed:resources.jsonl")
    review = {name:path for name,path in files.items() if name in SHARED}
    events = {}
    if "events.jsonl" in files:
        events = key_events(files["events.jsonl"], tmp, issues)
        review["events.key.jsonl"] = tmp
    count = events.get("count", {})
    for event in ("flight_begin", "flight_end", "post_hold", "lidar_summary"):
        if count.get(event) != 1:
            issues.add("missing_or_repeated:"+event)
    logs = check_witnesses(files, events, issues)
    scored = None
    try:
        result = score(route, row["mode"], folder)
        canonical(result)
        scored = result
    except Exception as exc:
        # Keep the raw archive and the tool failure. Never fabricate a score.
        issues.add("scoring_tool:"+type(exc).__name__)
    if scored is not None:
        if not scored.get("run_verified"):
            issues.add("unverified_run")
        if scored.get("collision") is None or scored.get("cruise_stops") is None:
            issues.add("indeterminate_trace")
        if any(error.startswith(("malformed_", "empty_")) for error in scored["errors"]):
            issues.add("invalid_records")
        if proof.get("scene_verified") is True and any(
                err in scored["errors"] for err in ("unknown_verified_missing", "obstacle_verified_missing")):
            issues.add("unbound_scene")
    clock = clock_audit(folder, route, attempt, events, members, scored, issues)
    row["capture_code"] = 14 if scored is None else 10 if issues else 0
    row["issues"] = sorted(issues)
    row["flight_code"] = (0 if attempt.get("complete") is True else
                          2 if route.get("fault") and scored and scored.get("passed") is True else
                          1 if attempt.get("complete") is False and attempt.get("ended_ns") else 3)
    row["score_passed"] = scored.get("passed") if scored is not None else None
    diagnostics = dict(events=events, ogw=logs, native_clock=clock,
                       ulogs=[p for p in sorted(files) if ULOG.fullmatch(p)],
                       logs={}, issues=row["issues"])
    if issues or row["flight_code"] or not row["score_passed"]:
        diagnostics["logs"] = {name:excerpt(files[name]) for name in LOGS if name in files}
    review["diagnostics.json"] = canonical(diagnostics)
    return scored, review


def collect(folder, job, route, sha, number, tmp, out, prior, publications):
    row = dict(**job, number=number, flight_code=3, capture_code=11,
               raw=None, release_sha=None, score_passed=None, issues=["missing_directory"])
    if not exists(folder):
        return row, None, {}
    try:
        attempt = identity(folder, job, route, sha)
        require(attempt is not None, "unbound")
        files = inventory(folder)
        members = {name:measure(path, True) for name,path in files.items()}
    except Blocked:
        row.update(capture_code=13, issues=["blocked_source"])
        return row, None, {}
    except (OSError, *INVALID):
        row.update(capture_code=12, issues=["unbound_or_unreadable_source"])
        return row, None, {}
    name = "%06d" % number
    scored, review = diagnose(folder, route, attempt, files, members, tmp/name, row)
    originals = dict(files)
    builds = attempt.get("builds")
    if (isinstance(builds, dict) and digest(builds) == attempt.get("build_sha") and
            isinstance(builds.get("release"), str) and builds["release"] in publications):
        row["release_sha"] = builds["release"]
        originals["release.json"] = publications[row["release_sha"]]
        members["release.json"] = measure(originals["release.json"])
    if prior is None:
        archive = write_archive(out/"raw"/(name+".tar.gz"), originals, members)
    else:
        require(prior["raw"] and prior["raw"]["members"] == members, "source changed since sealing")
        archive = prior["raw"]["archive"]
    require(inventory(folder) == files and all(measure(originals[k]) == v for k,v in members.items()),
            "source changed during audit")
    row["raw"] = dict(archive=archive, members=members)
    return row, scored, {"attempts/"+name+"/"+k:v for k,v in review.items()}


def matrix(roster, rows, scores):
    from .flight_score import summarize
    by_pair = {}
    for row in rows:
        by_pair.setdefault((row["route_id"], row["mode"]), []).append(row["number"])
    pairs = [dict(route_id=r["id"], mode=m, attempts=by_pair.get((r["id"], m), []))
             for r in roster for m in MODES]
    missing = sum(not p["attempts"] for p in pairs)
    full = not missing and all(row["capture_code"] == 0 for row in rows)
    # An unscored job with known identity still has a place in the denominator.
    # Unknown start time makes the pair ambiguous in flight_score.summarize.
    records = [score if score is not None else dict(
        run_id=r["run_id"], route_id=r["route_id"], mode=r["mode"], started_ns=None,
        run_verified=False, passed=False, metrics={}, collision=None, cruise_stops=None)
        for r,score in zip(rows,scores)]
    report = summarize(roster, records)
    # A missing or unidentified attempt cannot silently promote a later success.
    # Keep the independent per-run scores intact, close all batch gates.
    if not full:
        for modes in report["splits"].values():
            for group in modes.values():
                for field in ("passed", "routes_passed", "meets_targets", "faults_passed",
                              "complete_safety_coverage"):
                    group[field] = False
    return dict(pairs=pairs, missing_pairs=missing, fully_captured=full, summary=report)


def link(previous, row):
    return digest([previous, {k:v for k,v in row.items() if k != "link"}])


def build_receipt(index, archive):
    rows, members = index["rows"], index["review"]
    raws = [r["raw"] for r in rows if r["raw"]]
    return dict(schema=SCHEMA, manifest_sha=members["manifest.json"]["sha256"],
                plan_sha=members["plan.json"]["sha256"], attempts=len(rows), head=rows[-1]["link"],
                archives=len(raws), index_sha=digest(index), review=archive,
                raw_bytes=sum(r["archive"]["size"] for r in raws),
                release_missing=[r["number"] for r in rows if r["release_sha"] is None],
                archive_complete=not index["missing_pairs"] and
                    all(r["capture_code"] == 0 and r["release_sha"] for r in rows),
                missing_pairs=index["missing_pairs"],
                fully_captured=not index["missing_pairs"] and all(r["capture_code"] == 0 for r in rows),
                flight_codes=dict(Counter(str(r["flight_code"]) for r in rows)),
                capture_codes=dict(Counter(str(r["capture_code"]) for r in rows)))


def verify(dest, *, review_only=False, receipt_sha=None):
    """Standalone verification requires only the Python standard library."""
    dest = Path(dest)
    safe(dest, True)
    path = dest/"receipt.json"
    receipt = read_json(path)
    require(path.read_bytes() == canonical(receipt) and receipt["schema"] == SCHEMA and
            (receipt_sha is None or receipt_sha == digest(receipt)), "wrong receipt")
    members, index = replay_archive(dest/"review.tar.gz", receipt["review"], True)
    require(index["schema"] == SCHEMA and digest(build_receipt(index,receipt["review"])) == digest(receipt),
            "wrong index or receipt")
    del members["index.json"]
    require(index["review"] == members and members["manifest.json"]["sha256"] == receipt["manifest_sha"]
            and members["plan.json"]["sha256"] == receipt["plan_sha"]
            and {"scores.jsonl", "matrix.json"} <= set(members), "review content mismatch")
    head = digest([SCHEMA, receipt["manifest_sha"], receipt["plan_sha"]])
    archives = set()
    if not review_only:
        safe(dest/"raw", True)
    jobs = []
    for i,row in enumerate(index["rows"], 1):
        require(row["number"] == i and row["link"] == link(head, row), "broken attempt chain")
        head = row["link"]
        jobs.append({k:row[k] for k in ("run_id", "route_id", "mode")})
        prefix = "attempts/%06d/" % i
        raw = row["raw"]
        if raw is None:
            require(row["capture_code"] in (11, 12, 13) and not any(n.startswith(prefix) for n in members),
                    "missing raw archive")
            continue
        files = raw["members"]
        require(files.get("release.json", {}).get("sha256") == row["release_sha"],
                "wrong release binding")
        require(all(approved(k) for k in files) and prefix+"diagnostics.json" in members and
                all(members.get(prefix+k) == files.get(k) for k in SHARED), "raw/review mismatch")
        require((prefix+"events.key.jsonl" in members) == ("events.jsonl" in files), "key events missing")
        name = "%06d.tar.gz" % i
        archives.add(name)
        if not review_only:
            actual, _ = replay_archive(dest/"raw"/name, raw["archive"])
            require(actual == files, "raw members changed")
    require(len(jobs) == receipt["attempts"] and digest(jobs) == receipt["plan_sha"] and
            head == receipt["head"] and len(archives) == receipt["archives"], "wrong archive count or head")
    if not review_only:
        require({p.name for p in (dest/"raw").iterdir()} == archives, "unexpected or missing archive")
    return receipt, index


def pack(manifest, root, dest, *, plan=None, only=None, frozen_sha=None, release=()):
    """Seal once. Reuse requires re-reading the archives, source, score and selection."""
    manifest, root, dest = Path(manifest), Path(root), Path(dest)
    require(dest.resolve() != root.resolve() and root.resolve() not in dest.resolve().parents,
            "output must be outside the runs root")
    roster, routes, jobs = load_jobs(manifest, root, Path(plan) if plan else None, only, frozen_sha)
    publications = releases(release)
    sha, plan_sha = digest(roster), digest(jobs)
    old = None
    if exists(dest):
        receipt, old = verify(dest)
        require(receipt["manifest_sha"] == sha and receipt["plan_sha"] == plan_sha, "not the same batch")
    dest.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=dest.parent, prefix=".flight-bundle-") as d:
        tmp = Path(d)
        out = tmp/"bundle"
        out.mkdir(mode=0o700)
        (out/"raw").mkdir()
        rows, scores = [], []
        review = {"manifest.json":canonical(roster), "plan.json":canonical(jobs)}
        head = digest([SCHEMA, sha, plan_sha])
        for number, job in enumerate(jobs, 1):
            prior = old["rows"][number-1] if old else None
            row, score, files = collect(root/job["run_id"], job, routes.get(job["route_id"]),
                                        sha, number, tmp, out, prior, publications)
            head = row["link"] = link(head, row)
            rows.append(row)
            scores.append(score)
            review.update(files)
        report = matrix(roster, rows, scores)
        review["matrix.json"] = canonical(report)
        review["scores.jsonl"] = b"".join(canonical(dict(number=i, score=s))+b"\n"
                                          for i,s in enumerate(scores, 1))
        members = {name:measure(source, True) for name,source in review.items()}
        index = dict(schema=SCHEMA, rows=rows, review=members, missing_pairs=report["missing_pairs"])
        if old is not None:
            require(digest(index) == digest(old), "replayed inputs or scores changed")
            return receipt
        review["index.json"] = canonical(index)
        members = {**members, "index.json":measure(review["index.json"])}
        compact = write_archive(out/"review.tar.gz", review, members)
        receipt = build_receipt(index, compact)
        (out/"receipt.json").write_bytes(canonical(receipt))
        verify(out, receipt_sha=digest(receipt))
        require(not exists(dest), "destination appeared")
        out.rename(dest)
        return receipt


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    sub = p.add_subparsers(dest="command", required=True)
    a = sub.add_parser("pack")
    a.add_argument("manifest", type=Path)
    a.add_argument("runs_root", type=Path)
    a.add_argument("dest", type=Path)
    source = a.add_mutually_exclusive_group(required=True)
    source.add_argument("--plan", type=Path)
    source.add_argument("--only", nargs="+", help="D only, explicit attempt names")
    a.add_argument("--frozen-sha", help="mandatory outside D")
    a.add_argument("--release", type=Path, action="append", default=[],
                   help="original source digest manifest, repeat for separate builds")
    b = sub.add_parser("verify")
    b.add_argument("dest", type=Path)
    b.add_argument("--review-only", action="store_true")
    b.add_argument("--receipt-sha")
    args = p.parse_args(argv)
    try:
        if args.command == "pack":
            result = pack(args.manifest, args.runs_root, args.dest, plan=args.plan,
                          only=args.only, frozen_sha=args.frozen_sha, release=args.release)
            scope = "sources_and_archives"
        else:
            result, _ = verify(args.dest, review_only=args.review_only, receipt_sha=args.receipt_sha)
            scope = "review_only" if args.review_only else "archives"
    except (OSError, EOFError, tarfile.TarError, zlib.error, *INVALID) as exc:
        print(json.dumps(dict(verified=False, error=str(exc) if isinstance(exc, AuditError) else type(exc).__name__)))
        return 4
    print(canonical(dict(verified=True, scope=scope, receipt_sha=digest(result), **result)).decode())
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
