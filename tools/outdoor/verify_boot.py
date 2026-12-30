"""Evidence-only replay of the simulated PX4 LOCAL_POSITION_NED acquisition.

No control, simulation API, ROS or flight scorer imports. Raw evidence is a
decoded MAVLink payload with event metadata, not a separately captured packet
stream. This verifies consistency, not authenticated wire provenance.
"""
import argparse
from collections import Counter, deque
from hashlib import sha256
import json
import math
from pathlib import Path
import struct
from xml.etree import ElementTree

MS = 1_000_000
PERIOD = (1 << 32)*MS
METHOD = "passthrough_epoch_uint32_ms"


def check(ok, why):
    if not ok:
        raise ValueError(why)


def object_fields(pairs):
    obj = dict(pairs)
    check(len(obj) == len(pairs), "duplicate JSON field")
    return obj


def invalid_number(value):
    raise ValueError("invalid number: " + value)


def document(data):
    obj = json.loads(data, object_pairs_hook=object_fields, parse_constant=invalid_number)
    check(isinstance(obj, dict), "expected a JSON record")
    return obj


def lines(data):
    return [document(x) for x in data.splitlines() if x.strip()]


def one(rows, event):
    hits = [r for r in rows if r["event"] == event]
    check(len(hits) == 1, "not a unique " + event)
    return hits[0]


def payload(record, sysid):
    for k in ("seq","header_ns","sysid","stamp_ns","ros_ns","accepted_ros_ns","source_ns","received_ns"):
        check(type(record[k]) is int, "non-integer "+k)
    check(record["sysid"] == sysid and 0 <= record["seq"] <= 255, "wrong sender or sequence")
    b = bytes.fromhex(record["payload"])
    check(len(b) == 28 and record["payload"] == b.hex(), "noncanonical padded payload")
    n,x,y,z,vx,vy,vz = struct.unpack("<I6f", b)
    check(all(map(math.isfinite,(x,y,z,vx,vy,vz))), "non-finite wire vector")
    check(len(record["enu"]) == 3 and all(abs(a-b) < 1.e-5 for a,b in zip(record["enu"],(y,x,-z))),
          "incorrect NED to ENU conversion")
    stamp, header, ros = record["stamp_ns"],record["header_ns"],record["ros_ns"]
    check(ros >= PERIOD and n*MS == header == stamp%PERIOD, "reconstructed FCU code")
    check(-45*MS <= ros-stamp <= 250*MS, "no unique nearby millisecond epoch")
    check(ros <= record["accepted_ros_ns"] and 0 <= record["accepted_ros_ns"]-stamp <= 250*MS,
          "insertion into wrong clock")
    check(0 < record["source_ns"] <= record["received_ns"] <= record["source_ns"]+250*MS,
          "stale local packet")
    return (y,x,-z), (vy,vx,-vz)


def replay(rows, sysid, min_age_ms):
    domain = one(rows,"time_domain")
    last = one(rows,"clock_summary")
    start = one(rows,"timesync_start")
    final = one(rows,"timesync_final")
    odom = one(rows,"odom_clock")
    check(domain["source"] == "AirSim.state.timestamp" and
          abs(domain["ros_ns"]-domain["sim_ns"]) <= 250*MS and last["sim_ns"] > domain["sim_ns"] and
          domain["s"] < start["s"] <= odom["s"] <= final["s"] <= last["s"], "clock lifetime")
    check(last["sent"] > 0 and last["repeats"] >= 0 and math.isfinite(last["max_gap_s"]), "clock summary")
    recorder = one(rows,"recorder_start")
    zero = round(recorder["journal_mono_s"]*1.e9)
    check(abs(zero+round(domain["s"]*1.e9)-domain["mono_ns"]) <= 50*MS, "journal clock origin")
    armed = one(rows,"armed")
    asks = [e for e in rows if e["event"] == "timesync_arm"]
    waits = [e for e in rows if e["event"] == "preflight_wait"]
    check(1 <= len(asks) <= 2 and len(asks) == len(waits)+1 and
          start["s"] < one(rows,"ground")["s"] <= asks[0]["s"] <= asks[-1]["s"] <= armed["s"]
          <= recorder["s"] <= final["s"], "missing or misplaced arm guard")
    if waits:
        check(waits[0]["reason"] == "arm_denied" and asks[0]["s"] <= waits[0]["s"] <= asks[1]["s"],
              "invalid retry chronology")
    samples, states, stream = [], {}, sha256()
    recent = deque(maxlen=12)
    rejection_log = []
    snapshots = []
    closed = False
    previous, previous_s = None, -1.
    for row in rows:
        tag = row["event"]
        check(previous_s <= row["s"] < math.inf, "journal order")
        previous_s = row["s"]
        if tag not in ("boot_sample", "boot_reject", "timesync_start", "timesync_arm", "timesync_final"):
            continue
        check(not closed, "boot event after final counters")
        if tag == "boot_reject":
            check(row["reason"] and isinstance(row["reason"],str), "missing rejection reason")
            recent.clear()
            rejection_log.append(row)
        elif tag == "boot_sample":
            pos, velocity = payload(row, sysid)
            stamp = row["stamp_ns"]
            check(row["accepted_ros_ns"]-stamp >= min_age_ms*MS, "premature odometry delivery")
            check(domain["sim_ns"]-250*MS <= stamp <= last["sim_ns"], "packet outside clock lifetime")
            logdelay = zero + round(row["s"]*1.e9) - row["received_ns"]
            check(-2*MS <= logdelay <= 250*MS, "wire receipt and journal disagree")
            if previous is not None:
                dt = stamp-previous["stamp_ns"]
                check(dt > 0 and row["received_ns"] > previous["received_ns"] and
                      row["accepted_ros_ns"] >= previous["accepted_ros_ns"], "sample reversal or duplicate")
                if dt > 160*MS:
                    recent.clear()
            previous = row
            states[stamp] = row, pos, velocity
            entry = {k:v for k,v in row.items() if k not in ("s","event")}
            recent.append(entry)
            samples.append(row)
            stream.update(json.dumps(entry,sort_keys=True,separators=(",",":"),allow_nan=False).encode())
        else:
            check(row["method"] == METHOD and row["error"] is None and row["conflicts"] == 0,
                  "clock mode, conflict or error")
            counters = tuple(row[k] for k in ("valid","matched","raw_count","dropped","conflicts"))
            check(all(type(k) is int and k >= 0 for k in counters), "invalid clock counter")
            check(not snapshots or all(a <= b for a,b in zip(snapshots[-1], counters)),
                  "reversing clock counters")
            snapshots.append(counters)
            check(row["valid"] == len(samples) and row["matched"] >= row["valid"] and
                  row["raw_count"] >= row["valid"] and row["dropped"] >= len(rejection_log),
                  "clock counters at "+tag)
            window = row["odom_offsets"]
            check(len(window) <= len(recent) and (not window or list(recent)[-len(window):] == window),
                  "recorded evidence window differs from observations")
            if tag != "timesync_final" or row["ready"]:
                check(row["ready"] is True and len(window) == 12, "incomplete clock guard at "+tag)
                check(-2*MS <= zero + round(row["s"]*1.e9)-window[-1]["received_ns"] <= 250*MS,
                      "stale preflight window")
            if tag == "timesync_arm":
                if "wait_s" in row:
                    check(0 <= row["wait_s"] < math.inf, "arm waiting interval")
                ground = one(rows, "ground")["local"][:3]
                check(math.dist(ground, window[-1]["enu"]) <= .15, "vehicle moved before arming")
            if tag == "timesync_final":
                closed = True
                check(odom["dropped"] == row["dropped"], "drop counters")
                check(len(rejection_log) in {row["dropped"],min(3,row["dropped"])+row["dropped"]//50},
                      "rejection log sampling")
    check(len(samples) >= 12, "insufficient samples")
    out = dict(accepted=len(samples), wire_sha=stream.hexdigest(), release_min_ms=min_age_ms,
               admitted_at_start=start["valid"], admitted_at_close=final["valid"],
               arm_checks=sum(e["event"]=="timesync_arm" for e in rows),
               dropped_at_close=final["dropped"], conflicts=final["conflicts"], waited=odom["waited"],
               rejected_logged=dict(Counter(e["reason"] for e in rejection_log)),
               closure_verified=closed, clock_gap_s=last["max_gap_s"])
    for key, values in (
        ("period_ms", [(b["stamp_ns"]-a["stamp_ns"])/MS for a,b in zip(samples,samples[1:])]),
        ("receipt_gap_ms", [(b["received_ns"]-a["received_ns"])/MS for a,b in zip(samples,samples[1:])]),
        ("initial_age_ms", [(e["ros_ns"]-e["stamp_ns"])/MS for e in samples]),
        ("admitted_age_ms", [(e["accepted_ros_ns"]-e["stamp_ns"])/MS for e in samples]),
        ("wire_to_log_ms", [(e["received_ns"]-e["source_ns"])/MS for e in samples])):
        out[key] = dict(min=min(values), max=max(values), mean=sum(values)/len(values))
    return out, states


def trace_check(rows, states):
    check(bool(rows), "missing trajectory")
    prev, errors, raw_ages, unique = 0, [], [], set()
    for record in rows:
        stamp = record["odom_ns"]
        check(type(stamp) is int and stamp in states and stamp >= prev, "trajectory has no matching FCU sample")
        row,pos,_ = states[stamp]
        check(type(record["read_end_ns"]) is int and type(record["mono_ns"]) is int and
              record["mono_ns"] <= record["read_end_ns"], "trajectory RPC clocks")
        prev = stamp
        # Recorder calls stamped() after the truth RPCs and before read_end_ns.
        # raw source precedes both publishing and the observer's snapshot.
        check(row["source_ns"] <= record["read_end_ns"] and
              row["received_ns"] <= record["read_end_ns"] + 2*MS, "noncausal trajectory sample")
        error = math.dist(record["local_enu"],pos)
        check(error <= 2.e-5 and math.dist(record["local_enu"],row["enu"]) <= 1.e-8,
              "trajectory ENU differs from accepted FCU position")
        check(record["read_end_ns"]-row["received_ns"] <= 250*MS, "expired trajectory odometry")
        errors.append(error)
        raw_ages.append((record["read_end_ns"]-row["source_ns"])/MS)
        unique.add(stamp)
    return dict(rows=len(rows), distinct_odom=len(unique), repeated_odom=len(rows)-len(unique),
                worst_position_m=max(errors), max_sample_age_at_rpc_end_ms=max(raw_ages))


def verify(folder, min_age_ms=15):
    """Replay one launched route or video. Return a JSON-safe receipt, or raise ValueError.

    The 15 ms release threshold applies to b36 and later. The explicit zero
    setting is for legacy diagnostics. No route score or success flag is read.
    """
    try:
        check(type(min_age_ms) is int and min_age_ms in (0,15), "invalid release threshold")
        root = Path(folder)
        raw = {name:(root/name).read_bytes() for name in
               ("attempt.json","telemetry.launch","events.jsonl","trajectory.jsonl")}
        proof = document(raw["attempt.json"])
        check(proof["stage"] in ("route","video") and proof["start_ok"] is True, "not a launched flight")
        slot = proof["slot"]
        check(type(slot) is int and slot in (0,1,2), "invalid SITL slot")
        launch = ElementTree.fromstring(raw["telemetry.launch"])
        sim = launch.findall("param[@name='/use_sim_time']")
        check(len(sim) == 1 and sim[0].get("value") == "true", "not simulation time")
        nodes = launch.findall("node[@name='mavros']")
        check(len(nodes) == 1 and nodes[0].get("pkg")=="mavros" and nodes[0].get("type")=="mavros_node",
              "missing or duplicate MAVROS")
        args = nodes[0].findall("param")
        opts = {r.get("name"):r.get("value") for r in args}
        fcu = "udp://127.0.0.1:%d@127.0.0.1:%d" % (14550+slot,18570+slot)
        check(len(opts) == len(args) and opts["time/timesync_mode"] == "PASSTHROUGH"
              and float(opts["conn/timesync_rate"]) == 0 and opts["fcu_url"] == fcu
              and int(opts["target_system_id"]) == 1+slot, "MAVROS config")
        out, states = replay(lines(raw["events.jsonl"]),1+slot,min_age_ms)
        out["trajectory"] = trace_check(lines(raw["trajectory.jsonl"]),states)
        out["files"] = {name:sha256(content).hexdigest() for name,content in raw.items()}
        return dict(run=proof["run_id"], stage=proof["stage"], **out)
    except (OSError, TypeError, IndexError, KeyError, AttributeError, OverflowError, struct.error,
            ElementTree.ParseError) as exc:
        raise ValueError("invalid boot evidence: " + str(exc)) from exc


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder",type=Path)
    parser.add_argument("--min-age-ms",type=int,choices=(0,15),default=15)
    args = parser.parse_args()
    print(json.dumps(verify(args.folder,args.min_age_ms),indent=2,sort_keys=True,allow_nan=False))
