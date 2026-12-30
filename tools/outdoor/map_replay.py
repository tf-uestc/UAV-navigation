"""Read-only replay of a calibrated Livox message export. No ROS node or topic I/O."""
import argparse
from dataclasses import asdict
from hashlib import sha256
import json
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from adapters.ros.map_replay import livox_session
from adapters.ros.outdoor import SensorReader, SensorRig
from navigation_core.outdoor.map_replay import Geometry, Packet
from .map_series import recorded_livox
from .map_window import HEADER_SHA, compiled_window


def _load(raw):
    def unique(items):
        obj = dict(items)
        if len(obj) != len(items):
            raise ValueError("duplicate packet field")
        return obj

    def invalid(_):
        raise ValueError("nonfinite packet field")

    return json.loads(raw, object_pairs_hook=unique, parse_constant=invalid)


def _message(obj):
    if isinstance(obj, dict):
        return SimpleNamespace(**{key: _message(value) for key, value in obj.items()})
    if isinstance(obj, list):
        return [_message(value) for value in obj]
    return obj


def _file(path):
    if not path.is_file() or path.is_symlink():
        raise ValueError("expected a regular local file")
    return path.open("rb")


def _summary(snapshot):
    cells = snapshot.cells
    return dict(packet=asdict(snapshot.packet), lo=snapshot.lo, shape=snapshot.shape,
                groups=snapshot.groups, previous_fresh=snapshot.previous_fresh,
                first_ns=snapshot.first_ns, last_ns=snapshot.last_ns, rays_sha=snapshot.rays_sha,
                grid_sha=sha256(snapshot.data).hexdigest(),
                unknown=int(np.count_nonzero((cells & 7) == 0)),
                observed_clear=int(np.count_nonzero((cells & 7) == 1)),
                occupied=int(np.count_nonzero((cells & 7) > 1)),
                inflated=int(np.count_nonzero(cells & 8)), usable=int(np.count_nonzero(cells == 1)))


def replay(manifest_path: Path, records_path: Path, manifest_sha: str, *, prepare_next=False):
    """Validate the pinned local inputs. Stop at the first invalid packet, never skip it."""
    with _file(manifest_path) as stream:
        raw = stream.read()
    if sha256(raw).hexdigest() != manifest_sha:
        raise ValueError("configuration digest mismatch")
    m = _load(raw)
    if (set(m) != {"format", "clock_id", "rig", "lidar_id", "accepted_tags", "min_interval_ns",
                   "geometry", "count", "records_sha"} or m["format"] != "livox-grid-1"
            or type(m["count"]) is not int or m["count"] <= 0):
        raise ValueError("incomplete map export")
    options = {name: m[name] for name in ("lidar_id", "accepted_tags", "min_interval_ns")}
    rig = SensorRig(**m["rig"])
    source = livox_session(rig, m["clock_id"], **options)
    geometry = Geometry(**m["geometry"])
    with _file(records_path) as records:
        frozen = sha256()
        count = 0
        for row in records:
            frozen.update(row)
            count += 1
        if count != m["count"] or frozen.hexdigest() != m["records_sha"]:
            raise ValueError("record count or digest mismatch")
        records.seek(0)
        trail, consumed = sha256(), sha256()
        def inputs():
            for row in records:
                consumed.update(row)
                data = _load(row)
                if (set(data) != {"clock_id", "calibration_id", "packet", "odometry", "message"}
                        or data["clock_id"] != source.clock_id
                        or data["calibration_id"] != source.calibration_id):
                    raise ValueError("unbound measurement source")
                packet = Packet(**data["packet"])
                reader = SensorReader(rig, _message(data["odometry"]), clock_id=source.clock_id,
                                      now_ns=packet.arrival_ns)
                yield reader, _message(data["message"]), packet

        done = 0
        with compiled_window() as exe, recorded_livox(exe, geometry, source, prepare_next=prepare_next,
                                                    **options) as series:
            try:
                for snapshot in series(inputs(), confirmed=True):
                    last = _summary(snapshot)
                    trail.update(json.dumps(last, sort_keys=True, separators=(",", ":")).encode()+b"\n")
                    done += 1
            except (ValueError, TypeError, KeyError, AttributeError, OverflowError) as exc:
                raise ValueError("invalid physical packet %d" % (done+1)) from exc
        if done != count or frozen.digest() != consumed.digest():
            raise ValueError("record stream changed during verification")
    return dict(count=count, source=asdict(source), manifest_sha=manifest_sha, header_sha=HEADER_SHA,
                records_sha=frozen.hexdigest(), history_sha=trail.hexdigest(), last=last)


if __name__ == "__main__":
    command = argparse.ArgumentParser(description=__doc__)
    command.add_argument("manifest", type=Path)
    command.add_argument("records", type=Path)
    command.add_argument("--manifest-sha", required=True)
    command.add_argument("--prepare-next", action="store_true",
                         help="prepare at most one following recorded packet while the window updates")
    args = command.parse_args()
    print(json.dumps(replay(args.manifest, args.records, args.manifest_sha,
                            prepare_next=args.prepare_next), sort_keys=True))
