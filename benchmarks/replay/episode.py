"""Iterate original decision states in order. This layer never synthesizes future views."""
import json
import math

from .dataset import read
from .observation import equivalent


def optional(path):
    return read(path) if path.is_file() else {}


def decode(row):
    try:
        item = json.loads(row.get("reply", ""))
        if isinstance(item, list) and len(item) == 1:
            item = item[0]
        if isinstance(item, dict):
            return item
    except (ValueError, TypeError):
        pass
    return {}


def states(ep):
    """Offset is the number of actions consumed just before this decision.

    The matching trace and evaluator fields are intentionally absent from the yielded observation.
    """
    calls, offset = 0, -1
    trace = read(ep.folder / "actions.json")
    for source in ep.observations(True):
        views = read(source / "views.json")
        origin = views["origin"]
        scan = optional(source / "scan.json")
        if scan:
            offset = scan["captures"][-1]["action_index"]
        else:
            offset = next(i for i in range(offset+1, len(trace)) if equivalent(origin, enu(trace[i])))
        if not equivalent(origin, enu(trace[offset])):
            raise ValueError("mismatched capture pose " + source.name)
        proposals = [read(f) for f in sorted(source.glob("cloud-*.json"))]
        checks = [read(f) for f in sorted(source.glob("verify-*.json"))]
        calls += len(proposals) + len(checks)
        yield dict(folder=source, views=views, origin=origin, offset=offset, used=calls,
                   review=source.name.endswith("-review"), choices=optional(source/"choices.json") or [],
                   proposals=proposals, checks=checks, decision=optional(source/"decision.json"),
                   identity=optional(source/"identity.json"), context=optional(source/"context.json"),
                   response=optional(source/"recognition.json").get("response") or {})


def enu(step):
    x, y, z = step["ned"]
    return [y, x, -z, math.pi / 2 - step["yaw"]]
