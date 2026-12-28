"""Load our JSON subset of YAML 1.2 without adding a runtime dependency."""

import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def load(name):
    if name not in ("policies", "gazebo", "uav_on", "adaptive", "robust_recovery", "continuous"):
        raise ValueError("unknown configuration")
    return json.loads((ROOT / "configs" / (name + ".yaml")).read_bytes())
