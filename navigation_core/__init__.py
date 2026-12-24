"""Common navigation logic and the original standalone flight-control math."""

from pathlib import Path
from .public import __getattr__ as __getattr__

# The low-level, dependency-free modules also ship with the standalone catkin package.
__path__.append(str(Path(__file__).resolve().parents[1] / "ws/src/uav_vln_bringup/scripts/navigation_core"))
