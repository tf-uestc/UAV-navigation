"""Load the canonical package when a legacy script puts tools/phase2 first."""
from pathlib import Path
import sys

_root = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(_root))
__path__ = [str(_root / 'navigation_core'), str(_root / 'ws/src/uav_vln_bringup/scripts/navigation_core')]
from navigation_core.public import __getattr__
