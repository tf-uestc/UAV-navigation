"""ROS-independent navigation logic; physical integration requires Ubuntu tests."""

from pathlib import Path

# catkin can put this package ahead of the research checkout on sys.path.
_root = Path(__file__).resolve().parents[5] if len(Path(__file__).resolve().parents) > 5 else None
if _root and (_root / 'navigation_core/public.py').is_file():
    __path__.insert(0, str(_root / 'navigation_core'))
    from .public import __getattr__
