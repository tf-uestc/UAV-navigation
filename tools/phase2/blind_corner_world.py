"""Compatibility entry point. Implementation lives in adapters.gazebo.blind_corner_world."""
from importlib import import_module
from pathlib import Path
import runpy
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
if __name__ == '__main__':
    runpy.run_module('adapters.gazebo.blind_corner_world', run_name='__main__')
else:
    sys.modules[__name__] = import_module('adapters.gazebo.blind_corner_world')
