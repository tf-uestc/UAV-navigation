"""Compatibility entry point. Implementation lives in benchmarks.uav_on.evaluator."""
from importlib import import_module
from pathlib import Path
import runpy
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
if __name__ == '__main__':
    runpy.run_module('benchmarks.uav_on.evaluator', run_name='__main__')
else:
    sys.modules[__name__] = import_module('benchmarks.uav_on.evaluator')
