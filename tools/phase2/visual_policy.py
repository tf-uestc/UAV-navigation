"""Legacy imports for existing experiment scripts."""
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from navigation_core.policies import POLICIES
from navigation_core.policies.context import bearings, context, crop_observations, dump, prediction, prior_state, read
from navigation_core.policies.verification import ObservationPolicy
