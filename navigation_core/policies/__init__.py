"""Shared verifier registry. Strategy names also key the recorded wire format."""

from navigation_core.settings import load

SETTINGS = load("policies")
STRATEGIES = SETTINGS["policies"]
POLICIES = tuple(STRATEGIES)
if POLICIES != tuple("ABCDEFG") or SETTINGS["attempts"] != 2:
    raise ValueError("unexpected strategy order or repair budget")
