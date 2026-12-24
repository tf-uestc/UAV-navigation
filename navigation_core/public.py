"""Lazy exports for existing phase-2 callers without importing OpenCV at startup."""

from importlib import import_module


def __getattr__(name):
    module = {
        "unproject": "geometry.projection",
        "SearchPolicy": "exploration.search",
        "rasterize": "exploration.grid",
        "scaled_candidates": "exploration.grid",
        "SCALE": "exploration.grid",
        "RES": "exploration.grid",
    }.get(name)
    if not module:
        raise AttributeError(name)
    return getattr(import_module("navigation_core." + module), name)
