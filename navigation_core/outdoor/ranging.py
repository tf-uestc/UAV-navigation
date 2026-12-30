"""Outdoor range estimation from a detector rectangle and measured sensor data."""
from dataclasses import replace

import numpy as np

from .contracts import Estimate, TargetView
from ._ranging_clusters import clustered
from ._ranging_depth import near_depth
from ._ranging_geometry import hit, project, reject


__all__ = ("estimate", "near_depth")


def _baseline(camera, box):
    """R1. Actual hit nearest the full-box median slant range."""
    ranges = np.linalg.norm(box.xyz - camera.origin, axis=1)
    median = np.median(ranges)
    index = np.lexsort((np.linalg.norm(box.xy, axis=1), abs(ranges - median)))[0]
    spread = np.median(abs(ranges - median))
    confidence = .65 * min(1., box.pixels() / 6.) / (1. + spread / (.15 + .04 * median))
    return hit(box.xyz[index], confidence, len(ranges))


def _reliable(box):
    """R2. Give laser measurements priority only after a central consistency test."""
    central = box.inside(.55)
    if not np.any(central):
        return reject("no_central_support", len(box.z))
    core = box.take(central) if np.count_nonzero(central) >= 3 else box
    median = np.median(core.z)
    tolerance = .12 + .035 * median
    consistent = abs(core.z - median) <= tolerance
    support = np.count_nonzero(consistent)
    if support < .7 * len(core.z):
        return reject("mixed_depths", support)
    group = core.take(consistent)
    pixels = group.pixels()
    if pixels < 3 or not np.any(group.inside(.55)):
        return reject("insufficient_support", support)
    residual = abs(group.z - median) / tolerance
    index = np.argmin(np.linalg.norm(group.xy, axis=1) + .25 * residual)
    confidence = (.55 + .4 * min(pixels / 10., 1.)) * np.mean(consistent)
    return hit(group.xyz[index], confidence, support)


def _laser(view, mode):
    if mode not in ("R1", "R2", "R3", "R4", "R5"):
        raise ValueError("unsupported ranging mode: " + str(mode))
    points, reason = project(view, history=mode == "R5")
    if points is None:
        return reject(reason)
    if mode in ("R3", "R4", "R5"):
        return clustered(view, points, mode)
    box = points.take(points.inside())
    if mode == "R1":
        return _baseline(view.camera, box)
    return _reliable(box.unique())


def estimate(view: TargetView, mode: str, *, base="R3", depth_view=None) -> Estimate:
    """R7 preserves the frozen laser mode and only supplements abstentions.

    R0 and R6 belong to their external adapters. A successful fallback retains
    the original laser rejection reason for auditing.
    """
    laser = _laser(view, base if mode == "R7" else mode)
    if mode != "R7":
        return laser
    return supplement(laser,view,depth_view)


def supplement(laser: Estimate,view: TargetView,depth_view=None) -> Estimate:
    """Permit delayed access to an optional native-resolution depth packet."""
    if laser.surface_enu is not None:
        return laser
    native = view if depth_view is None else depth_view
    if depth_view is not None:
        a, b = view.camera, native.camera
        def normalized(c):
            return (c.K[:2]+np.array([[0,0,.5],[0,0,.5]]))/[[c.width],[c.height]]
        if (view.box != native.box or abs(a.stamp_ns-b.stamp_ns) > 20_000_000
                or a.name != b.name or not np.allclose(a.origin,b.origin,atol=1e-6,rtol=0)
                or not np.allclose(a.optical_to_enu,b.optical_to_enu,atol=1e-6,rtol=0)
                or not np.allclose(normalized(a),normalized(b),atol=1e-7,rtol=0)):
            return reject("unaligned_depth", source="lidar+near_depth")
    depth = near_depth(native)
    if depth.surface_enu is not None:
        return replace(depth, reason="near_depth_fallback:" + laser.reason)
    return reject("lidar:" + laser.reason + "|near_depth:" + depth.reason,
                  source="lidar+near_depth")
