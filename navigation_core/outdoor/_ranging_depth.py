"""Conservative near-field support from a camera-aligned slant range image."""
import numpy as np

from ._ranging_geometry import box_pixels, reject
from .contracts import Estimate, TargetView


def _consistent_surface(slant, axial, near, core):
    # A constant-Z plane is not a constant-range surface off-axis. Choose the
    # representation with smaller relative robust scatter in the near core.
    candidates = []
    for values in (slant, axial):
        sampled = values[near & core]
        median = np.median(sampled)
        tolerance = .035 + .035 * median
        residual = abs(values - median) / tolerance
        scatter = np.median(residual[near & core])
        candidates.append((scatter, near & (residual <= 1.)))
    return min(candidates, key=lambda pair: pair[0])


def near_depth(view: TargetView) -> Estimate:
    """Independent depth observation. Never modifies or consults laser returns."""
    source = "near_depth"
    if view.depth_m is None:
        return reject("missing_depth", source=source)
    center, half = box_pixels(view)
    left, top = np.ceil(center - .85 * half).astype(int)
    right, bottom = np.ceil(center + .85 * half).astype(int)
    u, v = np.meshgrid(np.arange(left, right), np.arange(top, bottom))
    x, y = (u - center[0]) / half[0], (v - center[1]) / half[1]
    core = (x >= -.5) & (x < .5) & (y >= -.5) & (y < .5)
    if np.count_nonzero(core.any(axis=0)) < 3 or np.count_nonzero(core.any(axis=1)) < 3:
        return reject("depth_box_too_small", source=source)
    samples = view.depth_m[top:bottom, left:right]
    near = np.isfinite(samples) & (samples >= .30) & (samples <= 3.)
    support = np.count_nonzero(near & core)
    # All invalid, far and missing pixels remain in the occupancy denominator.
    if support < 9 or np.mean(near[core]) < .8 or np.mean(near) < .45:
        return reject("insufficient_near_pixels", support, source)
    cam = view.camera
    k = cam.K
    slant = np.where(near, samples, 0.).astype(float)
    axial = slant / np.sqrt(1. + ((u - k[0, 2]) / k[0, 0]) ** 2
                            + ((v - k[1, 2]) / k[1, 1]) ** 2)
    scatter, mask = _consistent_surface(slant, axial, near, core)
    if scatter > .45 or np.mean(mask[core]) < .75:
        return reject("inconsistent_near_depth", np.count_nonzero(mask & core), source)

    # Lazy import keeps all laser-only modes independent of OpenCV.
    import cv2
    _, labels = cv2.connectedComponents(mask.astype(np.uint8), connectivity=8)
    largest = np.argmax(np.bincount(labels[core & mask]))
    patch = labels == largest
    support = np.count_nonzero(patch)
    core_ratio, coverage = np.mean(patch[core]), np.mean(patch)
    spans = [np.mean(np.mean(patch, axis=i) >= .1) for i in (0, 1)]
    if (core_ratio < .75 or coverage < .45 or
            min(spans) < .6 or
            any(np.mean(patch[horizontal & vertical]) < .2
                for horizontal in (x < 0, x >= 0) for vertical in (y < 0, y >= 0))):
        return reject("fragmented_near_depth", support, source)
    radius = np.where(patch, x * x + y * y, np.inf)
    index = np.unravel_index(np.argmin(radius), radius.shape)
    if radius[index] > .2 ** 2:
        return reject("no_central_depth", support, source)
    ray = cam.rays([u[index], v[index]])
    surface = cam.origin + ray * slant[index]
    confidence = .85 * np.sqrt(core_ratio * coverage) * (1. - .4 * scatter)
    return Estimate(tuple(map(float, surface)), None, source, float(confidence), int(support))
