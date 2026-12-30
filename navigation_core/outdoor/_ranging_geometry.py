"""Camera-time projection for range estimators. All distances are in metres."""
from dataclasses import dataclass
from typing import Optional, Tuple

import numpy as np

from .contracts import Estimate, TargetView


FRESH_NS = 200_000_000
HISTORY_NS = 1_000_000_000


def box_pixels(view):
    """Continuous half-open rectangle, with the same pixel convention as K."""
    lo, hi = np.asarray(view.box).reshape(2, 2) * (
        np.array([view.camera.width, view.camera.height]) / 1000.)
    return (lo + hi) / 2., (hi - lo) / 2.


@dataclass(frozen=True)
class Returns:
    xyz: np.ndarray   # observed surface in ENU
    uv: np.ndarray    # image pixels
    xy: np.ndarray    # image offset divided by box half-size
    z: np.ndarray     # optical Z for segmentation only
    age: np.ndarray   # camera time minus scan time, ns
    row: np.ndarray   # row in the measured scan, unique together with age

    def take(self, index):
        return Returns(self.xyz[index], self.uv[index], self.xy[index],
                       self.z[index], self.age[index], self.row[index])

    def inside(self, radius=1.):
        return np.all((self.xy >= -radius) & (self.xy < radius), axis=1)

    def pixels(self):
        return len(np.unique(np.floor(self.uv), axis=0))

    def unique(self):
        """Keep each physical return once. Newest scans were projected first."""
        _, first = np.unique(self.xyz, axis=0, return_index=True)
        return self.take(first)


def project(view: TargetView, *, history=False) -> Tuple[Optional[Returns], str]:
    """Retain a collar for background tests. A historical scan cannot stand alone."""
    cam, scans = view.camera, view.scans
    if not scans:
        return None, "no_scan"
    age = cam.stamp_ns - scans[-1].stamp_ns
    if age < 0 or age > FRESH_NS:
        return None, "unsynchronized_scan"
    center, half = box_pixels(view)
    blocks = []
    for scan in reversed(scans if history else scans[-1:]):
        age = cam.stamp_ns - scan.stamp_ns
        if age > HISTORY_NS:
            break
        # Each cloud was placed in ENU at acquisition. The current camera,
        # not the scanner origin or pose, defines visibility and slant range.
        uv, z = cam.project(scan.points_enu)
        visible = ((z > 1e-6) & (uv[:, 0] >= 0.) & (uv[:, 0] < cam.width)
                   & (uv[:, 1] >= 0.) & (uv[:, 1] < cam.height)
                   & np.all(np.abs(uv - center) < 1.6 * half, axis=1))
        if np.any(visible):
            pixels = uv[visible]
            blocks.append((scan.points_enu[visible], pixels, (pixels - center) / half,
                           z[visible], np.full(len(pixels), age, dtype=np.int64),
                           np.flatnonzero(visible)))
    if not blocks:
        return None, "no_visible_return"
    points = Returns(*(np.concatenate(column) for column in zip(*blocks)))
    inside = points.inside()
    if not np.any(inside):
        return None, "empty_box"
    if not np.any(inside & (points.age <= FRESH_NS)):
        return None, "no_fresh_support"
    return points, ""


def reject(reason, support=0, source="lidar"):
    return Estimate(None, None, source, 0., int(support), reason)


def hit(xyz, confidence, support, center=None):
    return Estimate(tuple(map(float, xyz)), None if center is None else tuple(map(float, center)),
                    "lidar", float(confidence), int(support))
