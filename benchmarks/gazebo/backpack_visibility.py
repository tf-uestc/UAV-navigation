"""Score rendered backpack pixels against simulator geometry, for offline evaluation only."""

import json
import math

import cv2
import numpy as np


def read(path):
    return json.loads(path.read_text())


def object_pixels(rgb, depth, intrinsics, pose, offset, world):
    """Color and independent three-dimensional support from registered onboard images."""
    hsv = cv2.cvtColor(rgb, cv2.COLOR_BGR2HSV)
    hue = hsv[:, :, 0].astype(int)
    saturated = (hsv[:, :, 1] > 85) & (hsv[:, :, 2] > 45)
    x, y, z, yaw = pose
    masks = {}
    usable = np.nan_to_num(depth, nan=0.0, posinf=0.0, neginf=0.0)
    for color, near_hue in (("red", np.minimum(hue, 180 - hue) <= 10), ("blue", abs(hue - 117) <= 18)):
        r, c = np.nonzero(saturated & near_hue & (usable > 0.2) & (usable < 12))
        d = depth[r, c]
        lateral = (intrinsics[2] - c) * d / intrinsics[0]
        wx = x + offset[0] + d * math.cos(yaw) - lateral * math.sin(yaw)
        wy = y + offset[1] + d * math.sin(yaw) + lateral * math.cos(yaw)
        wz = z + (intrinsics[5] - r) * d / intrinsics[4]
        tx, ty, tz = world[color]
        same = (np.hypot(wx - tx, wy - ty) <= 0.43) & (abs(wz - tz) <= 0.36)
        masks[color] = (r[same], c[same])
    return masks


def load_frame(folder, views, idx, offset, world):
    frame = views["frames"][idx]
    rgb = cv2.imread(str(folder / (frame["id"] + ".jpg")))
    depth = np.load(str(folder / (frame["id"] + ".npz")))["depth"]
    return rgb, object_pixels(rgb, depth, views["K"], frame["pose"], offset, world)


def classify(folder, views, entry, offset, world):
    if not isinstance(entry, dict) or not offset:
        return "uncertain"
    idx = entry.get("view")
    box = entry.get("box") or entry.get("bbox_2d")
    if (
        type(idx) is not int
        or not 0 <= idx < len(views["frames"])
        or not isinstance(box, list)
        or len(box) != 4
    ):
        return "uncertain"
    if not all(type(v) in (int, float) and math.isfinite(v) for v in box):
        return "uncertain"
    rgb, masks = load_frame(folder, views, idx, offset, world)
    h, w = rgb.shape[:2]
    x1, y1, x2, y2 = np.array(box) * [w, h, w, h] / 1000
    candidates = []
    for color, (r, c) in masks.items():
        inside = int(((c >= x1) & (c <= x2) & (r >= y1) & (r <= y2)).sum())
        if inside >= 10 and inside >= 0.15 * max(1, (x2 - x1) * (y2 - y1)) and inside >= 0.18 * len(c):
            candidates.append(color)
    return candidates[0] if len(candidates) == 1 else "uncertain"
