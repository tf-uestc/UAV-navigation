"""Project bearings or calibrated optical rays with robust foreground depth."""

import math

import cv2
import numpy as np


def unproject(frame, intrinsic, u, v, depth):
    """Optical pixels -> ENU points, including side and downward cameras."""
    a, b = (u - intrinsic[2]) / intrinsic[0], (v - intrinsic[5]) / intrinsic[4]
    ray = np.stack([a, b, np.ones_like(a)], axis=-1)
    if frame["depth_type"] == "range":
        ray = ray / np.linalg.norm(ray, axis=-1, keepdims=True)
    elif frame["depth_type"] != "planar":
        raise ValueError("unknown depth convention")
    return frame["pose"][:3] + (ray * np.asarray(depth)[..., None]) @ np.array(frame["optical_to_world"]).T


def project(folder, views, entry, sample_mask=None, full_masked_box=False):
    if not isinstance(entry, dict):
        return None
    idx = entry.get("view")
    box = entry.get("box")
    if (
        type(idx) is not int
        or not 0 <= idx < len(views["frames"])
        or not isinstance(box, list)
        or len(box) != 4
    ):
        return None
    if any(type(v) not in (int, float) or not math.isfinite(v) for v in box):
        return None
    x1, y1, x2, y2 = box
    if not (0 <= x1 < x2 <= 1000 and 0 <= y1 < y2 <= 1000):
        return None
    frame = views["frames"][idx]
    dep = np.load(str(folder / (frame["id"] + ".npz")))["depth"]
    h, w = dep.shape
    if sample_mask is not None and sample_mask.shape != dep.shape:
        sample_mask = cv2.resize(
            sample_mask.astype(np.uint8), (w, h), interpolation=cv2.INTER_NEAREST
        ).astype(bool)
    a, b, c, d = np.rint(np.array(box) * [w, h, w, h] / 1000).astype(int)
    # Central pixels reduce background depth for thin objects. Several coherent
    # pixels must support a range; a model box alone is never a confirmation.
    dx, dy = (c - a) // 5, (d - b) // 5
    if full_masked_box:
        if sample_mask is None:
            raise ValueError("full box projection requires an appearance mask")
        dx = dy = 0
    roi = dep[b + dy : d - dy, a + dx : c - dx]
    valid = np.isfinite(roi) & (roi > 0.22) & (roi < views.get("max_depth", 10.0))
    if sample_mask is not None:
        valid &= sample_mask[b + dy : d - dy, a + dx : c - dx]
    rr, cc = np.where(valid)
    if len(rr) < 8:
        return None
    val = roi[rr, cc]
    near = float(np.percentile(val, 30))
    use = np.abs(val - near) < max(0.12, 0.045 * near)
    if use.sum() < 8:
        return None
    if full_masked_box and (use.sum() < 24 or len(np.unique(cc[use])) < 2 or len(np.unique(rr[use])) < 3):
        return None
    u = float(np.median(cc[use])) + a + dx
    v = float(np.median(rr[use])) + b + dy
    distance = float(np.median(val[use]))
    if "optical_to_world" in frame:
        world = unproject(frame, views["K"], u, v, distance)
        dx, dy = world[:2] - frame["pose"][:2]
        return dict(
            view=idx,
            box=box,
            stamp=frame["stamp"],
            observer=frame["pose"],
            x=round(float(world[0]), 3),
            y=round(float(world[1]), 3),
            z=round(float(world[2]), 3),
            support=int(use.sum()),
            yaw=math.atan2(dy, dx),
        )
    x, y, z, yaw = frame["pose"]
    k = views["K"]
    left = (k[2] - u) * distance / k[0]
    return dict(
        view=idx,
        box=box,
        stamp=frame.get("stamp"),
        observer=frame["pose"],
        x=round(x + distance * math.cos(yaw) - left * math.sin(yaw), 3),
        y=round(y + distance * math.sin(yaw) + left * math.cos(yaw), 3),
        z=round(z + (k[5] - v) * distance / k[4], 3),
        support=int(use.sum()),
        yaw=yaw + math.atan2(left, distance),
    )
