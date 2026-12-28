"""AirSim 1.0 sensor inputs for the simulation-only ROS planning graph."""
import json
from pathlib import Path
import numpy as np

K = [128., 0., 127.5, 0., 128., 127.5, 0., 0., 1.]
# MAVROS body FLU <- front optical (right, down, forward).
OPTICAL = np.array([[0., 0., 1.], [-1., 0., 0.], [0., -1., 0.]])
y, x = np.indices((256, 256))
RAY_NORM = np.sqrt(1 + ((x - K[2])/K[0])**2 + ((y - K[5])/K[4])**2)


def planar(ranges, limit=100.):
    """DepthPerspective is Euclidean ray length. A saturated ray is not free space."""
    ranges = np.asarray(ranges, dtype=float)
    if ranges.shape != RAY_NORM.shape or not np.isfinite(limit) or limit <= 0:
        raise ValueError("wrong camera or range limit")
    ranges = np.where(np.isfinite(ranges), ranges, 0.)
    valid = (ranges > 0) & (ranges < limit)
    z = np.where(valid, ranges/RAY_NORM, np.nan)
    return z.astype('<f4')


def ego_depth(z):
    # Installed EGO treats zero as a long clear ray. Mark missing pixels
    # below its 0.2 m depth filter instead, so they are skipped.
    z = np.asarray(z)
    if z.shape != RAY_NORM.shape:
        raise ValueError("wrong depth shape")
    z = np.where(np.isfinite(z), z, -1.)
    usable = (z >= .2) & (z < 65.535)
    return np.rint(np.where(usable, z*1000, 1)).astype('<u2')


def optical_pose(position, rotation, offset=1.):
    """ENU vehicle pose in a local map. UAV-ON front camera is 1 m forward."""
    p = np.asarray(position, dtype=float)
    r = np.asarray(rotation, dtype=float)
    if (p.shape != (3,) or r.shape != (3, 3) or not np.isfinite(p).all()
            or not np.isfinite(offset) or not np.allclose(r.T @ r, np.eye(3), atol=1e-6)
            or not np.isclose(np.linalg.det(r), 1.)):
        raise ValueError("invalid body pose")
    return p + r[:, 0]*offset, r @ OPTICAL


def archive(step):
    views = json.loads((Path(step)/"views.json").read_bytes())
    fr = views["frames"][0]
    if (fr["id"] != "view0" or fr["depth_type"] != "range"
            or not np.allclose(views["K"], K, atol=1e-6)):
        raise ValueError("front range camera required")
    with np.load(str(Path(step)/"view0.npz"), allow_pickle=False) as f:
        ranges = f['depth'].astype(float)
    return views, ranges, planar(ranges, views['max_depth'])


def check_archive(root):
    """Check optical conversion against recorded camera extrinsics and 3-D ray lengths."""
    frames = pixels = 0
    error = origin_error = rot_error = 0.
    for step in sorted(Path(root).glob("CabinLake-A4-*/step-*/views.json")):
        v, d, z = archive(step.parent)
        valid = np.isfinite(z)
        if not valid.any():
            raise ValueError("no finite depth at " + str(step.parent))
        error = max(error, float(np.abs((z*RAY_NORM - d)[valid]).max()))
        fr = v['frames'][0]
        # These four-view A4 archives store level nominal body poses.
        yaw = v['origin'][3]
        c, s = np.cos(yaw), np.sin(yaw)
        rot = np.array([[c,-s,0.],[s,c,0.],[0.,0.,1.]])
        origin, axes = optical_pose(v['origin'][:3], rot)
        origin_error = max(origin_error, float(np.linalg.norm(origin-fr['pose'][:3])))
        rot_error = max(rot_error, float(np.linalg.norm(axes-fr['optical_to_world'])))
        if (ego_depth(z)[~valid] != 1).any():
            raise ValueError("invalid ray treated as clear")
        frames += 1
        pixels += int(valid.sum())
    if not frames or error > 1e-4 or origin_error > 1e-3 or rot_error > 1e-5:
        raise ValueError((frames, error, origin_error, rot_error))
    return dict(front_frames=frames, finite_pixels=pixels, max_range_error_m=error,
                max_origin_error_m=origin_error, max_rotation_error=rot_error)


if __name__ == "__main__":
    import sys
    print(json.dumps(check_archive(sys.argv[1])))
