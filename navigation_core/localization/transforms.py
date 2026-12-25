"""Rigid transforms use parent_from_child, SI units and xyzw quaternions."""
import math
import numpy as np


def quat_matrix(xyzw):
    norm = np.linalg.norm(xyzw)
    if not 0.97 <= norm <= 1.03:
        raise ValueError("invalid attitude")
    x, y, z, w = np.array(xyzw, dtype=float) / norm
    return np.array([
        [1-2*(y*y+z*z), 2*(x*y-w*z), 2*(x*z+w*y)],
        [2*(x*y+w*z), 1-2*(x*x+z*z), 2*(y*z-w*x)],
        [2*(x*z-w*y), 2*(y*z+w*x), 1-2*(x*x+y*y)]])


def transform(xyz, rot):
    m = np.eye(4)
    m[:3, :3], m[:3, 3] = rot, xyz
    if not np.isfinite(m).all():
        raise ValueError("non-finite transform")
    return m


def mounting(xyz_rpy):
    x, y, z, r, p, h = xyz_rpy
    cr, cp, ch = map(math.cos, (r, p, h))
    sr, sp, sh = map(math.sin, (r, p, h))
    return transform([x, y, z], [
        [ch*cp, ch*sp*sr-sh*cr, ch*sp*cr+sh*sr],
        [sh*cp, sh*sp*sr+ch*cr, sh*sp*cr-ch*sr],
        [-sp, cp*sr, cp*cr]])


def inverse(t):
    return transform(-t[:3, :3].T @ t[:3, 3], t[:3, :3].T)


class Alignment:
    """One stationary anchor only. Never correct the track using simulator poses."""
    def __init__(self, body_from_imu, map_from_body, local_from_imu):
        self.body_from_imu = body_from_imu
        self.imu_from_body = inverse(body_from_imu)
        self.map_from_local = map_from_body @ body_from_imu @ inverse(local_from_imu)

    def convert(self, local_from_imu, world_velocity, imu_gyro):
        body = self.map_from_local @ local_from_imu @ self.imu_from_body
        omega = self.body_from_imu[:3, :3] @ imu_gyro
        sensor_velocity = body[:3, :3].T @ self.map_from_local[:3, :3] @ world_velocity
        linear = sensor_velocity - np.cross(omega, self.body_from_imu[:3, 3])
        return body, linear, omega
