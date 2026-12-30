"""Strict decoding of ROS message fields without a ROS installation."""
from operator import index

import numpy as np


MAX_NS = np.iinfo(np.int64).max
MAX_POINTS = 65536


def integer(value, upper=MAX_NS, lower=0):
    if isinstance(value, (bool, np.bool_)):
        raise ValueError("boolean in integer field")
    try:
        number = int(index(value))
    except TypeError:
        raise ValueError("non-integer ROS field") from None
    if not lower <= number <= upper:
        raise ValueError("integer field out of bounds")
    return number


def stamp(message, frame):
    header = message.header
    if header.frame_id != frame:
        raise ValueError("unexpected sensor frame")
    t = header.stamp
    # ROS 1 and ROS 2 have different field spellings. Never round epoch times
    # through a floating-point count of seconds.
    if hasattr(t, "secs") and not hasattr(t, "sec"):
        sec, ns = t.secs, t.nsecs
    elif hasattr(t, "sec") and not hasattr(t, "secs"):
        sec, ns = t.sec, t.nanosec
    else:
        raise ValueError("ambiguous ROS timestamp")
    return integer(integer(sec) * 10**9 + integer(ns, 999999999), lower=1)


def livox(message, start, lidar_id, accepted_tags):
    if integer(message.timebase, lower=1) != start:
        raise ValueError("Livox timebase differs from synchronized header")
    if integer(message.lidar_id, 255) != integer(lidar_id, 255):
        raise ValueError("unexpected Livox device")
    count = integer(message.point_num, MAX_POINTS, 1)
    if count != len(message.points):
        raise ValueError("Livox point count mismatch")
    allowed = frozenset(integer(v, 255) for v in accepted_tags)
    # Keep integer timing separate from floating-point coordinates. The fast
    # path handles native ROS Python ints; other scalar types get strict checks.
    def metadata(point):
        values = point.offset_time, point.tag, point.line, point.reflectivity
        if (type(values[0]) is int and type(values[1]) is int and
                type(values[2]) is int and type(values[3]) is int):
            return values
        return tuple(integer(v) for v in values)

    quality = np.asarray([metadata(p) for p in message.points], dtype=np.int64)
    if (np.any(quality < 0) or np.any(quality[:, 0] > 2**32 - 1) or
            np.any(quality[:, 1:] > 255)):
        raise ValueError("invalid Livox timing or quality fields")
    if not np.all(np.isin(quality[:, 1], tuple(allowed))):
        raise ValueError("unapproved Livox point tag")
    xyz = np.asarray([(p.x, p.y, p.z) for p in message.points], dtype=float)
    return xyz, quality[:, 0]


def _layout(message, pixel_bytes, step):
    width, height = integer(message.width, lower=1), integer(message.height, lower=1)
    row = integer(step, lower=width * pixel_bytes)
    data = memoryview(message.data).cast("B")
    if len(data) != row * height:
        raise ValueError("invalid padded row layout")
    if message.is_bigendian not in (True, False):
        raise ValueError("invalid byte order")
    return (height, width), row, data, ">" if message.is_bigendian else "<"


def point_cloud2(message, offset_field_ns):
    step = integer(message.point_step, lower=1)
    shape, row, data, order = _layout(message, step, message.row_step)
    count = integer(shape[0] * shape[1], MAX_POINTS, 1)
    # PointField datatypes INT8 through FLOAT64. Respect field offsets, row
    # padding and byte order rather than assuming packed XYZ32.
    sizes = (0, 1, 1, 2, 2, 4, 4, 4, 8)
    fields = {}
    spans = []
    for field in message.fields:
        code = integer(field.datatype, 8, 1)
        offset = integer(field.offset)
        size = integer(field.count, lower=1)
        end = offset + sizes[code] * size
        if not field.name or field.name in fields or end > step:
            raise ValueError("invalid PointField layout")
        spans.append((offset, end))
        fields[field.name] = (offset, code, size)
    spans.sort()
    if any(a[1] > b[0] for a, b in zip(spans, spans[1:])):
        raise ValueError("overlapping PointFields")

    def column(name, types):
        if name not in fields:
            raise ValueError("missing PointField " + name)
        start, code, size = fields[name]
        if size != 1 or code not in types:
            raise ValueError("invalid scalar PointField " + name)
        return np.ndarray(shape, dtype=order + types[code], buffer=data,
                          offset=start, strides=(row, step)).ravel()

    xyz = np.column_stack([column(axis, {7: "f4", 8: "f8"}) for axis in "xyz"])
    if offset_field_ns is None:
        if {"time", "t", "timestamp", "timestamp_ns", "offset_time",
                "offset_ns", "time_offset", "time_offset_ns"} & fields.keys():
            raise ValueError("undeclared point timing")
        offsets = np.zeros(count, dtype=np.int64)
    else:
        offsets = column(offset_field_ns, {6: "u4"}).astype(np.int64)
    return xyz.astype(float), offsets


def camera_intrinsics(rgb, info, model):
    if rgb.encoding not in ("rgb8", "bgr8"):
        raise ValueError("expected RGB8 or BGR8")
    shape, _, _, _ = _layout(rgb, 3, rgb.step)
    if shape != (integer(info.height), integer(info.width)):
        raise ValueError("camera calibration size mismatch")
    if any(getattr(info, name, 0) not in (0, 1) for name in ("binning_x", "binning_y")):
        raise ValueError("supply intrinsics adjusted for image binning")
    roi = getattr(info, "roi", None)
    if roi is not None and (roi.x_offset or roi.y_offset or
                            (roi.height, roi.width) not in ((0, 0), shape)):
        raise ValueError("supply intrinsics adjusted for the camera ROI")

    def field(name):
        value = getattr(info, name) if hasattr(info, name) else getattr(info, name.lower())
        return np.asarray(value, dtype=float)

    if model == "K":
        if np.any(field("D") != 0.):
            raise ValueError("raw distorted image requires rectification")
        k = field("K").reshape(3, 3)
    elif model == "P":
        p = field("P").reshape(3, 4)
        if np.any(p[:, 3] != 0.):
            raise ValueError("expected monocular rectified projection")
        k = p[:, :3]
    else:
        raise ValueError("explicit CameraInfo K or P required")
    return shape, k


def slant_depth(message, camera, uint16_unit_m, *, reject_constant=False):
    if message.encoding == "32FC1":
        code, unit = "f4", 1.
    elif message.encoding == "16UC1" and uint16_unit_m is not None:
        code, unit = "u2", uint16_unit_m
    else:
        raise ValueError("unknown axial depth encoding or unit")
    stride = np.dtype(code).itemsize
    shape, row, data, order = _layout(message, stride, message.step)
    if shape != (camera.height, camera.width):
        raise ValueError("depth is not registered to the RGB image")
    z = np.ndarray(shape, dtype=order + code, buffer=data, strides=(row, stride)).astype(float)
    z[~np.isfinite(z) | (z <= 0)] = np.nan
    if reject_constant:
        valid = z[np.isfinite(z)]
        if not valid.size or valid.min() == valid.max():
            raise ValueError("empty or constant axial depth")
    k = camera.K
    x = (np.arange(camera.width) - k[0, 2]) / k[0, 0]
    y = (np.arange(camera.height) - k[1, 2]) / k[1, 1]
    return z * unit * np.sqrt(1. + x ** 2 + y[:, None] ** 2)
