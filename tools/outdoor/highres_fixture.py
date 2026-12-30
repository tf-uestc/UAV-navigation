"""Q4. Isolated, later native Scene exposures at measured stationary camera poses."""
import argparse
import copy
from hashlib import sha256
import json
import math
from pathlib import Path
import time
from types import SimpleNamespace

import cv2
import numpy as np

from adapters.airsim.geometry import matrix, optical
from adapters.airsim.sim import CAMERAS, NED_ENU, OPTICAL_FRD, Pose
from adapters.airsim.stack import Stack
from adapters.airsim.stream import DRONE, connect, estimated, quaternion, xyz
from navigation_core.outdoor.contracts import CameraModel
from .probe import EXE, locate
from .sensors import K512


VERSION = "native-scene-1024-2"
K1024 = np.array([[512., 0., 511.5], [0., 512., 511.5], [0., 0., 1.]])


def _json(data):
    return json.dumps(data, sort_keys=True, separators=(",", ":"), allow_nan=False).encode()


def digest(path):
    return sha256(path.read_bytes()).hexdigest()


def _new(path, content):
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("xb") as stream:
        stream.write(content)


def _image(raw, size):
    bgr = cv2.imdecode(np.frombuffer(raw, np.uint8), cv2.IMREAD_UNCHANGED)
    if bgr is None or bgr.dtype != np.uint8 or bgr.shape != (size, size, 3):
        raise ValueError("unexpected native RGB layout")
    return bgr


def native_settings(base):
    """Private copy only. Keep physical mounts and all Scene settings except resolution."""
    cfg = copy.deepcopy(base)
    if set(cfg["Vehicles"]) != {DRONE} or cfg["LocalHostIp"] != "127.0.0.1":
        raise ValueError("local single fixture required")
    vehicle = cfg["Vehicles"][DRONE]
    if vehicle["VehicleType"] != "SimpleFlight":
        raise ValueError("requires simple stationary fixture")
    cameras = {}
    for index, (_, offset, yaw, pitch) in enumerate(CAMERAS):
        c = vehicle["Cameras"][str(index)]
        if (tuple(c[k] for k in "XYZ"), c["Yaw"], c["Pitch"], c["Roll"]) != (offset, yaw, pitch, 0):
            raise ValueError("unexpected fixed mount")
        scene = [s for s in c["CaptureSettings"] if s["ImageType"] == 0]
        if len(scene) != 1 or any(scene[0][k] != v for k, v in
                                  (("Width", 512), ("Height", 512), ("FOV_Degrees", 90))):
            raise ValueError("unexpected original Scene calibration")
        c["CaptureSettings"] = [dict(scene[0], Width=1024, Height=1024)]
        cameras[str(index)] = c
    vehicle["Cameras"] = cameras
    cfg["PhysicsEngineName"] = "ExternalPhysicsEngine"
    return cfg


class _NativeFixture(Stack):
    """Specialize only the private UE launch, leaving Stack and its base profile untouched."""
    def start(self, name, cmd, cwd=None, env=None, user=None):
        if (name != "ue" or self.px4 or self.ego or self.lidar or self.procs or
                self.args.motion != "fixture" or not self.args.sensor_fixture or
                self.args.controller != "simpleflight"):
            raise RuntimeError("unexpected fixture process")
        home = Path(self.tmp.name)
        base = home / "settings.json"
        switches = [arg for arg in cmd if arg.startswith("--settings=")]
        if (switches != ["--settings=" + str(base)] or base.is_symlink() or
                base.read_bytes() != (self.out / "settings.json").read_bytes()):
            raise RuntimeError("unexpected private settings path")
        data = _json(native_settings(json.loads(base.read_bytes())))
        path = home / "native-scene.json"
        _new(path, data)
        path.chmod(0o644)
        _new(self.out / path.name, data)
        args = ["--settings=" + str(path) if arg == switches[0] else arg for arg in cmd]
        super().start(name, args, cwd, env, user)


def fixture(folder):
    args = SimpleNamespace(upstream=Path("outside/UAV_ON"), scene="CabinLake",
                           controller="simpleflight", motion="fixture", sensor_fixture=True,
                           ue_user="uavsim", ue_bin=EXE)
    return _NativeFixture(args, Pose((0., 0., 0.), 0.), folder)


def _station(meta, size):
    if (type(meta["camera"]) != int or meta["camera"] not in range(len(CAMERAS)) or
            any(type(meta[k]) != int for k in ("first_ns", "time_ns", "last_ns")) or
            not 0 < meta["first_ns"] <= meta["time_ns"] <= meta["last_ns"]):
        raise ValueError("invalid stationary exposure time")
    p = np.array(meta["first_body_enu"], float)
    r = np.array(meta["first_flu_to_enu"], float)
    q = np.array(meta["last_body_enu"], float)
    s = np.array(meta["last_flu_to_enu"], float)
    if (p.shape != (3,) or r.shape != (3, 3) or q.shape != p.shape or s.shape != r.shape or
            not np.linalg.norm(p-q) <= .012 or not np.linalg.norm(r-s) <= .002):
        raise ValueError("unstable device")
    eye, axes = optical(p, r, meta["camera"])
    return CameraModel(meta["time_ns"], size, size, K512 if size == 512 else K1024,
                       eye, axes, CAMERAS[meta["camera"]][0])


def rig_plan(root):
    rows = []
    for path in sorted(root.glob("*/sensor.json")):
        if path.is_symlink() or path.parent.is_symlink() or (path.parent/"image.png").is_symlink():
            raise ValueError("unexpected linked input")
        raw = path.read_bytes()
        meta = json.loads(raw)
        cam = _station(meta, 512)
        p, r = np.asarray(meta["first_body_enu"]), np.asarray(meta["first_flu_to_enu"])
        if not np.linalg.norm(r[:, 2] - [0., 0., 1.]) <= .001:
            raise ValueError("level stationary pose required")
        image = (path.parent / "image.png").read_bytes()
        _image(image, 512)
        if not isinstance(meta["query"], str) or not meta["query"]:
            raise ValueError("missing original query")
        rows.append(dict(sensor_id=path.parent.name, camera=meta["camera"], center_ns=cam.stamp_ns,
                         central_sha=sha256(raw).hexdigest(), exposure_sha=sha256(image).hexdigest(),
                         query_sha256=sha256(meta["query"].encode()).hexdigest(),
                         ned=(NED_ENU.T @ p).tolist(), yaw=math.atan2(r[0, 0], r[1, 0]),
                         center=cam.origin.tolist(), axes=cam.optical_to_enu.tolist()))
    if not rows:
        raise ValueError("empty rig plan")
    return rows


def _identity(row):
    return {k: row[k] for k in ("sensor_id", "camera", "center_ns", "central_sha",
                                 "exposure_sha", "query_sha256")}


def verify_pose(row, meta):
    """Check the two independently estimated poses. Does not read render diagnostics."""
    cam = _station(meta, 1024)
    final_eye, final_axes = optical(np.array(meta["last_body_enu"], float),
                                    np.array(meta["last_flu_to_enu"], float), meta["camera"])
    if (any(meta[k] != v for k, v in _identity(row).items()) or
            meta["kind"] != VERSION or meta["input_size"] != [1024, 1024] or
            not row["center_ns"] < meta["first_ns"] or
            not np.linalg.norm(cam.origin - row["center"]) <= .012 or
            not np.linalg.norm(cam.optical_to_enu - row["axes"]) <= .002 or
            not np.linalg.norm(final_eye - row["center"]) <= .012 or
            not np.linalg.norm(final_axes - row["axes"]) <= .002):
        raise ValueError("capture does not repeat original optical station")
    return cam


def load_sensor(folder, row):
    """Read only a committed sensor packet and its lossless native image."""
    meta = json.loads((folder / "highres.json").read_bytes())
    verify_pose(row, meta)
    raw = (folder / "image.png").read_bytes()
    bgr = _image(raw, 1024)
    if (sha256(raw).hexdigest() != meta["png_sha"] or
            sha256(bgr.tobytes()).hexdigest() != meta["bgr_sha"]):
        raise ValueError("native exposure changed")
    return meta, bgr


def _scale_fit(p, q):
    """Robust similarity in 512-pixel coordinates, including optical-center offset."""
    a, b = p.astype(float)-K512[:2, 2], q.astype(float)-K512[:2, 2]
    keep = np.ones(len(p), bool)
    for iteration in range(5):
        if keep.sum() < max(18, .65*len(p)) or min(np.ptp(a[keep], axis=0)) < 128:
            return {}
        x, y = a[keep], b[keep]
        x0, y0 = x.mean(axis=0), y.mean(axis=0)
        u, v = x-x0, y-y0
        denom = np.sum(u*u)
        c = np.sum(u*v)/denom
        s = np.sum(u[:, 0]*v[:, 1] - u[:, 1]*v[:, 0])/denom
        rotation = np.array([[c, s], [-s, c]])
        offset = y0 - x0 @ rotation
        residual = np.linalg.norm(a @ rotation + offset - b, axis=1)
        use = residual <= np.clip(2.5*np.median(residual), .35, 1.2)
        if iteration == 4 or np.array_equal(keep, use):
            break
        keep = use
    return dict(relative_scale=math.hypot(c, s), center_offset_px=offset.tolist(),
                rotation_rad=math.atan2(s, c), scale_inliers=int(keep.sum()),
                scale_residual_px=float(np.median(residual[keep])))


def pixel_check(original, native):
    """Geometry and local appearance diagnostics only. Never warp the detector input."""
    if original.shape != (512, 512, 3) or native.shape != (1024, 1024, 3):
        raise ValueError("bad input size for pixel test")
    # Reject a software enlargement using sparse witness samples. No full-size
    # image is generated from the old frame, even on this verification path.
    u, v = np.meshgrid(np.arange(9, 1015, 7), np.arange(9, 1015, 7))
    x, y = [((a-.5)/2.).astype(np.float32) for a in (u, v)]
    simulated = []
    for mode in (cv2.INTER_NEAREST, cv2.INTER_LINEAR, cv2.INTER_CUBIC, cv2.INTER_LANCZOS4):
        sparse = cv2.remap(original, x, y, mode)
        simulated.append(float(np.mean(cv2.absdiff(sparse, native[v, u]).max(axis=2) <= 1)))
    reduced = cv2.resize(native, (512, 512), interpolation=cv2.INTER_AREA)
    a, b = [cv2.GaussianBlur(img, (5, 5), .95) for img in (original, reduced)]
    residual = b.astype(np.float32) - a
    shift = np.median(residual.reshape(-1, 3), axis=0)
    difference = np.max(abs(residual-shift), axis=2)
    local = cv2.boxFilter((difference > 56).astype(np.float32), -1, (19, 19))
    small = cv2.boxFilter((difference > 80).astype(np.float32), -1, (9, 9))
    stats = dict(verified=False, enlargement_agreement=max(simulated), color_shift=shift.tolist(),
                 changed_fraction=float(np.mean(difference > 32)), max_local_change=float(local.max()),
                 max_small_change=float(small.max()))
    if max(simulated) >= .999:
        return dict(stats, reason="possible_software_enlargement")
    if (np.max(abs(shift)) > 28 or stats["changed_fraction"] > .14 or
            local.max() > .70 or small.max() > .75):
        return dict(stats, reason="scene_changed")
    g0, g1 = (cv2.cvtColor(img, cv2.COLOR_BGR2GRAY) for img in (a, b))
    corners = cv2.goodFeaturesToTrack(g0, maxCorners=800, qualityLevel=.008, minDistance=8)
    if corners is None or len(corners) < 18:
        return dict(stats, reason="insufficient_image_structure")
    # Limit the effect of a single busy region. Require spread in both axes.
    cells = np.floor(corners[:, 0] / 64.).astype(int)
    bins = cells[:, 0] + 8*cells[:, 1]
    ids = np.concatenate([np.flatnonzero(bins == k)[:6] for k in np.unique(bins)])
    p = corners[ids, 0]
    options = dict(winSize=(15, 15), maxLevel=2)
    q, good, cost = cv2.calcOpticalFlowPyrLK(g0, g1, p, None, **options)
    r, valid, error = cv2.calcOpticalFlowPyrLK(g1, g0, q, None, **options)
    back = np.linalg.norm(p-r, axis=1)
    use = ((good[:, 0] == 1) & (valid[:, 0] == 1) & (cost[:, 0] <= 24.) &
           (error[:, 0] <= 24.) & (back <= .65) & np.all((q >= 0) & (q < 512), axis=1))
    stats.update(anchors=len(ids), tracked=int(use.sum()), cells=len(np.unique(bins[ids][use])))
    if use.sum() < max(18, .40 * len(ids)) or stats["cells"] < 6 or min(np.ptp(p[use], axis=0)) < 128:
        return dict(stats, reason="insufficient_distributed_tracks")
    motion = q[use] - p[use]
    distance = np.linalg.norm(motion, axis=1)
    stats.update(median_shift_px=np.median(motion, axis=0).tolist(),
                 median_error_px=float(np.median(distance)),
                 p90_error_px=float(np.percentile(distance, 90)),
                 median_cycle_px=float(np.median(back[use])))
    fit = _scale_fit(p[use], q[use])
    stats.update(fit)
    if stats["median_error_px"] > .75 or stats["p90_error_px"] > 1.8:
        return dict(stats, reason="pixel_alignment_failed")
    if (not fit or abs(fit["relative_scale"]-1.) > .0015 or
            np.linalg.norm(fit["center_offset_px"]) > .75 or abs(fit["rotation_rad"]) > .003):
        return dict(stats, reason="pixel_scale_or_center_mismatch")
    stats.update(verified=True, reason="aligned")
    return stats


def _scene(rpc, channel):
    import airsim
    request = airsim.ImageRequest(str(channel), airsim.ImageType.Scene, False, False)
    frames = rpc.simGetImages([request], vehicle_name=DRONE)
    if len(frames) != 1:
        raise ValueError("incomplete Scene exposure")
    f = frames[0]
    if (f.image_type != 0 or f.pixels_as_float or f.compress or
            (f.width, f.height) != (1024, 1024) or int(f.time_stamp) <= 0 or
            len(f.image_data_uint8) not in (1024*1024*3, 1024*1024*4)):
        raise ValueError("expected uncompressed native 1024 Scene")
    return f


def _projection(info):
    """AirSim SceneCapture projection in NED coordinates, independent of the CineCamera."""
    cine = float(info.fov)
    if not math.isfinite(cine) or not 0 < cine < 180.:
        raise ValueError("invalid CineCamera metadata")
    mat = np.asarray(info.proj_mat.matrix, dtype=float)
    if mat.shape != (4, 4) or not np.isfinite(mat).all():
        raise ValueError("missing or nonfinite Scene projection")
    # AirSim transposes the UE projection after NED-to-render-axis conversion.
    # North supplies the homogeneous divisor. East and Down set X and Y.
    ideal = np.array([[0., 1., 0., 0.], [0., 0., -1., 0.], [-1., 0., 0., 0.]])
    verified = (np.allclose(mat[[0, 1, 3]], ideal, rtol=0., atol=2.e-5)
                and np.max(np.abs(mat[2, 1:3])) <= 2.e-5 and abs(mat[2, 3]) > 1.e-8)
    w = -mat[3, 0]
    if abs(w) < 1.e-8:
        raise ValueError("non-perspective Scene projection")
    sx, sy = mat[0, 1]/w, -mat[1, 2]/w
    angles = [math.degrees(2*math.atan2(1., value)) for value in (sx, sy)]
    scene = np.array([[512.*sx, 0., 511.5 + 512.*mat[0, 0]/w],
                      [0., 512.*sy, 511.5 - 512.*mat[1, 0]/w], [0., 0., 1.]])
    verified = verified and np.allclose(scene, K1024, rtol=0., atol=.011)
    return dict(cine_fov_deg=cine, proj_mat=mat.tolist(), scene_fov_deg=angles,
                scene_K=scene.tolist(), verified=bool(verified))


def _optics(rpc, channel):
    """Optional diagnostics for the separate cinematic camera, never a fallback K."""
    fields = {}
    for key, method in (("focal_mm", "simGetFocalLength"), ("filmback", "simGetFilmbackSettings")):
        try:
            value = getattr(rpc, method)(str(channel), vehicle_name=DRONE)
            if key == "focal_mm":
                fields[key] = float(value) if math.isfinite(float(value)) else None
            elif value is not None:
                fields[key] = str(value)[:400]
        except Exception as exc:
            fields[key + "_unavailable"] = type(exc).__name__
    return fields


def _render_check(row, cam, frame, calibration):
    actual = NED_ENU @ np.asarray(xyz(frame.camera_position))
    rotation = NED_ENU @ matrix(quaternion(frame.camera_orientation)) @ OPTICAL_FRD
    if not np.isfinite(actual).all():
        raise ValueError("invalid render diagnostics")
    after = calibration["after"]
    return dict(time_ns=cam.stamp_ns, center_ns=row["center_ns"], calibration=calibration,
                fov_deg=after["scene_fov_deg"][0], cine_fov_deg=after["cine_fov_deg"],
                original_K=K512.tolist(), native_K=K1024.tolist(),
                pixel_transform=(K1024 @ np.linalg.inv(K512)).tolist(),
                original_enu=row["center"], original_axes=row["axes"],
                optical_enu=cam.origin.tolist(), optical_axes=cam.optical_to_enu.tolist(),
                render_enu=actual.tolist(), render_axes=rotation.tolist(),
                render_error_m=float(np.linalg.norm(actual-cam.origin)),
                render_error_axes=float(np.linalg.norm(rotation-cam.optical_to_enu)),
                original_error_m=float(np.linalg.norm(actual-row["center"])),
                original_error_axes=float(np.linalg.norm(rotation-row["axes"])))


def capture(rpc, row, original, previous_ns=0, trace=None):
    """One fresh, independently rendered still. Diagnostics remain on the audit path."""
    trace = {} if trace is None else trace
    ch = row["camera"]
    locate(rpc, row["ned"], row["yaw"])
    settled = 0
    for _ in range(42):
        time.sleep(.022)
        p, r = estimated(rpc.getMultirotorState(vehicle_name=DRONE))
        eye, axes = optical(p, r, ch)
        close = (np.linalg.norm(eye - row["center"]) < .012 and
                 np.linalg.norm(axes - row["axes"]) < .002)
        settled = settled+1 if close else 0
        if settled >= 4:
            break
    if settled < 4:
        raise ValueError("station did not settle")

    def projection():
        return _projection(rpc.simGetCameraInfo(str(ch), vehicle_name=DRONE))

    calibration = dict(requested_deg=90., initial=projection(), optics=_optics(rpc, ch))
    trace["check"] = dict(calibration=calibration)
    # Apply to the original physical channel before draining its old readbacks.
    rpc.simSetCameraFov(str(ch), 90., vehicle_name=DRONE)
    warm = [int(_scene(rpc, ch).time_stamp) for _ in range(3)]
    time.sleep(.025)
    first = rpc.getMultirotorState(vehicle_name=DRONE)
    rpc.simPause(True)
    try:
        calibration["before"] = projection()
        frame = _scene(rpc, ch)
        calibration["after"] = projection()
        last = rpc.getMultirotorState(vehicle_name=DRONE)
    finally:
        rpc.simPause(False)
    native = np.frombuffer(frame.image_data_uint8, np.uint8).reshape(1024, 1024, -1)[:, :, :3].copy()
    trace["image"] = native
    a, A = estimated(first)
    b, B = estimated(last)
    meta = dict(_identity(row), kind=VERSION, input_size=[1024, 1024],
                first_ns=int(first.timestamp), time_ns=int(frame.time_stamp), last_ns=int(last.timestamp),
                first_body_enu=a.tolist(), last_body_enu=b.tolist(),
                first_flu_to_enu=A.tolist(), last_flu_to_enu=B.tolist(),
                bgr_sha=sha256(native.tobytes()).hexdigest())
    if meta["time_ns"] <= max(previous_ns, *warm):
        raise ValueError("repeated or stale Scene readback")
    cam = verify_pose(row, meta)
    check = _render_check(row, cam, frame, calibration)
    check["warm_ns"] = warm
    trace["check"] = check
    if not all(calibration[k]["verified"] for k in ("before", "after")):
        raise ValueError("Scene projection does not match 90 degree centered camera")
    if (check["render_error_m"] > .012 or check["render_error_axes"] > .003
            or check["original_error_m"] > .015 or check["original_error_axes"] > .003 or
            check["pixel_transform"] != [[2., 0., .5], [0., 2., .5], [0., 0., 1.]]):
        raise ValueError("rendered station or intrinsics disagree")
    check["alignment"] = pixel_check(original, native)
    if not check["alignment"]["verified"]:
        raise ValueError(check["alignment"]["reason"])
    return meta, native, check


def _png(image):
    success, encoded = cv2.imencode(".png", image)
    if not success:
        raise OSError("cannot encode native RGB")
    return encoded.tobytes()


def _append(path, record):
    # Commit one complete line as a unit. A crash before replace preserves
    # the previous complete log, and the staged image is never mistaken for data.
    temp = path.with_suffix(".next")
    temp.write_bytes((path.read_bytes() if path.is_file() else b"") + _json(record) + b"\n")
    temp.replace(path)


def _paths(out, rec):
    label = rec["sensor_id"]
    engine = rec["engine"]
    if rec["ok"]:
        return (out/"sensor"/label, out/"check"/(label+".json"),
                out/engine/"ready"/label, out/"check"/engine/(label+".pending"))
    prefix = label + "-" + str(rec["attempt"])
    return out/"failed"/engine/(prefix+".png"), out/"check"/"failed"/engine/(prefix+".json")


def _save(out, rec, meta, image, check):
    _, _, stage, pending = _paths(out, rec)
    raw = _png(image)
    meta["png_sha"] = sha256(raw).hexdigest()
    packet, proof = _json(meta), _json(check)
    _new(stage/"image.png", raw)
    _new(stage/"highres.json", packet)
    _new(pending, proof)
    rec.update(time_ns=meta["time_ns"], png_sha=meta["png_sha"],
               meta_sha=sha256(packet).hexdigest(), check_sha=sha256(proof).hexdigest())


def _save_failure(out, rec, trace):
    image, check = _paths(out, rec)
    if "image" in trace:
        raw = _png(trace["image"])
        _new(image, raw)
        rec["failed_png_sha"] = sha256(raw).hexdigest()
    if "check" in trace:
        proof = _json(trace["check"])
        _new(check, proof)
        rec["failed_check_sha"] = sha256(proof).hexdigest()


def _publish(out, rec):
    """Recover interrupted publication only from a committed success record."""
    folder, check, stage, pending = _paths(out, rec)
    for src, dst in ((pending, check), (stage, folder)):
        if not dst.exists():
            dst.parent.mkdir(parents=True, exist_ok=True)
            src.rename(dst)
        elif src.exists():
            raise ValueError("ambiguous staged capture")


_SESSION = ("settings.json", "native-scene.json", "processes.jsonl", "reported.json")


def _session(run):
    return {name: digest(run/name) for name in _SESSION}


def _plan(rows):
    return _json(dict(kind=VERSION, exposures=[_identity(row) for row in rows]))


def _resume(out, rows, *, audit=False):
    if (out/"plan.json").read_bytes() != _plan(rows):
        raise ValueError("changed source plan")
    available = {row["sensor_id"]: row for row in rows}
    journal = out / "capture.jsonl"
    records = journal.read_bytes().splitlines() if journal.is_file() else []
    done = set()
    previous = 0
    for line in records:
        rec = json.loads(line)
        key, engine = rec["sensor_id"], rec["engine"]
        if (key not in available or key in done or not engine.startswith("ue-") or
                not engine[3:].isdigit() or type(rec["ok"]) != bool or
                type(rec["attempt"]) != int or rec["attempt"] not in range(1, 4) or
                rec["engine_sha"] != _session(out/engine)):
            raise ValueError("invalid recorded capture or modified session")
        if not rec["ok"]:
            if audit:
                paths = _paths(out, rec)
                for path, field in zip(paths, ("failed_png_sha", "failed_check_sha")):
                    if field in rec and digest(path) != rec[field]:
                        raise ValueError("modified failed capture")
            continue
        if not audit:
            _publish(out, rec)
        folder, check, _, _ = _paths(out, rec)
        meta, _ = load_sensor(folder, available[key])
        if (meta["time_ns"] != rec["time_ns"] or meta["time_ns"] <= previous or
                meta["png_sha"] != rec["png_sha"] or digest(folder/"highres.json") != rec["meta_sha"]
                or not check.is_file()):
            raise ValueError("modified or stale successful capture")
        # The acquisition path does not read any content under check/.
        if audit and digest(check) != rec["check_sha"]:
            raise ValueError("modified render evidence")
        previous = meta["time_ns"]
        done.add(key)
    published = {p.parent.name for p in (out/"sensor").glob("*/highres.json")}
    if done != published:
        raise ValueError("unexpected uncommitted sensor packet")
    return done, previous


REGISTRATION_FAILURES = frozenset(("scene_changed", "insufficient_image_structure",
    "insufficient_distributed_tracks", "pixel_alignment_failed", "pixel_scale_or_center_mismatch"))


def bounded_counts(out, rows):
    """Count every attempted exposure across restarts. Never sample until it matches."""
    path = out/"capture.jsonl"
    counts = {r["sensor_id"]: 0 for r in rows}
    for line in path.read_bytes().splitlines() if path.is_file() else ():
        rec = json.loads(line)
        key = rec["sensor_id"]
        counts[key] += 1
        if counts[key] > 3 or rec["attempt"] != counts[key]:
            raise ValueError("invalid cumulative exposure count")
        if not rec["ok"] and (rec.get("error") != "ValueError" or
                rec.get("message") not in REGISTRATION_FAILURES or
                not rec.get("failed_png_sha") or not rec.get("failed_check_sha")):
            raise ValueError("non-registration failure needs investigation")
    return counts


def verify_archive(root, out, limit=0, *, bounded=False):
    """Read-only checksum audit. No engine or detector calls."""
    rows = rig_plan(root)
    done, _ = _resume(out, rows, audit=True)
    expected = {r["sensor_id"] for r in rows[:limit or None]}
    if bounded:
        counts = bounded_counts(out, rows)
        rejected = {k for k in expected-done if counts[k] == 3}
        if not expected.issubset(done | rejected):
            raise ValueError("incomplete native capture")
        for line in (out/"capture.jsonl").read_bytes().splitlines():
            rec = json.loads(line)
            if not rec["ok"]:
                _, proof = _paths(out, rec)
                alignment = json.loads(proof.read_bytes())["alignment"]
                if alignment["verified"] is not False or alignment["reason"] != rec["message"]:
                    raise ValueError("different alignment verdict")
        print("registered", len(done & expected), "rejected", len(rejected))
        if not limit:
            payload = _json(dict(schema="native-registration-v1", plan_sha=digest(out/"plan.json"),
                                 capture_sha=digest(out/"capture.jsonl"),
                                 aligned=sorted(done), rejected=sorted(rejected)))
            target = out/"eligibility.json"
            if not target.exists():
                _new(target, payload)
            if target.read_bytes() != payload:
                raise ValueError("modified native registration table")
            print("eligibility SHA256", digest(target))
        return len(done)
    if not expected.issubset(done):
        raise ValueError("incomplete native capture")
    return len(done)


def collect(root, out, limit=0, *, bounded=False):
    rows = rig_plan(root)
    if (limit < 0 or root.resolve() == out.resolve() or root.resolve() in out.resolve().parents
            or out.resolve() in root.resolve().parents):
        raise ValueError("use a separate capture directory and a non-negative limit")
    out.mkdir(parents=True, exist_ok=True)
    if not (out/"plan.json").exists():
        _new(out/"plan.json", _plan(rows))
    done, previous = _resume(out, rows)
    counts = bounded_counts(out, rows) if bounded else {r["sensor_id"]: 0 for r in rows}
    todo = [row for row in rows[:limit or None] if row["sensor_id"] not in done
            and counts[row["sensor_id"]] < 3]
    if not todo:
        return len(done)
    run = out / ("ue-" + str(time.time_ns()))
    run.mkdir()
    with fixture(run) as stack:
        rpc = connect(20)
        actual = json.loads(rpc.getSettingsString())
        _new(run/"reported.json", _json(actual))
        original = json.loads((run/"settings.json").read_bytes())
        if (stack.px4 or stack.ego or stack.lidar or actual != native_settings(original)
                or actual != json.loads((run/"native-scene.json").read_bytes())):
            raise RuntimeError("unexpected running Scene configuration")
        hashes = _session(run)
        for i, row in enumerate(todo):
            key = row["sensor_id"]
            raw = (root/key/"image.png").read_bytes()
            if sha256(raw).hexdigest() != row["exposure_sha"] or digest(root/key/"sensor.json") != row["central_sha"]:
                raise ValueError("changed primary exposure")
            central = _image(raw, 512)
            for attempt in range(1+counts[key], 4):
                stack.check()
                start = time.monotonic()
                trace = {}
                rec = dict(sensor_id=key, attempt=attempt, engine=run.name, engine_sha=hashes, ok=False)
                try:
                    meta, image, evidence = capture(rpc, row, central, previous, trace)
                except Exception as exc:
                    rec.update(error=type(exc).__name__, message=str(exc)[:160])
                    _save_failure(out, rec, trace)
                else:
                    rec["ok"] = True
                    _save(out, rec, meta, image, evidence)
                rec["elapsed_s"] = time.monotonic()-start
                _append(out/"capture.jsonl", rec)
                if rec["ok"]:
                    _publish(out, rec)
                    previous = rec["time_ns"]
                    done.add(key)
                    break
                print("rejected", key, attempt, rec["message"], flush=True)
                if bounded and rec["message"] not in REGISTRATION_FAILURES:
                    raise RuntimeError("non-registration failure needs investigation")
            if i % 16 == 0 or i + 1 == len(todo):
                print("native RGB", i+1, len(todo), "total committed", len(done), flush=True)
    if not bounded and any(row["sensor_id"] not in done for row in todo):
        raise RuntimeError("native captures missing after retries; inspect capture.jsonl")
    return len(done)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("central_sensor", type=Path)
    parser.add_argument("out", type=Path)
    parser.add_argument("--pilot", type=int, default=0)
    parser.add_argument("--bounded", action="store_true",
                        help="at most three cumulative attempts, register persistent misalignment as missing")
    operation = parser.add_mutually_exclusive_group()
    operation.add_argument("--execute", action="store_true")
    operation.add_argument("--verify", action="store_true")
    args = parser.parse_args()
    if args.pilot < 0:
        parser.error("negative pilot count")
    if args.execute:
        print("committed", collect(args.central_sensor, args.out, args.pilot, bounded=args.bounded))
    elif args.verify:
        print("verified", verify_archive(args.central_sensor, args.out, args.pilot, bounded=args.bounded))
    else:
        plan = rig_plan(args.central_sensor)
        print("planned", len(plan[:args.pilot or None]), sha256(_plan(plan)).hexdigest())
