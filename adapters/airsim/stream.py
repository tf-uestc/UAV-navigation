"""AirSim-only sensor acquisition. Each worker owns its own local RPC event loop."""
import math
import threading
import time

import cv2
import numpy as np

from navigation_core.continuous import BUDGET
from navigation_core.interfaces import EndEpisode, Frame, PoseENU, Observation, Task
from navigation_core.storage import write_json
from .geometry import K, Reject, ExposureClock, History, NED_ENU, FRD_FLU, enu_flu, optical
from .sim import CAMERAS
from .instances import PORTS

DRONE = "Drone_1"


def connect(timeout=5):
    import airsim
    rpc = airsim.MultirotorClient(ip="127.0.0.1", port=PORTS["rpc"], timeout_value=timeout)
    if not rpc.ping() or rpc.listVehicles() != [DRONE]:
        raise RuntimeError("expected the owned UAV-ON simulator")
    return rpc


def xyz(v):
    return [v.x_val, v.y_val, v.z_val]


def quaternion(q):
    return [*xyz(q), q.w_val]


def estimated(state):
    k = state.kinematics_estimated
    return enu_flu(xyz(k.position), quaternion(k.orientation))


def pose4(position, r):
    return [*map(float, position), math.atan2(r[1, 0], r[0, 0])]


def read_batch(rpc, names, telemetry=None, color=True):
    import airsim
    requests = []
    for name in names:
        if color:
            # The packaged renderer spends hundreds of milliseconds PNG-encoding
            # four images. Use raw local RGB data on the SITL loopback interface.
            requests.append(airsim.ImageRequest(name, airsim.ImageType.Scene, False, telemetry is None))
        requests.append(airsim.ImageRequest(name, airsim.ImageType.DepthPerspective, True, False))
    clock = ExposureClock()
    history = telemetry.history if telemetry else History(.35)

    def anchor():
        start = time.time_ns()
        state = rpc.getMultirotorState(vehicle_name=DRONE)
        stop = time.time_ns()
        if not telemetry:
            k = state.kinematics_estimated
            # Interpolate the native NED quaternion first and change basis afterwards.
            history.push((start+stop)//2, xyz(k.position), quaternion(k.orientation))
        return clock.anchor(int(state.timestamp), start, stop)

    anchor()
    images = rpc.simGetImages(requests, vehicle_name=DRONE)
    left = anchor()
    if len(images) != len(requests):
        raise Reject("incomplete capture")
    depth = images[1::2] if color else images
    stamps = [int(f.time_stamp) for f in images]
    if max(stamps)-min(stamps) > 25_000_000:
        raise Reject("unsynchronized four-view capture")
    # All simultaneous exposures share one mapping; different times get their own interpolated pose.
    mapped = {t: clock.map(t, left, time.time_ns()) for t in sorted(set(stamps))}
    frames = []
    for i, dep in enumerate(depth):
        if (dep.width, dep.height) != (256, 256):
            raise Reject("depth resolution mismatch")
        raw = np.asarray(dep.image_data_float, dtype=np.float32)
        if raw.size != 65536:
            raise Reject("invalid depth payload")
        bgr = None
        if color:
            rgb = images[2*i]
            if abs(rgb.time_stamp-dep.time_stamp) > 8_000_000:
                raise Reject("RGB-depth exposure skew")
            data = np.frombuffer(rgb.image_data_uint8, np.uint8)
            if telemetry is not None:
                if (rgb.width, rgb.height) != (512, 512) or data.size != 512*512*3:
                    raise Reject("raw scene resolution mismatch")
                bgr = data.reshape(512,512,3)
            else:
                bgr = cv2.imdecode(data, cv2.IMREAD_COLOR)
            if bgr is None or bgr.shape != (512, 512, 3):
                raise Reject("RGB resolution mismatch")
        stamp = mapped[dep.time_stamp]
        p, r = history.at(stamp, wait=.12)
        if not telemetry:
            p, r = NED_ENU @ p, NED_ENU @ r @ FRD_FLU
        frames.append((stamp, int(dep.time_stamp), p, r, bgr, raw.reshape(256, 256)))
    return frames


def read_views(rpc, telemetry, log):
    """One stable survey. Timestamp-align each RGB-depth pair before using its own pose."""
    if telemetry is None:
        return read_batch(rpc, ["0", "1", "2", "3"])
    rows = []
    for i in range(4):
        for _ in range(4):
            try:
                row = read_batch(rpc, [str(i)], telemetry)[0]
                break
            except Reject as exc:
                log("capture_retry", camera=i, reason=str(exc))
        else:
            raise Reject("failed synchronized RGB-depth pair")
        if rows:
            if (row[0] <= rows[-1][0] or row[1] <= rows[-1][1] or
                    row[0]-rows[0][0] > 2_000_000_000):
                raise Reject("invalid survey timestamps")
            delta = (np.trace(rows[0][3].T @ row[3])-1.)*.5
            displacement = math.dist(row[2],rows[0][2])
            if displacement > .10 or delta < math.cos(math.radians(3.)):
                log("unstable_views", camera=i, displacement_m=displacement,
                    turn_deg=math.degrees(math.acos(max(-1., min(1., float(delta))))))
                raise Reject("motion during survey")
        rows.append(row)
    return rows


class Camera:
    def __init__(self, instruction, registration, telemetry, log):
        self.instruction = instruction
        self.registration, self.telemetry, self.log = registration, telemetry, log
        self.out, self.previous, self.count = None, 0, 0

    def survey(self):
        if self.count >= BUDGET["surveys"]:
            raise EndEpisode("observation_limit")
        rpc = connect()
        for _ in range(4):
            try:
                batch = read_views(rpc, self.telemetry, self.log)
                if min(item[1] for item in batch) <= self.previous:
                    raise Reject("repeated scene frame")
                break
            except Reject as exc:
                self.log("discard", reason=str(exc))
                # Four rapid retries may land in one post-turn oscillation.
                # Keep the same four attempts, exposure, pose and drift gates.
                time.sleep(.45 if self.telemetry is not None and str(exc)=="motion during survey" else .05)
        else:
            raise RuntimeError("no valid fresh observation")
        frames, captures = [], []
        valid = 0
        for i, (stamp, sim_stamp, local, rot, rgb, raw) in enumerate(batch):
            body, r = self.registration.world(local), self.registration.R @ rot
            center, axes = optical(body, r, i)
            yaw = math.atan2(axes[1, 2], axes[0, 2])
            name = "view%d" % i
            label = "down" if i == 3 else "%s, map yaw %.1f deg" % (CAMERAS[i][0], math.degrees(yaw))
            frames.append(Frame(name, sim_stamp, PoseENU(*center, yaw), "range", tuple(map(tuple, axes)), label))
            origin = pose4(body, r)
            captures.append(dict(view=name, camera=i, stamp=sim_stamp, aligned_ns=stamp, body=origin))
            # Identical quantization to the fixed protocol. Only the local planner uses unquantized z.
            encoded = (np.clip(np.nan_to_num(raw, nan=0.), 0, 100)/100*255).astype(np.uint8)
            decoded = encoded.astype(np.float32)*(100./255)
            decoded[encoded == 255] = 100.
            valid += int(np.count_nonzero((encoded > 0) & (encoded < 255)))
            np.savez_compressed(str(self.out/(name+".npz")), depth=decoded, depth_perspective=raw)
            if not cv2.imwrite(str(self.out/(name+".jpg")), rgb):
                raise OSError("camera write failed")
        if not valid:
            raise RuntimeError("no usable depth in survey")
        self.previous = max(item[1] for item in batch)
        self.count += 1
        obs = Observation(tuple(K), tuple(frames), PoseENU(*origin), 100., Task(self.instruction))
        write_json(self.out/"scan.json", dict(captures=captures))
        write_json(self.out/"views.json", obs.record())
        self.log("survey", count=self.count, folder=self.out.name, origin=origin)


class DepthWorker:
    def __init__(self, planner):
        self.planner = planner
        self.done, self.error = threading.Event(), None
        self.accepted = self.drops = 0
        self.last, self.sim_stamp = time.monotonic(), 0
        self.thread = threading.Thread(target=self.loop, daemon=True)

    def loop(self):
        try:
            rpc = connect()
            while not self.done.is_set():
                t = time.monotonic()
                if self.planner.center is None:
                    self.last = t
                    self.done.wait(.03)
                    continue
                try:
                    batch = read_batch(rpc, ["ego_depth"], self.planner.telemetry, self.accepted % 12 == 0)
                    stamp, sim_stamp, p, r, rgb, raw = batch[0]
                    if sim_stamp <= self.sim_stamp:
                        raise Reject("duplicate simulator frame")
                    self.planner.depth(stamp, p, r, raw, rgb)
                    self.accepted += 1
                    self.last, self.sim_stamp = time.monotonic(), sim_stamp
                except Reject as exc:
                    self.drops += 1
                    self.planner.log("depth_drop", reason=str(exc))
                    if time.monotonic()-self.last > 1.:
                        raise RuntimeError("depth synchronization lost") from exc
                self.done.wait(max(.001, .075-(time.monotonic()-t)))
        except BaseException as exc:
            self.error = exc

    def check(self):
        if self.error:
            raise RuntimeError("planning camera failed") from self.error
        if time.monotonic()-self.last > 1.:
            raise RuntimeError("stale planning sensor")

    def stop(self):
        self.done.set()
        self.thread.join(7.)
        self.planner.log("depth_summary", accepted=self.accepted, rejected=self.drops)
        if self.thread.is_alive():
            raise TimeoutError("depth worker did not exit")
