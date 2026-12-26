"""UAV-ON 1.0 fixed actions. Only SimClient touches the local AirSim RPC server."""

import ast
from dataclasses import dataclass
import json
import math
import time
from pathlib import Path

import cv2
import numpy as np

from navigation_core.storage import write_json
from navigation_core.interfaces import Action, EndEpisode, Frame, Observation, PoseENU, Task
from navigation_core.settings import load

NED_ENU = np.array([[0.0, 1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, -1.0]])
# Right/down/forward -> forward/right/down
OPTICAL_FRD = np.array([[0.0, 0.0, 1.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]])
CAMERAS = [
    ("front", (1, 0, 0), 0, 0),
    ("left", (0, -1, 0), -90, 0),
    ("right", (0, 1, 0), 90, 0),
    ("down", (0, 0, 0), 0, -90),
]
SPEC = load("uav_on")
ACTIONS = SPEC["actions"]
MODES = tuple(SPEC["modes"])
MAX_ACTIONS = SPEC["max_actions"]


def rotation(yaw, pitch=0.0, roll=0.0):
    cy, sy = math.cos(yaw), math.sin(yaw)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cr, sr = math.cos(roll), math.sin(roll)
    return (
        np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1.0]])
        @ np.array([[cp, 0, sp], [0, 1.0, 0], [-sp, 0, cp]])
        @ np.array([[1.0, 0, 0], [0, cr, -sr], [0, sr, cr]])
    )


@dataclass(frozen=True)
class Pose:
    ned: tuple
    yaw: float
    pitch: float = 0.0
    roll: float = 0.0

    @classmethod
    def start(cls, start):
        q = np.asarray(start["start_quaternionr"], dtype=float)
        if not np.isclose(np.linalg.norm(q), 1.0, atol=0.001):
            raise ValueError("invalid start quaternion")
        x, y, z, w = q / np.linalg.norm(q)
        return cls(
            tuple(start["start_position"]),
            math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)),
            math.asin(np.clip(2 * (w * y - z * x), -1.0, 1.0)),
            math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)),
        )

    def enu(self):
        return (NED_ENU @ self.ned).tolist() + [math.pi / 2 - self.yaw]

    def after(self, action):
        amount = ACTIONS[action]
        heading = self.yaw
        delta = np.zeros(3)
        if action in ("rotl", "rotr"):
            heading += math.radians(amount if action == "rotr" else -amount)
        elif action in ("ascend", "descend"):
            delta[2] = amount if action == "descend" else -amount
        elif action != "stop":
            angle = heading + {"forward": 0, "left": -math.pi / 2, "right": math.pi / 2}[action]
            delta[:2] = [amount * math.cos(angle), amount * math.sin(angle)]
        return Pose(
            tuple(map(float, np.array(self.ned) + delta)),
            math.atan2(math.sin(heading), math.cos(heading)),
            self.pitch,
            self.roll,
        )

    def frame(self, camera, index, stamp):
        name, offset, yaw, pitch = CAMERAS[camera]
        body = rotation(self.yaw, self.pitch, self.roll)
        origin = NED_ENU @ (self.ned + body @ offset)
        axes = NED_ENU @ body @ rotation(math.radians(yaw), math.radians(pitch)) @ OPTICAL_FRD
        angle = math.atan2(axes[1, 2], axes[0, 2])
        direction = "down" if name == "down" else "%s, map yaw %.1f deg" % (name, math.degrees(angle))
        return Frame(
            "view%d" % index,
            stamp,
            PoseENU(*origin.tolist(), angle),
            "range",
            tuple(map(tuple, axes.tolist())),
            direction,
        ).record()


class Flight:
    def __init__(self, client, start, limit=MAX_ACTIONS):
        if not 1 <= limit <= MAX_ACTIONS:
            raise ValueError("action budget outside benchmark limits")
        self.limit = limit
        self.client = client
        self.pose = Pose.start(start)
        self.trace = [dict(action=None, ned=list(self.pose.ned), yaw=self.pose.yaw, collision=False)]
        client.reset(self.pose)

    def act(self, name):
        if len(self.trace) > self.limit:
            raise EndEpisode("step_limit")
        commanded = self.pose.after(name)
        collision = self.client.execute(name, commanded)
        self.pose = commanded
        self.trace.append(
            dict(action=name, ned=list(commanded.ned), yaw=commanded.yaw, collision=bool(collision))
        )
        if collision:
            raise EndEpisode("collision")
        if name == "stop":
            raise EndEpisode("stop")
        if len(self.trace) > self.limit:
            raise EndEpisode("step_limit")

    def position(self):
        return PoseENU(*self.pose.enu())

    def execute(self, action: Action):
        if action.kind == "visit":
            return follow(self, [action.xy])
        if action.kind == "turn":
            rotate(self, action.yaw)
        else:
            self.act(action.kind)
        return True


def face(flight, xy):
    x, y, _, _ = flight.pose.enu()
    if math.dist([x, y], xy) < 0.1:
        return
    rotate(flight, math.atan2(xy[1] - y, xy[0] - x))


def rotate(flight, yaw):
    heading = flight.pose.enu()[3]
    delta = (math.degrees(yaw - heading) + 180) % 360 - 180
    for _ in range(round(abs(delta) / 15)):
        flight.act("rotl" if delta > 0 else "rotr")


def follow(flight, waypoints):
    # Quantize the existing measured route. Do not teleport to a site or turn for free.
    before = len(flight.trace)
    for xy in waypoints:
        if math.dist(flight.pose.enu()[:2], xy) < 2.5:
            continue
        face(flight, xy)
        while True:
            now = math.dist(flight.pose.enu()[:2], xy)
            if math.dist(flight.pose.after("forward").enu()[:2], xy) >= now:
                break
            flight.act("forward")
    return len(flight.trace) > before


class Survey:
    """Present phase-2 file records to the same observation policy for both modes."""

    def __init__(self, flight, mode, instruction):
        if mode not in MODES:
            raise ValueError(mode)
        self.flight, self.mode, self.instruction = flight, mode, instruction
        self.out = None
        self.previous_step = -1
        self.last_stamp = -1

    def survey(self):
        # A paused snapshot must not be counted twice as new visual evidence.
        if self.previous_step == len(self.flight.trace):
            self.flight.act("rotl")
            self.flight.act("rotr")
        origin = self.flight.pose.enu()
        frames = []
        # Store the real camera index separately from the logical view number.
        # Capture offsets are in body coordinates at exposure, not scan start.
        groups = {
            "official4": [(0, (0, 1, 2, 3))],
            "rot8": [(0, (0,))] + [(3, (0,))] * 7,
            "panoramic90": [(0, (0, 1, 2, 3)), (6, (1,))],
        }[self.mode]
        pano = self.mode == "panoramic90"
        # Preserve the original four-camera stream for matched-cohort audits as well.
        archive = pano or self.mode == "official4"
        captures = []
        for turns, cameras in groups:
            for _ in range(turns):
                self.flight.act("rotl")
            images = self.flight.client.images(cameras)
            if len(images) != len(cameras):
                raise RuntimeError("missing camera response")
            if archive:
                stamps = [int(data[2]) for data in images]
                if min(stamps) <= self.last_stamp:
                    raise RuntimeError("stale %s frame" % self.mode)
                self.last_stamp = max(stamps)
            for camera, (rgb, depth, stamp) in zip(cameras, images):
                if rgb is None or rgb.shape != (512, 512, 3) or depth.shape != (256, 256):
                    raise RuntimeError("UAV-ON settings mismatch")
                frame = self.flight.pose.frame(camera, len(frames), stamp)
                if archive:
                    if turns:
                        frame["direction"] = frame["direction"].replace("left,", "rear at scan start,")
                    captures.append(dict(view=frame["id"], camera=camera, body=self.flight.pose.enu(),
                                         action_index=len(self.flight.trace) - 1, stamp=int(stamp)))
                    if not cv2.imwrite(str(self.out / (frame["id"] + ".png")), rgb):
                        raise OSError("cannot save raw RGB")
                frames.append(frame)
                # Match AirVLNSimulatorClientTool.getImageResponses before unprojection.
                encoded = (np.clip(np.nan_to_num(depth, nan=0.0), 0, 100) / 100 * 255).astype(np.uint8)
                decoded = encoded.astype(np.float32) * (100.0 / 255)
                decoded[encoded == 255] = 100.0
                raw = {"depth_perspective": depth} if archive else {}
                np.savez_compressed(str(self.out / (frame["id"] + ".npz")), depth=decoded, **raw)
                if not cv2.imwrite(str(self.out / (frame["id"] + ".jpg")), rgb):
                    raise OSError("cannot save camera image")
        self.previous_step = len(self.flight.trace)
        if archive:
            write_json(self.out / "scan.json", dict(start=origin, end=self.flight.pose.enu(), captures=captures))
            origin = self.flight.pose.enu()
        # Pixel centers, depth resolution, 90 degree horizontal FOV.
        observation = Observation(
            (128.0, 0.0, 127.5, 0.0, 128.0, 127.5, 0.0, 0.0, 1.0),
            tuple(map(Frame.parse, frames)),
            PoseENU(*origin),
            100.0,
            Task(self.instruction),
        )
        write_json(self.out / "views.json", observation.record())


class SimClient:
    """Connect only to a local, simulated SimpleFlight drone."""

    def __init__(self, port):
        import airsim

        self.api = airsim
        self.rpc = airsim.MultirotorClient(ip="127.0.0.1", port=port, timeout_value=60)
        if not self.rpc.ping() or self.rpc.listVehicles() != ["Drone_1"]:
            raise RuntimeError("expected the local UAV-ON simulator with Drone_1")

    def reset(self, pose):
        api, rpc = self.api, self.rpc
        rpc.simPause(False)
        rpc.reset()
        # SimpleFlight needs to settle at the simulator origin before arming.
        # Clear only the reset landing contact, before setting the task pose.
        time.sleep(1.2)
        rpc.simGetCollisionInfo()
        rpc.enableApiControl(True)
        if not rpc.armDisarm(True):
            raise RuntimeError("arm failed")
        rpc.takeoffAsync().join()
        time.sleep(0.3)
        if rpc.getMultirotorState().landed_state != api.LandedState.Flying:
            raise RuntimeError("takeoff failed before episode")
        # Release the origin position hold before placing the drone at the official start.
        rpc.moveByVelocityAsync(0, 0, 0, 30)
        time.sleep(0.25)
        q = api.to_quaternion(pose.pitch, pose.roll, pose.yaw)
        rpc.simSetVehiclePose(api.Pose(api.Vector3r(*pose.ned), q), True)
        rpc.simSetObjectScale("Drone_1", api.Vector3r(0.5, 0.5, 0.5))
        rpc.simContinueForFrames(50)
        rpc.simPause(True)
        if rpc.simGetCollisionInfo().has_collided:
            raise RuntimeError("spawn collision: inspect initial position, no score")

        actual = rpc.simGetVehiclePose()
        err = math.dist(actual.position.to_numpy_array(), pose.ned)
        dyaw = (math.degrees(api.to_eularian_angles(actual.orientation)[2] - pose.yaw) + 180) % 360 - 180
        if not (err <= 0.5 and abs(dyaw) <= 3):
            raise RuntimeError("start mismatch: %.3f m, %.2f deg" % (err, dyaw))

    def images(self, cameras):
        api = self.api
        req = []
        for i in cameras:
            req += [
                api.ImageRequest(str(i), api.ImageType.Scene, False, True),
                api.ImageRequest(str(i), api.ImageType.DepthPerspective, True, False),
            ]
        responses = self.rpc.simGetImages(req)
        if len(responses) != len(req):
            raise RuntimeError("incomplete images")
        result = []
        for rgb, dep in zip(responses[::2], responses[1::2]):
            img = cv2.imdecode(np.frombuffer(rgb.image_data_uint8, np.uint8), cv2.IMREAD_COLOR)
            d = np.asarray(dep.image_data_float, dtype=np.float32).reshape(dep.height, dep.width)
            result.append((img, d, int(rgb.time_stamp)))
        return result

    def execute(self, name, pose):
        rpc = self.rpc
        rpc.simPause(False)
        if name in ("rotl", "rotr"):
            rpc.rotateToYawAsync(math.degrees(pose.yaw))
        elif name != "stop":
            rpc.moveToPositionAsync(
                *pose.ned, velocity=1, drivetrain=self.api.DrivetrainType.MaxDegreeOfFreedom
            )
        rpc.simContinueForFrames(150)
        rpc.simPause(True)
        return rpc.simGetCollisionInfo().has_collided


def settings(upstream, scene, port, dest):
    """Read only the two dictionary literals. Never run the upstream process manager."""
    path = Path(upstream) / "airsim_plugin/AirVLNSimulatorServerTool.py"
    data = {}
    for node in ast.parse(path.read_bytes()).body:
        if isinstance(node, ast.Assign) and isinstance(node.targets[0], ast.Name):
            name = node.targets[0].id
            if name in ("AIRSIM_SETTINGS_TEMPLATE", "env_exec_path_dict"):
                data[name] = ast.literal_eval(node.value)
    cfg = data["AIRSIM_SETTINGS_TEMPLATE"]
    vehicle = cfg["Vehicles"]["Drone_1"]
    if vehicle["VehicleType"] != "SimpleFlight":
        raise ValueError("wrong simulator")
    for i, (_, offset, yaw, pitch) in enumerate(CAMERAS):
        c = vehicle["Cameras"][str(i)]
        if (tuple(c[k] for k in "XYZ"), c["Yaw"], c["Pitch"], c["Roll"]) != (offset, yaw, pitch, 0):
            raise ValueError("camera calibration changed")
        if [(x["ImageType"], x["Width"], x["Height"], x["FOV_Degrees"]) for x in c["CaptureSettings"]] != [
            (0, 512, 512, 90),
            (2, 256, 256, 90),
        ]:
            raise ValueError("unexpected camera intrinsics")
    cfg.update(ApiServerPort=port, LocalHostIp="127.0.0.1")
    launch = next(v for v in data["env_exec_path_dict"].values() if v["exec_path"] == scene)
    dest.parent.mkdir(exist_ok=True, parents=True)
    dest.write_text(json.dumps(cfg, indent=2), encoding="utf-8")
    return launch["bash_name"] + ".sh"
