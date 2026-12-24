"""Wire contracts. Distances in metres, angles in radians, world coordinates ENU."""

from dataclasses import dataclass
import json
import math
from pathlib import Path
from typing import Optional, Protocol, Tuple


@dataclass(frozen=True)
class Task:
    instruction: str

    def __post_init__(self):
        if not isinstance(self.instruction, str) or not self.instruction.strip():
            raise ValueError("missing navigation instruction")


@dataclass(frozen=True)
class PoseENU:
    x: float
    y: float
    z: float
    yaw: float

    def __post_init__(self):
        if not all(map(math.isfinite, self.values())):
            raise ValueError("non-finite camera pose")

    def values(self):
        return [self.x, self.y, self.z, self.yaw]


@dataclass(frozen=True)
class Frame:
    name: str
    stamp: float
    pose: PoseENU
    depth_type: str = "planar"
    optical_to_world: Optional[tuple] = None
    direction: Optional[str] = None

    def __post_init__(self):
        axes = self.optical_to_world
        if self.depth_type not in ("range", "planar") or (self.depth_type == "range" and axes is None):
            raise ValueError("missing range calibration or unknown depth")
        if axes is not None and (
            len(axes) != 3 or any(len(row) != 3 or not all(map(math.isfinite, row)) for row in axes)
        ):
            raise ValueError("expected 3x3 optical rotation")

    def record(self):
        rec = dict(id=self.name, stamp=self.stamp, pose=self.pose.values())
        # Legacy horizontal planar cameras have yaw-only projection, with distinct bearing semantics.
        if self.optical_to_world is not None:
            rec.update(depth_type=self.depth_type, optical_to_world=list(map(list, self.optical_to_world)))
        if self.direction is not None:
            rec["direction"] = self.direction
        return rec

    @classmethod
    def parse(cls, rec):
        rotation = rec.get("optical_to_world")
        return cls(
            rec["id"],
            rec["stamp"],
            PoseENU(*rec["pose"]),
            rec.get("depth_type", "planar"),
            None if rotation is None else tuple(map(tuple, rotation)),
            rec.get("direction"),
        )


@dataclass(frozen=True)
class Observation:
    """Frames name co-located JPEG and depth NPZ files. K is at depth resolution."""

    K: tuple
    frames: Tuple[Frame, ...]
    origin: Optional[PoseENU] = None
    max_depth: float = 10.0
    task: Optional[Task] = None

    def __post_init__(self):
        if (
            len(self.K) != 9
            or not all(map(math.isfinite, self.K))
            or self.K[0] <= 0
            or self.K[4] <= 0
            or not math.isfinite(self.max_depth)
            or self.max_depth <= 0
        ):
            raise ValueError("invalid depth calibration")
        if not self.frames or len({f.name for f in self.frames}) != len(self.frames):
            raise ValueError("missing or duplicate frame")

    def record(self):
        data = dict(K=list(self.K), frames=[frame.record() for frame in self.frames])
        if self.origin:
            data.update(origin=self.origin.values(), max_depth=self.max_depth)
        if self.task:
            data["task"] = dict(subject=self.task.instruction, landmark=None, aliases=[])
        return data

    @classmethod
    def load(cls, folder):
        data = json.loads((folder / "views.json").read_bytes())
        return cls(
            tuple(data["K"]),
            tuple(map(Frame.parse, data["frames"])),
            PoseENU(*data["origin"]) if "origin" in data else None,
            data.get("max_depth", 10.0),
            Task(data["task"]["subject"]) if data.get("task") else None,
        )


class Camera(Protocol):
    out: Path

    def survey(self) -> None:
        """Write an independently acquired observation under out."""


@dataclass(frozen=True)
class Action:
    """Navigation intent. Only the platform may translate it into motion primitives."""

    kind: str
    xy: Optional[tuple] = None
    yaw: Optional[float] = None

    def __post_init__(self):
        if self.kind == "visit":
            if not self.xy or len(self.xy) != 2 or not all(map(math.isfinite, self.xy)):
                raise ValueError("visit requires a finite ENU waypoint")
        elif self.kind == "turn":
            if self.yaw is None or not math.isfinite(self.yaw):
                raise ValueError("turn requires a finite yaw")
        elif self.kind not in ("stop", "ascend", "descend", "forward"):
            raise ValueError("unknown action")


class EndEpisode(Exception):
    """Scored termination, also valid mid-sweep."""


class Motion(Protocol):
    limit: int

    def position(self) -> PoseENU:
        """Current estimated body pose."""

    def execute(self, action: Action) -> bool:
        """Return whether the intent consumed motion, or raise EndEpisode."""
