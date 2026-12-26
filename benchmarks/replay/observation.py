"""Sensor boundary enforcing matching pose, time and request bytes."""
import math
import shutil

import numpy as np
import requests

from adapters.airsim.sim import Survey
from .dataset import digest, read


class Incompatible(RuntimeError):
    """Do not infer a new response when historical inputs have changed."""


def equivalent(a, b):
    if isinstance(a, dict) and isinstance(b, dict):
        return a.keys() == b.keys() and all(equivalent(a[k], b[k]) for k in a)
    if isinstance(a, (list, tuple)) and isinstance(b, (list, tuple)):
        return len(a) == len(b) and all(equivalent(x, y) for x, y in zip(a, b))
    if type(a) in (int, float) and type(b) in (int, float) and float in (type(a), type(b)):
        return math.isclose(a, b, rel_tol=0, abs_tol=1e-7)
    return a == b


class Tape:
    """Only reveal a recorded response if the complete outgoing payload hashes to its receipt."""
    def __init__(self):
        self.pending = []
        self.count = 0
        self.hashed = []

    def at(self, source):
        if self.pending:
            raise Incompatible("skipped model call before " + source.name)
        self.pending = sorted(source.glob("cloud-*.json")) + sorted(source.glob("verify-*.json"))

    def post(self, url, **kw):
        if not self.pending:
            raise Incompatible("no matching recorded request")
        path = self.pending.pop(0)
        row = read(path)
        got = digest(kw["json"])
        expected = row.get("input_sha256", row.get("hash"))
        if got != expected:
            raise Incompatible("%s/%s request mismatch %s != %s" %
                               (path.parent.name, path.name, got[:12], str(expected)[:12]))
        self.count += 1
        self.hashed.append(got)
        response = requests.Response()
        response.status_code = int(row["http"])
        body = dict(choices=[dict(message=dict(content=row["reply"]))],
                    id=row.get("request_id"), usage=row.get("usage"))
        response.json = lambda: body
        return response


class MatchClient:
    """Audit action only after the policy chose it. No next frame after divergence."""
    def __init__(self, path):
        self._records = read(path / "actions.json")
        self.count = 0

    def reset(self, pose):
        self._match(None, pose)

    def _match(self, name, pose):
        if self.count >= len(self._records):
            raise Incompatible("new action beyond end of recording")
        old = self._records[self.count]
        if name != old["action"] or not equivalent([pose.ned, pose.yaw], [old["ned"], old["yaw"]]):
            raise Incompatible("action divergence at %s" % self.count)
        self.count += 1
        return old["collision"]

    def execute(self, name, pose):
        return self._match(name, pose)


class RecordedSurvey(Survey):
    """Consume exact JPEGs and decoded ranges, including older logs without source PNGs."""
    def __init__(self, flight, mode, instruction, source, tape):
        super().__init__(flight, mode, instruction)
        self.source, self.tape = source, tape
        self.records = []

    def survey(self):
        if self.previous_step == len(self.flight.trace):
            self.flight.act("rotl")
            self.flight.act("rotr")
        start = self.flight.pose
        if self.mode == "panoramic90":
            for _ in range(6):
                self.flight.act("rotl")
        source = self.source / self.out.name
        path = source / "views.json"
        if not path.is_file():
            raise Incompatible("no recorded views at " + source.name)
        v = read(path)
        if not equivalent(v["origin"], self.flight.pose.enu()) or v["task"]["subject"] != self.instruction:
            raise Incompatible("pose or instruction divergence")
        count = 5 if self.mode == "panoramic90" else 4
        if len(v["frames"]) != count:
            raise Incompatible("different camera schedule")
        stamps = []
        raw = 0
        for j, frame in enumerate(v["frames"]):
            p = self.flight.pose if j == 4 else start
            expected = p.frame(1 if j == 4 else j, j, frame["stamp"])
            if j == 4:
                expected["direction"] = expected["direction"].replace("left,", "rear at scan start,")
            if not equivalent(expected, frame):
                raise Incompatible("frame extrinsics changed")
            stamps.append(frame["stamp"])
            prefix = "view%d" % j
            for ext in (".jpg", ".npz"):
                shutil.copyfile(source / (prefix + ext), self.out / (prefix + ext))
            png = source / (prefix + ".png")
            with np.load(str(self.out / (prefix + ".npz"))) as f:
                if f["depth"].shape != (256, 256):
                    raise Incompatible("invalid depth shape")
                if "depth_perspective" in f:
                    d = f["depth_perspective"]
                    q = (np.clip(np.nan_to_num(d, nan=0.), 0, 100) / 100 * 255).astype(np.uint8)
                    decoded = q.astype(np.float32) * (100.0 / 255)
                    decoded[q == 255] = 100.
                    if not np.array_equal(f["depth"], decoded):
                        raise Incompatible("depth encoding changed")
                    raw += int(png.is_file())
        if min(stamps) <= self.last_stamp:
            raise Incompatible("stale frame")
        self.last_stamp = max(stamps)
        self.previous_step = len(self.flight.trace)
        shutil.copyfile(path, self.out / path.name)
        self.records.append(dict(step=source.name, offset=self.previous_step - 1, raw=raw, frames=count))
        self.tape.at(source)
