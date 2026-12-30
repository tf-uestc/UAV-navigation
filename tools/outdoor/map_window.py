"""Opt-in offline runner. Compile only the pinned voxel window and local harness."""
from contextlib import contextmanager
from hashlib import sha256
from math import prod
from pathlib import Path
import struct
import subprocess
import sys
import tempfile
import time

from navigation_core.outdoor.map_replay import LocalGrid


PATCH = Path(__file__).resolve().parents[2]/"external/ego-planner/outdoor-grid.patch"
BASE_SHA = "ddcedc37862acaa7c3e5328fcaf4e293324c96535ee6ad1bd8f37f60b8a7cdf4"
HEADER_SHA = "dd1e508db3efb841e5118004ef67082d9a76fefea360a61fc4ebec08e14f7428"


def _header():
    path = "src/planner/plan_env/include/plan_env/outdoor_lidar.h"
    parts = PATCH.read_text(encoding="utf-8").split("diff --git ")
    section, = [s for s in parts if s.startswith("a/"+path+" b/"+path+"\n")]
    body = "\n".join(s[1:] for s in section.splitlines()
                     if s.startswith("+") and not s.startswith("+++"))+"\n"
    if sha256(body.encode()).hexdigest() != BASE_SHA:
        raise ValueError("unverified outdoor_lidar.h")
    # The second pinned hunk adds only the existing read-only contiguous-z exporter.
    parts = PATCH.with_name("outdoor-witness.patch").read_text(encoding="utf-8").split("diff --git ")
    hunk, = [s for s in parts if s.startswith("a/"+path+" b/"+path+"\n")]
    def lines(sign):
        return "\n".join(s[1:] for s in hunk.splitlines()[5:] if s.startswith((sign, " ")))+"\n"
    before = lines("-")
    if body.count(before) != 1:
        raise ValueError("missing unique witness context")
    body = body.replace(before, lines("+"))
    if sha256(body.encode()).hexdigest() != HEADER_SHA:
        raise ValueError("unverified window export")
    return body


@contextmanager
def compiled_window():
    """Compile once in a private temporary directory, one independent worker per session."""
    if sys.byteorder != "little":
        raise ValueError("requires a little-endian host")
    with tempfile.TemporaryDirectory() as tmp:
        path = Path(tmp)
        (path/"outdoor_lidar.h").write_bytes(_header().encode())
        (path/"window.cpp").write_bytes(Path(__file__).with_name("map_window.cpp").read_bytes())
        exe = path/"window.exe"
        subprocess.run(["g++", "-std=c++14", "-O3", "-Wall", "-Wextra", "-Werror",
                        "window.cpp", "-o", exe.name], cwd=tmp, timeout=60, check=True)
        yield exe


@contextmanager
def offline_grid(exe, geometry, session, *, timings=None, _after_send=None):
    """Use only a trusted executable yielded by compiled_window(). No network inputs."""
    with subprocess.Popen([str(exe)], stdin=subprocess.PIPE, stdout=subprocess.PIPE) as worker:
        def update(lo, hi, radius, ceiling, fresh, rays):
            started = time.perf_counter_ns()
            count = prod(b-a+1 for a, b in zip(lo, hi))
            worker.stdin.write(struct.pack("<10i", *lo, *hi, radius, ceiling, fresh, len(rays)))
            worker.stdin.write(rays.astype("<f8", copy=False).tobytes())
            worker.stdin.flush()
            if _after_send is not None:
                _after_send()  # at most one offline input, no second map update
            flag = worker.stdout.read(1)
            if flag == b"\0":
                return None
            if flag != b"\1":
                raise RuntimeError("native window refused transaction")
            native_ns, = struct.unpack("<Q", worker.stdout.read(8))
            data = worker.stdout.read(count)
            if timings is not None:
                timings.append((time.perf_counter_ns()-started, native_ns))
            return data

        try:
            yield LocalGrid(geometry, session, update)
        finally:
            worker.stdin.close()
            if worker.wait(timeout=10) != 0 and sys.exc_info()[0] is None:
                raise RuntimeError("unexpected native window exit")
