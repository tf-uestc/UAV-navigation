"""Synthetic comparison only. Never used by the receive-only production entry."""
from contextlib import contextmanager
from hashlib import sha256
from math import prod
from multiprocessing.shared_memory import SharedMemory
from pathlib import Path
import struct
import subprocess
import sys
import tempfile
import time
from zlib import adler32

import numpy as np

from navigation_core.outdoor.map_replay import LocalGrid, MAX_CELLS
from tools.outdoor.map_window import _header


HARNESS_SHA = "3307ba355e17fd5a96cb860362792d487ad1b9af884e303e0253627596416a38"


def _worker():
    """Change only the old harness's data transfer calls, retaining every input check."""
    code = (Path(__file__).resolve().parents[2]/"tools/outdoor/map_window.cpp").read_text(encoding="utf-8")
    if sha256(code.encode()).hexdigest() != HARNESS_SHA:
        raise ValueError("window harness needs a new transport review")
    for before, after in (
        ("  Window before, next;", "  Channel link;\n  if (!link.attach()) return 12;\n  Window before, next;"),
        ("std::fread(rows.data(), sizeof(Row), rows.size(), stdin) != rows.size()",
         "!link.read(rows.data(), sizeof(Row)*rows.size(), cells)"),
        ("std::putchar(0) == EOF || std::fflush(stdout)", "!link.reply(0, nullptr, 0)"),
        ("std::putchar(1) == EOF || std::fwrite(&nanos, sizeof(nanos), 1, stdout) != 1 ||\n"
         "        std::fwrite(codes.data(), 1, cells, stdout) != cells ||\n        std::fflush(stdout)",
         "!link.reply(nanos, codes.data(), cells)"),
    ):
        if code.count(before) != 1:
            raise ValueError("missing unique I/O context")
        code = code.replace(before, after)
    return '#include "tap_channel.h"\n'+code


@contextmanager
def compiled_shared():
    if sys.byteorder != "little":
        raise ValueError("little-endian worker required")
    with tempfile.TemporaryDirectory() as directory:
        root = Path(directory)
        (root/"outdoor_lidar.h").write_bytes(_header().encode())
        (root/"tap_channel.h").write_bytes(Path(__file__).with_suffix(".h").read_bytes())
        (root/"window.cpp").write_bytes(_worker().encode())
        exe = root/"window.exe"
        flags = ["-lrt"] if sys.platform.startswith("linux") else []
        subprocess.run(["g++", "-std=c++14", "-O3", "-Wall", "-Wextra", "-Werror", "window.cpp",
                        "-o", exe.name, "-lz", *flags], cwd=root, timeout=60, check=True)
        yield exe


def _read(stream, page, ticket, expected):
    ack = stream.read(24)
    if len(ack) != 24:
        raise RuntimeError("incomplete map receipt")
    nanos, number, size, checksum, magic = struct.unpack("<QIIII", ack)
    if number != ticket or magic != 0x31415054 or size not in (0, expected) or size > len(page):
        raise RuntimeError("wrong worker, transaction or map length")
    data = bytes(page[:size])
    if adler32(data) != checksum:
        raise RuntimeError("changed map bytes")
    return nanos, data if size else None


@contextmanager
def shared_grid(exe, geometry, session, *, timings=None):
    """A freshly created page per child, used only with a privately compiled executable."""
    region = SharedMemory(create=True, size=MAX_CELLS)
    ticket = 0
    try:
        with subprocess.Popen([str(exe)], stdin=subprocess.PIPE, stdout=subprocess.PIPE) as child:
            try:
                child.stdin.write(struct.pack("<64s", region.name.encode("ascii")))
                child.stdin.flush()
                if child.stdout.read(4) != b"TAP1":
                    raise RuntimeError("no shared window handshake")

                def update(lo, hi, radius, ceiling, fresh, rays):
                    # LocalGrid holds its per-stream lock through copying the result.
                    nonlocal ticket
                    ticket += 1
                    start = time.perf_counter_ns()
                    expected = prod(b-a+1 for a, b in zip(lo, hi))
                    array = np.ascontiguousarray(rays, dtype="<f8")
                    data = memoryview(array).cast("B")
                    if not 0 < len(data) <= MAX_CELLS or not 0 < expected <= MAX_CELLS:
                        raise ValueError("shared transfer length outside page")
                    region.buf[:len(data)] = data
                    child.stdin.write(struct.pack("<10i4I", *lo, *hi, radius, ceiling, fresh,
                                                  len(rays), ticket, len(data), expected, adler32(data)))
                    child.stdin.flush()
                    nanos, result = _read(child.stdout, region.buf, ticket, expected)
                    if timings is not None:
                        timings.append((time.perf_counter_ns()-start, nanos))
                    return result

                yield LocalGrid(geometry, session, update)
            finally:
                child.stdin.close()
                if child.wait(timeout=10) and sys.exc_info()[0] is None:
                    raise RuntimeError("unexpected shared worker exit")
    finally:
        region.close()
        region.unlink()
