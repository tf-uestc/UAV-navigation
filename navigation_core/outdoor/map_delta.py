"""Optional changed z columns between two full, verified offline snapshots."""
from dataclasses import dataclass
from hashlib import sha256
from math import prod

import numpy as np

from .map_replay import Geometry, MAX_CELLS, Packet, Session, Snapshot


@dataclass(frozen=True)
class WindowRef:
    session: Session
    geometry: Geometry
    packet: Packet
    lo: tuple
    shape: tuple
    grid_sha: str

    @classmethod
    def of(cls, snapshot: Snapshot):
        return cls(snapshot.session, snapshot.geometry, snapshot.packet, snapshot.lo, snapshot.shape,
                   sha256(snapshot.data).hexdigest())


def _align(base, current):
    """Keep only the overlapping absolute cells. Newly visible space starts unknown."""
    if (base.session != current.session or base.geometry != current.geometry
            or base.packet.sequence >= current.packet.sequence or base.last_ns >= current.packet.start_ns
            or base.packet.finish_ns >= current.packet.finish_ns
            or base.packet.finish_mono_ns >= current.packet.finish_mono_ns):
        raise ValueError("unrelated or reordered map snapshots")
    if (len(current.lo) != 3 or len(current.shape) != 3 or prod(current.shape) > MAX_CELLS
            or any(type(start) is not int or type(size) is not int or start < 0 or size <= 0
                   or start+size > full for start, size, full in
                   zip(current.lo, current.shape, current.geometry.shape))):
        raise ValueError("invalid delta bounds")
    if (base.lo, base.shape) == (current.lo, current.shape):
        return base.cells
    shifted = np.zeros(current.shape, dtype=np.uint8)
    src, dst = [], []
    for x, n, y, m in zip(base.lo, base.shape, current.lo, current.shape):
        first, stop = max(x, y), min(x+n, y+m)
        if first >= stop:
            return shifted
        src.append(slice(first-x, stop-x))
        dst.append(slice(first-y, stop-y))
    shifted[tuple(dst)] = base.cells[tuple(src)]
    return shifted


@dataclass(frozen=True)
class ChangedRows:
    """Row IDs are x*shape[1]+y in the new local window. Each row includes every z."""
    before: WindowRef
    after: WindowRef
    indices: bytes
    codes: bytes

    @property
    def rows(self):
        return np.frombuffer(self.indices, dtype="<u4")

    @property
    def values(self):
        return np.frombuffer(self.codes, dtype=np.uint8).reshape(len(self.rows), self.after.shape[2])

    def reconstruct(self, base: Snapshot) -> bytes:
        """Reference decoder. Only return the new full grid after an exact digest check."""
        if self.before != WindowRef.of(base):
            raise ValueError("missing matching base grid")
        values = _align(base, self.after)
        rows = self.rows
        if len(rows) and (rows[-1] >= prod(self.after.shape[:2]) or np.any(rows[1:] <= rows[:-1])):
            raise ValueError("invalid row indices")
        out = values.copy() if not values.flags.writeable else values
        out.reshape(-1, self.after.shape[2])[rows] = self.values
        data = out.tobytes()
        if sha256(data).hexdigest() != self.after.grid_sha:
            raise ValueError("changed or incomplete row update")
        return data


def changed_rows(base: Snapshot, current: Snapshot) -> ChangedRows:
    """Pay the cost only on demand. The reader never mutates the source maps."""
    before, after = WindowRef.of(base), WindowRef.of(current)
    previous = _align(base, after)
    dirty = np.any(current.cells != previous, axis=2)
    rows = np.flatnonzero(dirty).astype("<u4")
    return ChangedRows(before, after, rows.tobytes(), current.cells[dirty].tobytes())
