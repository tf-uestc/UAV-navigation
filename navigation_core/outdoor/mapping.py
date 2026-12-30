"""Explicit, transport-free handoff of one measured physical scan."""
from typing import Iterable, Optional

from .contracts import Cloud, GroupedMapSink, MapSink, ScanDestination


def offer_scan(groups: Iterable[Cloud], *, sink: Optional[ScanDestination] = None,
               confirmed: bool = False) -> int:
    """Submit one scan atomically, returning the number of exact firing-time groups.

    A multi-time scan must reach the consumer in one call. Falling back to one
    integrate() per group could count clearing evidence more than once.
    """
    if sink is None or confirmed is not True:
        return 0
    packet = tuple(groups)
    if (not packet or any(not isinstance(c, Cloud) or not len(c.points_enu) for c in packet)
            or any(a.stamp_ns >= b.stamp_ns for a, b in zip(packet, packet[1:]))):
        raise ValueError("expected ordered, nonempty firing groups from one scan")
    if isinstance(sink, GroupedMapSink) and callable(sink.integrate_scan):
        sink.integrate_scan(packet)
    elif len(packet) == 1 and isinstance(sink, MapSink) and callable(sink.integrate):
        sink.integrate(packet[0])
    else:
        raise ValueError("sink cannot integrate this scan in one call")
    return len(packet)
