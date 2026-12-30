"""Sequential offline map commits with at most one uncommitted packet prepared ahead."""
from contextlib import contextmanager
from time import perf_counter_ns

from adapters.ros.map_replay import _prepare_livox
from .map_window import offline_grid


@contextmanager
def recorded_livox(exe, geometry, session, *, lidar_id, accepted_tags, min_interval_ns,
                   prepare_next=False, timings=None):
    """Yield an iterator factory for *recorded* (reader, CustomMsg, Packet) triples.

    The optional mode prepares a single following packet in the same Python
    thread while the C++ process works. No concurrent commits or ROS transport.
    """
    if type(prepare_next) is not bool:
        raise ValueError("expected explicit preparation mode")
    options = dict(lidar_id=lidar_id, accepted_tags=tuple(accepted_tags), min_interval_ns=min_interval_ns)
    worker_cost = [] if timings is not None else None
    stop = object()
    active, pending, failed = None, None, False

    def advance():
        nonlocal pending
        try:
            item = next(active, stop)
            if item is stop:
                return
            started = perf_counter_ns()
            commit = _prepare_livox(*item, **options)
            pending = commit, started, perf_counter_ns()
        except Exception as error:
            # If a later packet fails, first finish and expose the valid in-flight
            # packet. Raise at the later packet's position, before any new request.
            pending = error

    def series(triples, *, confirmed=False):
        nonlocal active, pending, failed
        if confirmed is not True:
            return
        if failed or active is not None:
            raise RuntimeError("replay failed or already active")
        active = iter(triples)
        try:
            advance()
            while pending is not None:
                if isinstance(pending, Exception):
                    raise pending
                (commit, started, registered), pending = pending, None
                submitting = perf_counter_ns()
                snapshot = commit(grid)
                finished = perf_counter_ns()
                if timings is not None:
                    bridge, kernel = worker_cost.pop()
                    timings.append((finished-started, registered-started, submitting-registered,
                                    finished-submitting-bridge, bridge, kernel))
                yield snapshot
                if not prepare_next:
                    advance()
        except BaseException:
            # A failed or abandoned sequence requires replay from its original log.
            failed = True
            raise
        finally:
            active = pending = None

    with offline_grid(exe, geometry, session, timings=worker_cost,
                      _after_send=advance if prepare_next else None) as grid:
        yield series
