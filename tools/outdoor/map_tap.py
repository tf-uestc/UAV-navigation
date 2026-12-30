"""Receive-only MID-360 map tap. No ROS import unless 'listen' is explicitly selected."""
import argparse
import json
from pathlib import Path
from threading import Event, Thread
import time
from types import SimpleNamespace as NS

import numpy as np

from adapters.ros.map_tap import MapTap, Stopped, TapConfig, Tick
from adapters.ros.outdoor import SensorRig
from navigation_core.outdoor.map_replay import Geometry
from .map_tap_store import Export, capture, configuration, event, verify
from .map_window import compiled_window, offline_grid


def _emit(status):
    print(json.dumps(status, allow_nan=False, separators=(",", ":")), flush=True)


def _host_time():
    return Tick(time.time_ns(), time.monotonic_ns())


def consume(ros, custom_msg, odometry, tap, packets, *, emit=_emit, archive=None,
            startup_s=10.):
    """The only ROS operations here are checking input state and two subscriptions."""
    cfg = tap.config
    halt, signals = Event(), Event()
    subscribers = []
    complete = 0

    def callback(method):
        def receive(message):
            if halt.is_set():
                return
            try:
                method(message)
            except Stopped:
                pass  # first failure is latched by the tap and re-raised on the consumer
            finally:
                signals.set()
        return receive

    def subscribe(topic, kind, accept, q):
        sub = ros.Subscriber(topic, kind, callback(accept), queue_size=q, buff_size=4 << 20)
        subscribers.append(sub)
        return sub

    def guard():
        if ros.is_shutdown():
            raise Stopped("ROS input closed")
        tap.current()

    def monitor():
        linked = set()
        try:
            while not halt.wait(.01):
                guard()
                for i, sub in enumerate(tuple(subscribers)):
                    count = sub.get_num_connections()
                    if count > 1 or (i in linked and count != 1):
                        raise Stopped("lost or ambiguous input connection")
                    if count == 1:
                        linked.add(i)
        except Exception as exc:
            tap.stop(str(exc))
            signals.set()

    def wait(started):
        if not complete and time.monotonic()-started >= startup_s:
            raise Stopped("no usable pose history or scan before startup timeout")
        signals.wait(.005)
        signals.clear()

    started = time.monotonic()
    watch = Thread(target=monitor, name="map-tap-watchdog", daemon=True)
    watch.start()
    try:
        subscribe(cfg.odom_topic, odometry, tap.pose, cfg.max_poses)
        while not tap.warmed():
            guard()
            wait(started)
        subscribe(cfg.lidar_topic, custom_msg, tap.scan, 1)
        while complete < packets:
            guard()
            result = tap.step()
            if result is None:
                wait(started)
                continue
            receipt, raw = result
            if any(sub.get_num_connections() != 1 for sub in subscribers):
                raise Stopped("input connection no longer unique")
            report = event(receipt, full=archive is not None)
            if archive is not None:
                archive.append(report, raw)
            guard()
            emit(dict(event="historical_map", **report))
            complete += 1
        guard()
        if any(sub.get_num_connections() != 1 for sub in subscribers):
            raise Stopped("input connection no longer unique")
    except BaseException as exc:
        tap.stop(str(exc) or type(exc).__name__)
        raise
    finally:
        halt.set()
        for sub in reversed(subscribers):
            sub.unregister()
        watch.join(timeout=1.)
    return complete


def listen(config, digest, packets, output, record, *, emit=_emit):
    """Explicit opt-in. No simulation clock, automatic calibration or remapping."""
    cfg = configuration(config, digest)
    if type(packets) is not int or packets <= 0 or (record and output is None):
        raise ValueError("positive packet limit required and recording needs a fresh output directory")
    import rospy
    from livox_ros_driver2.msg import CustomMsg
    from nav_msgs.msg import Odometry

    rospy.init_node("mid360_map_tap", argv=["mid360_map_tap"], anonymous=True,
                    disable_rosout=True, disable_rostime=True, disable_signals=True)
    if rospy.get_param("/use_sim_time", False) is not False:
        raise ValueError("tap refuses simulated time")
    archive = None
    try:
        with compiled_window() as exe, offline_grid(exe, cfg.geometry, cfg.session) as grid:
            if output is not None:
                archive = Export(output, cfg, record)
            tap = MapTap(cfg, grid, _host_time, capture=capture if record else None)
            done = consume(rospy, CustomMsg, Odometry, tap, packets, emit=emit, archive=archive)
            last = tap.current()
            tap.stop("end of requested capture")
    except BaseException as exc:
        if archive is not None:
            archive.close(None, str(exc) or type(exc).__name__)
        raise
    seal = archive.close(last) if archive else None
    return dict(event="closed", count=done, input_sha=digest, seal_sha=seal, recorded=record)


def _synthetic():
    """Synthetic translation, lever arm and yaw. No local calibration is implied."""
    lidar = np.eye(4)
    lidar[:3, 3] = [.2, .03, .15]
    rig = SensorRig("map", "body", "mid360", "optical", np.eye(4), np.eye(4), lidar,
                    np.eye(4), .15, 70., 200_000_000, 100_000_000, 100_000_000, None)
    geom = Geometry((-10., -10., -4.), (200, 200, 80), .1, (8., 8., 4.), .35, 3.8, 7.5)
    cfg = TapConfig(rig, geom, "synthetic", 0, (16,), 90_000_000, "/synthetic/raw",
                    "/synthetic/pose", "/fixture_lidar", "/fixture_odom", 20,
                    50_000_000, 1_000_000)
    return cfg


def self_check(output=None):
    cfg = _synthetic()
    links = dict(odom=dict(callerid=cfg.odom_source), lidar=dict(callerid=cfg.lidar_source))

    def header(frame, ns, seq):
        sec, t = divmod(ns, 10**9)
        return NS(frame_id=frame, seq=seq, stamp=NS(secs=sec, nsecs=t))

    def point(x, y, dt):
        return NS(x=x, y=y, z=0., offset_time=dt, line=1, tag=16, reflectivity=100)

    now = 1_600_000_000_000_000_000
    archive = Export(output, cfg, True) if output else None
    results = []
    with compiled_window() as exe, offline_grid(exe, cfg.geometry, cfg.session) as grid:
        tap = MapTap(cfg, grid, lambda: Tick(now, now-10**18), capture=capture if archive else None)
        for k in range(4):
            start = now
            for i in range(2):
                now = start + i*80_000_000
                t = k*2+i
                pose = NS(position=NS(x=.02*t, y=0., z=0.),
                          orientation=NS(x=0., y=0., z=float(np.sin(t*.01)), w=float(np.cos(t*.01))))
                tap.pose(NS(header=header("map", now, t), child_frame_id="body",
                            pose=NS(pose=pose), _connection_header=links["odom"]))
            tap.scan(NS(header=header("mid360", start, k), timebase=start, lidar_id=0, point_num=3,
                        points=[point(2., 0., 0), point(2., 1., 40_000_000), point(8., -1., 80_000_000)],
                        _connection_header=links["lidar"]))
            now += 2_000_000
            receipt, raw = tap.step()
            report = event(receipt)
            if report["groups"] != 3 or not report["occupied"] or not report["usable"]:
                raise ValueError("synthetic moving map self-check failed")
            results.append(report["grid_sha"])
            if archive:
                archive.append(report, raw)
            now = start+100_000_000
        tap.stop("end of synthetic input")
    seal = archive.close(receipt) if archive else None
    if archive:
        verify(output, seal)
    return dict(event="synthetic_only", frames=len(results), grids=results, seal_sha=seal)


def main(args=None):
    parser = argparse.ArgumentParser(description=__doc__)
    modes = parser.add_subparsers(dest="mode", required=True)
    test = modes.add_parser("self-check")
    test.add_argument("--output", type=Path)
    replay = modes.add_parser("replay")
    replay.add_argument("folder", type=Path)
    replay.add_argument("--seal-sha", required=True)
    live = modes.add_parser("listen", help="explicit ROS1 subscription only")
    live.add_argument("config", type=Path)
    live.add_argument("--config-sha", required=True)
    live.add_argument("--packets", type=int, required=True)
    live.add_argument("--output", type=Path)
    live.add_argument("--record", action="store_true", help="also export raw fields for offline replay")
    a = parser.parse_args(args)
    if a.mode == "self-check":
        return self_check(a.output)
    if a.mode == "replay":
        return verify(a.folder, a.seal_sha)
    return listen(a.config, a.config_sha, a.packets, a.output, a.record)


if __name__ == "__main__":
    try:
        _emit(main())
    except (Exception, KeyboardInterrupt) as error:
        _emit(dict(event="stopped", reason=str(error) or type(error).__name__))
        raise SystemExit(1)
