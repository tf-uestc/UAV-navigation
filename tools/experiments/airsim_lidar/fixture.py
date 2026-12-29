"""Loopback AirSim RPC fixture. No renderer, simulator commands, dataset or model."""
from contextlib import contextmanager
import json
import math
import socket
import socketserver
import threading
import time

import numpy as np

from adapters.airsim.lidar_profile import NAME, settings
from adapters.airsim.stream import DRONE


def room(mode):
    """Synthetic local hits. Left wall, unmeasured rear sector and far returns elsewhere."""
    if mode not in ("room", "clear", "rear_gap", "empty", "sparse", "wall", "front_gap", "front_wall"):
        raise ValueError(mode)
    if mode == "empty":
        return []
    spec = settings()
    channels = spec["NumberOfChannels"]
    n = spec["PointsPerSecond"]//spec["RotationsPerSecond"]//channels
    az = np.arange(n)*2.*math.pi/n
    el = np.radians(np.linspace(spec["VerticalFOVUpper"], spec["VerticalFOVLower"], channels))
    a, b = np.meshgrid(az, el)
    # Local FRD vectors. Front +x, left -y, up -z.
    dirs = np.stack((np.cos(a)*np.cos(b), np.sin(a)*np.cos(b), -np.sin(b)), axis=2).reshape(-1, 3)
    if mode in ("room", "rear_gap"):
        dirs = dirs[dirs[:, 0] >= -.8]
    if mode == "front_gap":
        dirs = dirs[dirs[:, 0] <= .8]
    if mode == "sparse":
        dirs = dirs[::4]
    ranges = np.full(len(dirs), 9.)
    if mode == "front_wall":
        distances = 1.2/np.maximum(dirs[:, 0], .001)
        mask = ((distances < ranges) & (np.abs(dirs[:, 1]*distances) < .45)
                & (np.abs(dirs[:, 2]*distances) < .30))
        ranges[mask] = distances[mask]
    if mode in ("room", "wall"):
        distances = 1.2/np.maximum(-dirs[:, 1], .001)
        mask = ((distances < ranges) & (np.abs(dirs[:, 0]*distances) < .45)
                & (np.abs(dirs[:, 2]*distances) < .3))
        ranges[mask] = distances[mask]
    return (ranges[:, None]*dirs).astype("<f4").ravel().tolist()


class Source:
    def __init__(self, mode):
        self.mode = mode
        self.cache = {}
        self.freeze = False
        self.last = self.reads = 0
        self.errors = []

    def dispatch(self, method, args):
        if method == "ping" and args == []:
            return True
        if method == "listVehicles" and args == []:
            return [DRONE]
        if method == "getSettingsString" and args == []:
            return json.dumps(dict(Vehicles={DRONE: dict(Sensors={NAME: settings()})}))
        if method == "getMultirotorState" and args == [DRONE]:
            return dict(timestamp=time.time_ns())
        if method == "getLidarData" and args == [NAME, DRONE]:
            now = time.time_ns()
            if not self.freeze and now-self.last >= 100_000_000:
                self.last = now
            self.reads += 1
            if self.mode not in self.cache:
                self.cache[self.mode] = room(self.mode)
            return dict(time_stamp=self.last, point_cloud=self.cache[self.mode])
        raise ValueError("unexpected RPC method or arguments: "+str(method))


class Wire(socketserver.BaseRequestHandler):
    def handle(self):
        import msgpack
        self.request.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        reader = msgpack.Unpacker(raw=False)
        try:
            while True:
                chunk = self.request.recv(4096)
                if not chunk:
                    return
                reader.feed(chunk)
                for kind, seq, name, args in reader:
                    if kind != 0:
                        raise ValueError("expected a MsgPack request")
                    value = self.server.source.dispatch(name, args)
                    self.request.sendall(msgpack.packb([1, seq, None, value], use_single_float=True))
        except (ConnectionError, socket.timeout):
            return
        except Exception as exc:
            self.server.source.errors.append(repr(exc))
            raise


@contextmanager
def rpc_source(port, mode="room"):
    class PrivateServer(socketserver.ThreadingTCPServer):
        allow_reuse_address = True
        daemon_threads = True

    with PrivateServer(("127.0.0.1", port), Wire) as server:
        source = server.source = Source(mode)
        source.port = server.server_address[1]
        thread = threading.Thread(target=server.serve_forever, args=(.04,), daemon=True)
        thread.start()
        try:
            yield source
        finally:
            server.shutdown()
            thread.join(2.)
            if source.errors or thread.is_alive():
                raise RuntimeError("RPC fixture did not stop cleanly: "+repr(source.errors))
