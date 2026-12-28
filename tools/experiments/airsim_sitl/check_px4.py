"""Loopback PX4 SITL handshake only. No serial device, physical vehicle, or flight commands."""
import collections
import json
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import tempfile
import time


def ticks(payload):
    offset = 0
    for i in range(6500):
        start = offset
        for _ in range(2 if i%25 == 24 else 1):
            header = payload[offset]
            offset += payload[offset+1] + {0xfd:12,0xfe:8}[header]
        if offset > len(payload):
            raise ValueError("truncated MAVLink fixture")
        yield payload[start:offset]
    if offset != len(payload):
        raise ValueError("unexpected packets")


def run(build, joint=False):
    if build.name != "px4_sitl_default" or not (build/"etc/init.d-posix/airframes/10016_none_iris").is_file():
        raise RuntimeError("expected PX4 1.14 none_iris SITL")
    if any(p.read_text().strip() in {"px4","mavros_node"} for p in Path("/proc").glob("[0-9]*/comm") if p.is_file()):
        raise RuntimeError("PX4 or MAVROS already running")
    with tempfile.TemporaryDirectory(prefix="sitl-wire-") as tmp, socket.socket() as server:
        helper = Path(tmp)/"sim_wire"
        subprocess.run(["g++","-std=c++14","-Wno-address-of-packed-member","-I"+str(build/"mavlink"),
                        str(Path(__file__).resolve().with_name("sim_wire.cpp")), "-o",str(helper)],check=True)
        payload = subprocess.check_output([str(helper),"imu"])
        samples = list(ticks(payload))
        if joint:
            with socket.socket(type=socket.SOCK_DGRAM) as listener:
                listener.bind(("127.0.0.1",14550))
        # Same TCP simulator interface as AirSim, separate SITL instance 8.
        server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        server.bind(("127.0.0.1",4568))
        server.listen(1)
        server.settimeout(10)
        env = dict(PATH=os.environ['PATH'], HOME=tmp, PX4_SIM_MODEL="none_iris",
                   PX4_SYS_AUTOSTART="10016", PX4_SIM_HOST_ADDR="127.0.0.1")
        with tempfile.TemporaryFile() as log:
            proc = subprocess.Popen([str(build/"bin/px4"),"-i","8","-d",str(build/"etc")],
                                    stdout=log,stderr=subprocess.STDOUT,env=env,
                                    cwd=tmp,stdin=subprocess.DEVNULL,start_new_session=True)
            child = None
            try:
                conn, _ = server.accept()
                with conn:
                    if joint:
                        child = subprocess.Popen([sys.executable, str(Path(__file__).with_name("check_ros.py")), "joint"])
                    conn.settimeout(.002)
                    buf = bytearray()
                    for i, sample in enumerate(samples):
                        conn.sendall(sample)
                        until = time.monotonic()+.0035
                        while time.monotonic() < until:
                            try:
                                part = conn.recv(8192)
                                if not part: raise RuntimeError("SITL closed simulator channel")
                                buf.extend(part)
                            except socket.timeout:
                                pass
                        if i>=1200 and len(buf)>1000 and (not child or child.poll() is not None):
                            break
                    packets = subprocess.check_output([str(helper),"decode"],input=buf).decode().splitlines()
                    counts = collections.Counter(int(p.split()[0]) for p in packets)
                    if not counts[93]:
                        raise RuntimeError(("no actuator feedback",dict(counts)))
                    print(json.dumps(dict(simulation="none_iris", tcp_port=4568, imu_frames=i+1,
                                         received_by_id=dict(counts), armed=False)))
                    if child and child.wait(timeout=20):
                        raise RuntimeError("check_ros failed")
            except Exception:
                log.seek(0)
                print(log.read().decode(errors="replace")[-950:],file=sys.stderr)
                raise
            finally:
                if proc.poll() is None:
                    proc.send_signal(signal.SIGINT)
                    try:
                        proc.wait(timeout=4)
                    except subprocess.TimeoutExpired:
                        proc.terminate()
                        try:
                            proc.wait(timeout=3)
                        except subprocess.TimeoutExpired:
                            proc.kill()
                            proc.wait()
                if child and child.poll() is None:
                    child.wait(timeout=65)


if __name__ == "__main__":
    run(Path(sys.argv[1]).resolve(), "--joint" in sys.argv)
