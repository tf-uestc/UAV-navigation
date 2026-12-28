"""A private PX4 SITL / AirSim slot per interpreter. No configurable FCU endpoint."""
from pathlib import Path
import os
import shutil
import subprocess
import time
import xml.etree.ElementTree as xml

from navigation_core.settings import load


def ports(slot):
    if type(slot) is not int or slot not in range(3):
        raise ValueError("invalid simulation slot")
    return {k: v+slot for k,v in load("continuous")["ports"].items()}


SLOT = int(os.environ.get("UAV_EGO_SLOT", "0"))
PORTS = ports(SLOT)


def endpoint(slot):
    p = ports(slot)
    return "udp://127.0.0.1:%d@127.0.0.1:%d" % (p["mavros"], p["px4_gcs"])


def isolated_settings(cfg, slot):
    """Disjoint AirSim TCP, RPC, control sockets and MAVLink target system."""
    p = ports(slot)
    cfg["ApiServerPort"] = p["rpc"]
    v = cfg["Vehicles"]["Drone_1"]
    if v["VehicleType"] == "PX4Multirotor":
        # This AirSim build uses VehicleSysID/CompID as the API *sender*.
        # PX4 ignores commands sent by its own autopilot identity.
        v.update(TcpPort=p["sim_tcp"], ControlPortLocal=p["air_control"],
                 ControlPortRemote=p["px4_api"], VehicleSysID=135+slot, VehicleCompID=50)
    return cfg


def telemetry(template, output, slot):
    tree = xml.parse(str(template))
    node = tree.find("node")
    node.find("param[@name='fcu_url']").set("value", endpoint(slot))
    node.find("param[@name='target_system_id']").set("value", str(1+slot))
    tree.write(str(output))
    return output


def startup(src, dest, slot):
    """Use an attempt-local copy. Stock PX4 GCS defaults to destination 14550 on every instance."""
    p = ports(slot)
    shutil.copytree(src, dest)
    mav = dest/"init.d-posix/px4-rc.mavlink"
    data = mav.read_text()
    base = "mavlink start -x -u $udp_gcs_port_local -r 4000000 -f"
    if data.splitlines().count(base) != 1:
        raise RuntimeError("unexpected SITL GCS startup")
    mav.write_text(data.replace(base+"\n", base+" -o %d -t 127.0.0.1\n" % p["mavros"]))
    return dest


def guard(attempt):
    """Share only with sibling workers launched under this dedicated output tree."""
    out = os.environ.get("UAV_EGO_POOL")
    pool = Path(out).resolve() if out else None
    if pool is not None and (pool not in attempt.parents or len(pool.parts) < 4):
        raise RuntimeError("run is outside the simulation pool")
    p = subprocess.run(["pgrep", "-x", "px4|mavros_node|rosmaster|gzserver"],
                       stdout=subprocess.PIPE, text=True)
    if p.returncode == 1:
        return
    if p.returncode or pool is None:
        raise RuntimeError("dedicated simulation host required")
    for pid in p.stdout.split():
        try:
            cwd = Path(os.readlink("/proc/%s/cwd" % pid))
        except FileNotFoundError:
            continue
        if pool not in cwd.parents:
            raise RuntimeError("unrelated session on simulation host")


def lease(attempt, slot):
    """Hold this slot across port preflight, SITL startup and full process cleanup."""
    import fcntl
    import tempfile
    path = Path(tempfile.gettempdir())/("uav-ego-%s.lock" % slot)
    fd = os.open(str(path), os.O_RDWR | os.O_CREAT | os.O_NOFOLLOW, 0o600)
    lock = os.fdopen(fd, "r+")
    try:
        # A previous UE process can still be closing its private directory
        # after its ROS and SITL nodes exit. Never steal a live slot.
        until = time.monotonic()+22.
        while True:
            try:
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
                break
            except BlockingIOError:
                if time.monotonic() >= until:
                    raise
                time.sleep(.2)
        guard(attempt)
        return lock
    except BaseException:
        lock.close()
        raise
