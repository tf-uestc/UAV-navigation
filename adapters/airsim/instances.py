"""A private PX4 SITL / AirSim slot per interpreter. No configurable FCU endpoint."""
from pathlib import Path
import math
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


def telemetry(template, output, slot, *, sim_time=False):
    tree = xml.parse(str(template))
    if sim_time:
        tree.getroot().insert(0,xml.Element("param",name="/use_sim_time",value="true",type="bool"))
    node = tree.find("node")
    if sim_time:
        # Enable the native MAVROS synchronizer. Without this connection rate,
        # ros::Time::now() can alias multiple FCU samples to one renderer tick.
        for name,value,kind in (("conn/timesync_rate","50.0","double"),
                                ("time/timesync_mode","MAVLINK","str"),
                                ("time/convergence_window","500","int"),
                                ("time/max_rtt_sample","10","int")):
            xml.SubElement(node,"param",name=name,value=value,type=kind)
    node.find("param[@name='fcu_url']").set("value", endpoint(slot))
    node.find("param[@name='target_system_id']").set("value", str(1+slot))
    tree.write(str(output))
    return output


def startup(src, dest, slot, *, declination_deg=None):
    """Use an attempt-local copy. Stock PX4 GCS defaults to destination 14550 on every instance."""
    p = ports(slot)
    shutil.copytree(src, dest)
    mav = dest/"init.d-posix/px4-rc.mavlink"
    data = mav.read_text()
    base = "mavlink start -x -u $udp_gcs_port_local -r 4000000 -f"
    if data.splitlines().count(base) != 1:
        raise RuntimeError("unexpected SITL GCS startup")
    mav.write_text(data.replace(base+"\n", base+" -o %d -t 127.0.0.1\n" % p["mavros"]))
    if declination_deg is not None:
        if not math.isfinite(declination_deg) or not -180. <= declination_deg <= 180.:
            raise ValueError("invalid simulator declination")
        init = dest/"init.d-posix"
        params = init/"px4-rc.params"
        if ((init/"rcS").read_text().splitlines().count(". px4-rc.params") != 1
                or "EKF2_DECL_TYPE" in params.read_text() or "EKF2_MAG_DECL" in params.read_text()):
            raise RuntimeError("unexpected SITL magnetic startup")
        # PX4 v1.14 mask 4 keeps declination fusion. Use the model value
        # instead of geographic lookup. Do not persist learned values.
        with params.open("a") as stream:
            stream.write("\nparam set EKF2_DECL_TYPE 4\nparam set EKF2_MAG_DECL %.8f\n" % declination_deg)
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
