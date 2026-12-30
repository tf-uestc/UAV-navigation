"""Own a single local renderer and, when requested, the pinned software-in-loop graph."""
import copy
import json
import os
from pathlib import Path
import signal
import socket
import subprocess
import tempfile
import time
import math

from navigation_core.settings import load
from navigation_core.storage import write_json
from tools.experiments.airsim_sitl.sitl_settings import convert
from .sim import settings
from .field import DEFAULT_GEO, scene_declination
from .instances import SLOT, PORTS, isolated_settings, lease, startup, telemetry

HERE = Path(__file__).resolve().parent
PX4_REV = "b8c541dd7277ed735139d7d1bfb829d61fbe29fb"
EGO_OFFSET = .27


def retire_orphan_gateway(out):
    """roslaunch creates a separate process group for its Python child.

    Only a reparented gateway whose cwd is this attempt's private ROS home
    is eligible. Recheck identity immediately before signalling. Never
    signal another slot, a still-managed node or a whole process group.
    """
    home = Path(out).resolve()/"ros"
    if not home.is_dir() or home.is_symlink():
        return
    def identity(path):
        try:
            if os.readlink(path/"cwd") != str(home):
                return None
            meta = (path/"stat").read_text().rsplit(")",1)[1].split()
            cmd = (path/"cmdline").read_bytes().split(b"\0")
            if meta[1] == "1" and any(s.endswith(b"/managed_planner_node.py") for s in cmd):
                return meta[19]
        except (OSError, IndexError):
            pass
        return None
    for path in Path("/proc").glob("[0-9]*"):
        original = identity(path)
        if original is None:
            continue
        for sig in (signal.SIGTERM, signal.SIGKILL):
            if identity(path) != original:
                break
            try:
                os.kill(int(path.name),sig)
            except ProcessLookupError:
                break
            for _ in range(15):
                if identity(path) != original:
                    break
                time.sleep(.1)
        if identity(path) == original:
            raise RuntimeError("owned ROS gateway did not exit")


def profile(upstream, scene, pose, controller, ego=False, *, lidar=False):
    if type(lidar) is not bool or (lidar and not ego):
        raise ValueError("LiDAR requires the AirSim EGO profile")
    if controller not in ("simpleflight", "px4_sitl") or ego and controller != "px4_sitl":
        raise ValueError("invalid simulation profile")
    if not all(math.isfinite(x) for x in [*pose.ned, pose.yaw]) or abs(pose.pitch)+abs(pose.roll) > .01:
        raise ValueError("level simulation start required")
    with tempfile.TemporaryDirectory() as tmp:
        path = Path(tmp)/"base.json"
        settings(upstream, scene, load("continuous")["ports"]["rpc"], path)
        cfg = json.loads(path.read_bytes())
    if controller == "px4_sitl":
        cfg = convert(cfg)
    else:
        cfg.update(ClockSpeed=1)
    vehicle = cfg["Vehicles"]["Drone_1"]
    # AirSim X,Y are measured from PlayerStart. Verify the world pose after simulated ascent.
    vehicle.update(X=pose.ned[0], Y=pose.ned[1], Z=0, Yaw=math.degrees(pose.yaw))
    if ego:
        cfg.setdefault("OriginGeopoint", DEFAULT_GEO.copy())
        # The stock camera leaves a 1 m blind gap. At 0.15 m the packaged
        # rotors appear as obstacles. The sensor sweep clears them at 0.27 m.
        cam = copy.deepcopy(vehicle["Cameras"]["0"])
        cam["X"] = EGO_OFFSET
        vehicle["Cameras"]["ego_depth"] = cam
        if lidar:
            from .lidar_profile import NAME, settings as lidar_settings
            vehicle["Sensors"][NAME] = lidar_settings()
    return isolated_settings(cfg, SLOT)


def idle(px4=True):
    for name, port in PORTS.items():
        if not px4 and name != "rpc":
            continue
        kind = socket.SOCK_STREAM if name in ("rpc", "sim_tcp", "ros") else socket.SOCK_DGRAM
        with socket.socket(type=kind) as probe:
            if kind == socket.SOCK_STREAM:
                probe.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            try:
                probe.bind(("127.0.0.1", port))
            except OSError as exc:
                raise RuntimeError("busy simulator port %s (%s)" % (port, name)) from exc


def established(local, remote=None):
    for row in Path("/proc/net/tcp").read_text().splitlines()[1:]:
        col = row.split()
        if int(col[1].split(":")[1], 16) != local:
            continue
        if remote is None and col[3] == "0A":
            return True
        if (remote and col[3] == "01" and col[1].startswith("0100007F:")
                and col[2] == "0100007F:%04X" % remote):
            return True
    return False


def wait(predicate, seconds, check, label):
    end = time.monotonic()+seconds
    while time.monotonic() < end:
        check()
        if predicate():
            return
        time.sleep(.1)
    raise TimeoutError(label)


class Stack:
    def __init__(self, a, start_pose, out):
        self.args, self.pose, self.out = a, start_pose, out.resolve()
        self.px4 = a.controller == "px4_sitl"
        self.ego = a.motion == "ego"
        self.lidar = getattr(a, "lidar", False)
        if type(self.lidar) is not bool or self.lidar and not (self.px4 and self.ego):
            raise ValueError("LiDAR requires AirSim + PX4 SITL + EGO")
        self.procs = {}
        self.tmp = None
        self.lock = None
        self.running = False
        self.env = {k: v for k, v in os.environ.items()
                    if k in ("PATH", "HOME", "LANG", "PYTHONPATH", "LD_LIBRARY_PATH", "CMAKE_PREFIX_PATH")
                    or k.startswith("ROS_")}
        self.env.update(ROS_HOME=str(self.out/"ros"), ROS_LOG_DIR=str(self.out/"ros/log"),
                        ROS_MASTER_URI="http://127.0.0.1:%d" % PORTS["ros"],
                        ROS_IP="127.0.0.1", ROS_HOSTNAME="127.0.0.1",
                        UAV_ODOM_TOPIC="/airsim/planning_odom", OPENBLAS_NUM_THREADS="1")

    def start(self, name, cmd, cwd=None, env=None, user=None):
        from benchmarks.common.worker import start
        if name in self.procs:
            raise RuntimeError("duplicate process")
        proc = start(cmd, self.out/(name+".log"), cwd=cwd or self.out, env=env or self.env, user=user)
        self.procs[name] = proc
        with (self.out/"processes.jsonl").open("a") as f:
            print(json.dumps(dict(role=name, pid=proc.pid,
                                  user_dir=self.tmp.name if name == "ue" else None,
                                  ticks=Path("/proc/%d/stat" % proc.pid).read_text().rsplit(")", 1)[1].split()[19],
                                  executable=Path(cmd[0]).name)), file=f)

    def check(self):
        for name, proc in list(self.procs.items()):
            if proc.poll() is not None:
                raise RuntimeError("owned simulator process exited: "+name)
        if self.px4 and self.running and not tcp_link():
            raise RuntimeError("lost loopback simulator link")

    def stop(self, name):
        proc = self.procs.pop(name, None)
        if not proc or proc.poll() is not None:
            return
        for sig, delay in ((signal.SIGINT, 12), (signal.SIGTERM, 5), (signal.SIGKILL, 3)):
            if proc.poll() is not None:
                return
            try:
                os.killpg(proc.pid, sig)
                proc.wait(timeout=delay)
                return
            except ProcessLookupError:
                return
            except subprocess.TimeoutExpired:
                continue
        raise TimeoutError("unreaped simulator process "+name)

    def planner(self):
        self.stop("planner")
        options = ["use_lidar:=true"] if self.lidar else []
        if getattr(self.args, "outdoor_lidar", False):
            if not self.lidar or not self.px4 or not self.ego:
                raise RuntimeError("outdoor planner requires paired EGO LiDAR and SITL")
            options.append("outdoor_lidar:=true")
            witness=self.out/"witness"
            witness.mkdir(mode=0o700,exist_ok=True)
            options.append("outdoor_witness_dir:="+str(witness))
        rolling = getattr(self.args, "rolling", "E0")
        if rolling != "E0":
            if rolling not in ("E1", "E2") or not getattr(self.args, "outdoor_lidar", False):
                raise ValueError("invalid outdoor rolling mode")
            options.append("rolling:="+rolling)
            horizon=getattr(self.args,"horizon",2.8)
            if horizon not in (2.0,2.8):
                raise ValueError("unguarded rolling configuration")
            if horizon==2.0:
                options.append("compact_horizon:=true")
        self.start("planner", ["roslaunch", str(HERE/"planner.launch"), *options])

    def __enter__(self):
        try:
            self.boot()
            return self
        except BaseException:
            self.__exit__()
            raise

    def boot(self):
        import platform
        a = self.args
        if platform.system() != "Linux" or platform.machine() != "x86_64":
            raise RuntimeError("packaged renderer requires native x86_64 Linux")
        if self.px4:
            self.lock = lease(self.out, SLOT)
        idle(self.px4)
        import pwd
        user = pwd.getpwnam(a.ue_user)
        if not user.pw_uid or os.getuid() not in (0, user.pw_uid):
            raise RuntimeError("run the scene as the configured non-root user")
        exe = a.ue_bin.resolve(strict=True)
        if not exe.is_file() or not os.access(exe, os.X_OK) or exe.suffix == ".sh":
            raise RuntimeError("use the scene binary, not the upstream process manager")
        if self.px4:
            build = a.sitl_build.resolve(strict=True)
            rev = subprocess.check_output(["git", "-C", str(build.parents[1]), "rev-parse", "HEAD"],
                                          text=True).strip()
            if build.name != "px4_sitl_default" or rev != PX4_REV or not (build/"bin/px4").is_file():
                raise RuntimeError("build pinned PX4 v1.14.0 SITL first")
            for k in ("ROS_MASTER_URI", "ROS_IP", "ROS_HOSTNAME", "ROS_HOME", "ROS_LOG_DIR"):
                os.environ[k] = self.env[k]
            write_json(self.out/"ports.json", dict(slot=SLOT, ports=PORTS, system_id=1+SLOT))
        cfg = profile(a.upstream, a.scene, self.pose, a.controller, self.ego, lidar=self.lidar)
        if getattr(a, "outdoor_lidar", False):
            from .outdoor import configure
            fixture = getattr(a, "sensor_fixture", False)
            if not ((self.px4 and self.ego and self.lidar and not fixture) or
                    (fixture and not self.px4 and not self.ego)):
                raise ValueError("outdoor LiDAR requires isolated sensor fixture or EGO SITL")
            configure(cfg, fixture, getattr(a, "mount_z", None))
        write_json(self.out/"settings.json", cfg)
        self.tmp = tempfile.TemporaryDirectory(prefix="uav-on-local-")
        home = Path(self.tmp.name)
        path = home/"settings.json"
        write_json(path, cfg)
        path.chmod(0o644)
        if os.getuid() == 0:
            os.chown(home, user.pw_uid, user.pw_gid)
        env = dict(HOME=str(home), USER=user.pw_name, LOGNAME=user.pw_name,
                   XDG_RUNTIME_DIR=str(home), TMPDIR=str(home), LANG="C.UTF-8", PATH="/usr/local/bin:/usr/bin:/bin")
        self.start("ue", [str(exe), a.scene, "-RenderOffscreen", "-NoSound", "-NoVSync",
                          "--settings="+str(path), "-UserDir="+str(home), "-abslog="+str(home/"UE.log")],
                   exe.parents[3], env, user if os.getuid() == 0 else None)
        if self.px4:
            wait(lambda: established(PORTS["sim_tcp"]), 120, self.check, "package did not open the PX4 TCP server")
            root = self.out/"sitl"
            root.mkdir()
            declination = scene_declination(cfg) if self.ego else None
            etc = startup(build/"etc", self.out/"sitl-etc", SLOT, declination_deg=declination)
            if self.ego:
                write_json(self.out/"field.json", dict(model="AirSim dipole", geo=cfg["OriginGeopoint"],
                                                       declination_deg=declination, declination_mask=4))
            self.start("px4", [str(build/"bin/px4"), "-i", str(SLOT), "-d", str(etc)], root,
                       dict(PATH=os.environ["PATH"], HOME=str(root), PX4_SIM_MODEL="none_iris",
                            PX4_UXRCE_DDS_PORT=str(8888+SLOT),
                            PX4_SYS_AUTOSTART="10016", PX4_SIM_HOST_ADDR="127.0.0.1"))
            wait(tcp_link, 40, self.check, "missing loopback PX4 handshake")
            launch = telemetry(HERE/"telemetry.launch", self.out/"telemetry.launch", SLOT,
                               sim_time=getattr(a,"outdoor_lidar",False))
            self.start("mavros", ["roslaunch", "-p", str(PORTS["ros"]), str(launch)])
            wait(lambda: established(PORTS["ros"]), 20, self.check, "private ROS master failed")
            if getattr(a,"outdoor_lidar",False):
                import rosgraph
                master=rosgraph.Master("/outdoor_setup",master_uri=self.env["ROS_MASTER_URI"])
                wait(lambda: master.hasParam("/use_sim_time") and master.getParam("/use_sim_time") is True,
                     8,self.check,"private ROS time domain unavailable")
        wait(lambda: established(PORTS["rpc"]), 120, self.check, "missing renderer RPC")
        self.running = True
        self.check()

    def __exit__(self, *exc):
        self.running = False
        errors = []
        for name in reversed(list(self.procs)):
            try:
                self.stop(name)
            except Exception as err:
                errors.append(str(err))
        if self.ego and self.px4:
            try:
                retire_orphan_gateway(self.out)
            except Exception as err:
                errors.append(str(err))
        if self.tmp:
            log = Path(self.tmp.name)/"UE.log"
            if log.is_file() and not log.is_symlink():
                with log.open("rb") as source:
                    source.seek(max(0, log.stat().st_size-131072))
                    (self.out/"ue-tail.log").write_bytes(source.read())
            self.tmp.cleanup()
        if self.lock is not None:
            self.lock.close()
        if errors:
            raise RuntimeError(errors)


def tcp_link():
    # A listening socket alone is insufficient evidence of a PX4 simulator handshake.
    for row in Path("/proc/net/tcp").read_text().splitlines()[1:]:
        col = row.split()
        if (col[3] == "01" and col[1].startswith("0100007F:") and
                col[2] == "0100007F:%04X" % PORTS["sim_tcp"]):
            return True
    return False
