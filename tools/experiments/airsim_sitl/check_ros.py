"""Start a temporary private ROS master for each case. No connection to an existing ROS graph."""
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import tempfile
import time

here = Path(__file__).resolve().parent


def probe(step):
    with tempfile.TemporaryDirectory(prefix='ego-ros-') as home:
        env = dict(os.environ, ROS_HOME=home, ROS_LOG_DIR=home, ROS_IP="127.0.0.1",
                   ROS_HOSTNAME="127.0.0.1", UAV_ODOM_TOPIC="/sandbox/odom")
        with socket.socket() as s:
            s.bind(("127.0.0.1",0))
            port = str(s.getsockname()[1])
        env["ROS_MASTER_URI"] = "http://127.0.0.1:"+port
        with tempfile.TemporaryFile() as log:
            params = ["telemetry:=true"] if step=="joint" else []
            if step.startswith("live:"):
                params = ["telemetry:=true","system_id:=1","sitl_port:=18570"]
            launch = subprocess.Popen(["roslaunch","-p",port,str(here/"planning.launch")]+params,
                cwd=home, stdout=log, stderr=subprocess.STDOUT, env=env, start_new_session=True)
            try:
                deadline = time.monotonic()+10
                while time.monotonic() < deadline and launch.poll() is None:
                    try:
                        with socket.create_connection(("127.0.0.1",int(port)),timeout=.2):
                            break
                    except OSError:
                        time.sleep(.1)
                else:
                    raise RuntimeError("private ROS master did not start")
                result = subprocess.run([sys.executable, str(here/"ros_probe.py"), str(step)],
                    env=env, timeout=28, capture_output=True, text=True)
                if result.returncode or launch.poll() is not None:
                    log.seek(0)
                    errors = [l[:180] for l in log.read().decode(errors='replace').splitlines()
                              if any(q in l.lower() for q in ("error","exception","unknown planned","failed","warn","died"))]
                    raise RuntimeError((result.stderr[-420:], errors[-4:]))
                print(result.stdout.strip(),flush=True)
            finally:
                if launch.poll() is None:
                    launch.send_signal(signal.SIGINT)
                    launch.wait(timeout=30)


if __name__ == "__main__":
    if sys.argv[1:2] == ["--stationary"]:
        if len(sys.argv)!=3:
            raise SystemExit("supply path to px4-local.json")
        probe("live:"+str(Path(sys.argv[2]).resolve(strict=True)))
    else:
        for step in sys.argv[1:] or ["wall"]:
            if step.startswith("live:"):
                raise SystemExit("use --stationary")
            probe(step)
