"""Handover after initialization. Restricted to our own local PX4 SITL process."""
import json
import os
from pathlib import Path
import subprocess
import time


def flags(text, gps):
    active=[s for s in text.split("Instance ")[1:] if "cs_gps:" in s]
    return bool(active) and all("cs_ev_pos: True" in row and "cs_ev_hgt: True" in row
                                and "cs_gps: "+str(gps) in row for row in active)


def handover(dest, verify_ground):
    owner=json.loads((dest/"start.json").read_text())["owner"]
    root=Path(owner["log"]).resolve().parent
    home=Path(os.environ["UAV_RUNTIME_HOME"]).resolve()
    if root.parent!=home/"logs" or owner["marker"]!="launch_project_rgbd.sh":
        raise RuntimeError("unexpected simulation supervisor")
    binaries=Path(os.environ["PX4_AUTOPILOT_DIR"])/"build/px4_sitl_default/bin"

    def local(tool,*args):
        group=int(owner["pid"])
        pids=[]
        for f in Path("/proc").glob("[0-9]*/comm"):
            try:
                pid=int(f.parent.name)
                if f.read_text().strip()=="px4" and os.getpgid(pid)==group and \
                        (f.parent/"cwd").resolve()==root/"px4-root" and \
                        (f.parent/"exe").resolve()==(binaries/"px4").resolve():
                    pids.append(pid)
            except (OSError,ValueError):
                continue
        if len(pids)!=1:
            raise RuntimeError("no uniquely owned simulation EKF")
        return subprocess.check_output([str(binaries/("px4-"+tool)),*args],timeout=2,
                                       text=True,stderr=subprocess.STDOUT)

    def wait_ready(gps):
        until=time.monotonic()+15
        count=0
        while time.monotonic()<until:
            msg=local("listener","estimator_status_flags","-n","1")
            count=count+1 if flags(msg,gps) else 0
            if count>=3:
                return msg
            time.sleep(.4)
        raise RuntimeError("external position fusion not confirmed, GPS="+str(gps))

    # Initialization uses simulated GPS. During the task, use the LIO frame
    # for position. No changes to arming, failsafes or estimator gates.
    before=wait_ready(True)
    verify_ground()
    change=local("param","set","EKF2_GPS_CTRL","0")
    after=wait_ready(False)
    verify_ground()
    (dest/"handover.json").write_text(json.dumps(dict(before=before,change=change,after=after)))
