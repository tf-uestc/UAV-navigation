"""Generate a separate PX4 profile from the validated UAV-ON camera template."""
import argparse
import json
from pathlib import Path
from tempfile import TemporaryDirectory


def convert(base):
    cfg = json.loads(json.dumps(base))
    if (cfg["SimMode"] != "Multirotor" or list(cfg["Vehicles"]) != ["Drone_1"]
            or cfg["LocalHostIp"]!="127.0.0.1"):
        raise ValueError("single local simulation required")
    v = cfg["Vehicles"]["Drone_1"]
    if v["VehicleType"] != "SimpleFlight":
        raise ValueError("unexpected source")
    cfg.update(ClockSpeed=1, ClockType="SteppableClock")
    # Preserve the four AirSim image cameras and IMU. Do not modify PX4 failsafes.
    v.update(VehicleType="PX4Multirotor", UseSerial=False, LockStep=True, UseTcp=True,
             TcpPort=4560, ControlPortLocal=14540, ControlPortRemote=14580,
             ControlIp="127.0.0.1")
    v["Sensors"].update(Barometer=dict(SensorType=1,Enabled=True,PressureFactorSigma=.0001825),
                        Gps=dict(SensorType=3,Enabled=True),Magnetometer=dict(SensorType=4,Enabled=True))
    validate(cfg)
    return cfg


def validate(cfg):
    try:
        _validate(cfg)
    except (TypeError, KeyError, AttributeError) as exc:
        raise ValueError("malformed or incomplete simulation profile") from exc


def _validate(cfg):
    v = cfg["Vehicles"]["Drone_1"]
    cam = v["Cameras"]["0"]
    if not (cfg["LocalHostIp"]=="127.0.0.1" and cfg["ApiServerPort"]==41451
            and cfg["ClockSpeed"]==1 and cfg["ClockType"]=="SteppableClock"
            and v["VehicleType"]=="PX4Multirotor" and v["UseSerial"] is False
            and v["LockStep"] is True and v["UseTcp"] is True and v["TcpPort"]==4560
            and v["ControlPortLocal"]==14540 and v["ControlPortRemote"]==14580
            and v["ControlIp"]=="127.0.0.1" and len(v["Cameras"])==4
            and all(cam[k]==x for k,x in zip(("X","Y","Z","Roll","Pitch","Yaw"),(1,0,0,0,0,0)))
            and any((c["ImageType"],c["Width"],c["Height"],c["FOV_Degrees"])==(2,256,256,90)
                    for c in cam["CaptureSettings"])):
        raise ValueError("unexpected simulation profile")


def generate(upstream, dest):
    from adapters.airsim.sim import settings
    with TemporaryDirectory() as tmp:
        path = Path(tmp)/"simple.json"
        settings(upstream, "CabinLake", 41451, path)
        cfg = convert(json.loads(path.read_bytes()))
    with dest.open("x", encoding="utf-8") as out:
        json.dump(cfg,out,indent=2)
        out.write("\n")


if __name__=="__main__":
    p = argparse.ArgumentParser()
    p.add_argument("upstream",type=Path)
    p.add_argument("dest",type=Path)
    a = p.parse_args()
    generate(a.upstream,a.dest)
