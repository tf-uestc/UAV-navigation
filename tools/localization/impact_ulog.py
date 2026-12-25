"""Optional PX4 ULog check for Gazebo Classic landings (requires pyulog)."""
import argparse
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[2]))
from tools.localization.evaluate import write


def impact(data):
    """Find first near-ground arrest of a normal descent, using NED down-positive."""
    gt=data["vehicle_local_position_groundtruth"]
    ctrl=data["vehicle_local_position"]
    imu=data["sensor_combined"]
    end=np.median(gt["z"][-35:])
    falling=np.flatnonzero((gt["z"]>end-.05)&(gt["vz"]>.3)&(gt["timestamp"]>3e7))
    if not len(falling):
        raise ValueError("no near-ground descent")
    start=falling[0]
    arrest=np.flatnonzero(gt["vz"][start:]<.15)
    if not len(arrest):
        raise ValueError("no touchdown")
    t=gt["timestamp"][start+arrest[0]]/1e6
    ti=imu["timestamp"]/1e6
    a=imu["accelerometer_m_s2[2]"][(ti>t-.035)&(ti<t+.035)]
    times=ctrl["timestamp"]/1e6
    if len(a)<4 or times[0]>t-.06 or times[-1]<t+.04:
        raise ValueError("insufficient IMU or velocity coverage")
    vz=np.interp(t+np.array([-.06,.04]),times,ctrl["vz"])
    return dict(contact_s=t,accel_min_m_s2=float(a.min()),accel_max_m_s2=float(a.max()),
                vz_before_m_s=float(vz[0]),vz_after_m_s=float(vz[1]))


def main():
    from pyulog import ULog
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("output",type=Path)
    p.add_argument("logs",type=Path,nargs="+")
    args=p.parse_args()
    rows=[]
    for f in args.logs:
        log=ULog(str(f),message_name_filter_list=[
            "vehicle_local_position_groundtruth","vehicle_local_position","sensor_combined"])
        data={d.name:d.data for d in log.data_list if d.multi_id==0}
        rows.append(dict(ulog=f.name,**impact(data)))
    write(args.output,rows)


if __name__=="__main__":
    main()
