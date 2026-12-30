"""Independent wire, clock and trajectory consistency checks on temporary fixtures."""
import copy
import json
import math
from pathlib import Path
import struct
import tempfile
import unittest

from tools.outdoor.verify_boot import verify

MS = 1_000_000
WRAP = 2**32*MS
T0 = 417*WRAP - 100*MS
WALL = 56_000_000_000
LAUNCH = """<launch><param name="/use_sim_time" value="true"/>
<node pkg="mavros" type="mavros_node" name="mavros">
<param name="time/timesync_mode" value="PASSTHROUGH"/>
<param name="conn/timesync_rate" value="0.0"/>
<param name="fcu_url" value="udp://127.0.0.1:14550@127.0.0.1:18570"/>
<param name="target_system_id" value="1"/></node></launch>"""


def fixture():
    rows, history, trace = [], [], []

    def event(kind, ms, **kw):
        rows.append(dict(event=kind, s=ms/1000, **kw))

    def journal(kind, ms):
        n = len(history)
        event(kind, ms, method="passthrough_epoch_uint32_ms", valid=n, matched=n,
              raw_count=n, conflicts=0, dropped=0, ready=True, error=None,
              odom_offsets=copy.deepcopy(history[-12:]))

    event("time_domain", 0, sim_ns=T0, ros_ns=T0, mono_ns=WALL, source="AirSim.state.timestamp")
    for k in range(26):
        t = T0 + 20*k*MS
        elapsed = 20*k + 18
        now = WALL + elapsed*MS
        code = (t // MS) % 2**32
        raw = struct.pack("<I6f",code,1.,2.,-3.,.2,-.1,.03)
        sample = dict(stamp_ns=t,header_ns=code*MS,ros_ns=t+5*MS,accepted_ros_ns=t+17*MS,
                      enu=[2.,1.,3.],source_ns=now-9*MS,received_ns=now-10_000,sysid=1,
                      seq=(k*5+233)%256,payload=raw.hex())
        history.append(sample)
        event("boot_sample",elapsed,**sample)
        if k == 11:
            journal("timesync_start",elapsed+1)
            event("ground",elapsed+2,local=[2.,1.,3.,0.])
            journal("timesync_arm",elapsed+3)
            event("armed",elapsed+4)
            event("recorder_start",elapsed+5,journal_mono_s=WALL/1.e9)
        elif k > 11:
            trace.append(dict(local_enu=sample["enu"].copy(),odom_ns=t,
                              mono_ns=now+MS,read_end_ns=now+3*MS))
    event("odom_clock",520,waited=len(history),dropped=0)
    journal("timesync_final",521)
    event("clock_summary",522,sent=55,repeats=7,max_gap_s=.022,sim_ns=T0+520*MS)
    return rows,trace


class BootTest(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.events,self.trace = fixture()
        self.proof = dict(stage="route",start_ok=True,slot=0,run_id="test")
        self.cfg = LAUNCH

    def save(self,rows=None,trace=None):
        for name,items in (("events",self.events if rows is None else rows),
                           ("trajectory",self.trace if trace is None else trace)):
            (self.root/(name+".jsonl")).write_text("".join(json.dumps(x)+"\n" for x in items),
                                                  encoding="utf-8")
        (self.root/"attempt.json").write_text(json.dumps(self.proof),encoding="utf-8")
        (self.root/"telemetry.launch").write_text(self.cfg,encoding="utf-8")

    def test_unsigned_rollover_and_reused_odom(self):
        self.trace.insert(0, self.trace[0].copy())
        self.save()
        result = verify(self.root)
        self.assertEqual(result["accepted"],26)
        self.assertEqual(result["arm_checks"],1)
        self.assertEqual(result["trajectory"]["repeated_odom"],1)
        self.assertEqual(result["trajectory"]["worst_position_m"],0.)
        self.assertEqual(result["admitted_age_ms"]["min"],17.)
        self.assertEqual(len(result["files"]),4)
        json.dumps(result,allow_nan=False)

    def test_legacy_threshold_only_when_explicit(self):
        self.events[1]["accepted_ros_ns"] = T0+14*MS
        for e in self.events:
            if e["event"] in ("timesync_arm","timesync_start"):
                e["odom_offsets"][0]["accepted_ros_ns"] = T0+14*MS
        self.save()
        with self.assertRaises(ValueError):
            verify(self.root)
        self.assertEqual(verify(self.root,0)["accepted"],26)
        with self.assertRaises(ValueError):
            verify(self.root,-1)

    def test_changed_raw_payload_or_timestamp(self):
        row = self.events[1]
        for changes in ({"stamp_ns":T0+WRAP}, {"sysid":2}, {"seq":256},
                        {"source_ns":WALL-251*MS}, {"enu":[1.,2.,-3.]}, {"payload":"ab"},
                        {"header_ns":True}, {"ros_ns":T0-45*MS-1}, {"accepted_ros_ns":T0+251*MS},
                        {"payload":row["payload"][:-8]+struct.pack("<f",math.nan).hex()}):
            with self.subTest(changes=changes):
                events = copy.deepcopy(self.events)
                events[1].update(changes)
                self.save(events)
                with self.assertRaises(ValueError):
                    verify(self.root)

    def test_unbacked_guard_or_attempt(self):
        for field,value in (("ready",False),("valid",13),("conflicts",1),("odom_offsets",[])):
            events = copy.deepcopy(self.events)
            guard = next(r for r in events if r["event"]=="timesync_arm")
            guard[field] = value
            self.save(events)
            with self.assertRaises(ValueError):
                verify(self.root)
        self.save([r for r in self.events if r["event"]!="timesync_arm"])
        with self.assertRaises(ValueError):
            verify(self.root)
        self.proof.update(stage="clock_probe")
        self.save()
        with self.assertRaises(ValueError):
            verify(self.root)

    def test_gaps_extra_rows_and_close(self):
        for rows in (self.events[:2]+self.events[3:], self.events[:2]+self.events[1:],
                     self.events+[dict(self.events[1],s=.53)], self.events[:-1]):
            self.save(rows)
            with self.assertRaises(ValueError):
                verify(self.root)

    def test_trajectory_requires_exact_underlying_position_and_time(self):
        for edit in ({"odom_ns":T0+123*MS},{"local_enu":[2.,1.,3.001]},
                     {"read_end_ns":WALL+1_000*MS},{"mono_ns":WALL,"read_end_ns":WALL+MS}):
            trace = copy.deepcopy(self.trace)
            trace[0].update(edit)
            self.save(trace=trace)
            with self.assertRaises(ValueError):
                verify(self.root)

    def test_config_identity_and_missing_evidence(self):
        for before,after in (("PASSTHROUGH","MAVLINK"),("14550","14551"),
                             ("true","false"),("0.0\"/>","1.0\"/>")):
            self.cfg = LAUNCH.replace(before,after)
            self.save()
            with self.assertRaises(ValueError):
                verify(self.root)
        self.cfg = LAUNCH
        self.save()
        (self.root/"telemetry.launch").unlink()
        with self.assertRaises(ValueError):
            verify(self.root)


if __name__ == "__main__":
    unittest.main()
