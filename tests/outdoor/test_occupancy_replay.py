"""Generated central packets only. A deliberately mocked F4 stream tests the join."""
import tempfile
import unittest
from hashlib import sha256
from pathlib import Path
from unittest.mock import patch

import cv2

from navigation_core.storage import write_json
from tests.outdoor.test_single_replay import _make
from tests.outdoor.test_frustum import _rig
from tests.outdoor import test_beam_replay
from tools.outdoor import occupancy_replay as replay, sensors


class Replay(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        root = Path(temp.name)
        self.sensor = root/"sensor"
        self.laser = root/"laser"
        self.f4 = root/"four"
        self.both = root/"both"
        items = []
        q = sha256()
        for n, kind in enumerate(("laser", "missing", "near", "no_packet"), 1):
            f = self.sensor/str(n)
            # Keep the existing two-layer fixture. Its original wide box
            # includes a large competing background. Use a closer crop for
            # the positive fixture and separately test the wide rejection.
            with patch("tests.outdoor.test_single_replay._rig",
                       side_effect=lambda hits: _rig(hits,box=(220,220,286,286))):
                _make(f,kind)
            q.update((replay._sha((f/"consensus.json").read_bytes())+
                     "  sensor/"+str(n)+"/consensus.json\n").encode())
            items.append(f)
        self.items = items
        self.opts = dict(count=4,sweeps=3,sensor_sha=test_beam_replay.BeamRun._seal(self),
                         q2_sha=q.hexdigest())

    def launch(self,**kw):
        with patch.object(cv2,"imread",side_effect=AssertionError("RGB")), \
             patch.object(sensors,"stereo_observations",side_effect=AssertionError("side")), \
             patch.object(sensors,"native_depth",side_effect=AssertionError("depth")):
            return replay.run(self.sensor,self.laser,**dict(self.opts,**kw))

    def pair(self):
        single = self.launch()
        self.f4.mkdir()
        write_json(self.f4/"settings.json",dict(modes=["F4","F4N"],receipt="consensus.json",
                   negative=True,base=None,secondary_sha="side",secondary_count=8))
        for n in range(1,5):
            name = f"{n}.json"
            record = replay._read(self.laser/name)
            a, = record["estimates"]
            primary = dict(a, mode="F4", side_inputs=[-1,1], source="fixture",
                           reason="declined",surface_enu=None,confidence=0.,support=0,range_m=None)
            primary.pop("proof")
            if n == 3:
                eye = primary["eye"]
                primary.update(surface_enu=[eye[0]+3.,eye[1],eye[2]],reason="",support=5,
                               confidence=.9,range_m=3.)
            control = dict(primary,mode="F4N",base_estimate=replay._estimate(primary),
                           controls={k:dict(valid=n==3) for k in replay._CONTROLS[:5]})
            record["estimates"]=[primary,control]
            write_json(self.f4/name,record)
        return dict(f4=self.f4,out=self.both,laser_sha=single["laser_sha"],side_sha="side",
                    f4_sha=replay._inventory(self.f4,self.items))

    def test_stable_and_incomplete(self):
        result=self.launch()
        self.assertEqual(result,self.launch())
        self.assertEqual(result["counts"],dict(frames=4,sweeps=3,returns=1))
        for name in ("sensor_sha","q2_sha","sweeps","count","out"):
            with self.assertRaises(ValueError):
                self.launch(**{name:None if name!="out" else self.both})
        point=self.laser/"1.json"
        data=replay._read(point)
        data["estimates"][0]["range_m"]=11.
        write_json(point,data)
        with self.assertRaises(ValueError):
            self.launch()

    def test_composite_pins_and_unchanged_measurements(self):
        join=self.pair()
        combined=self.launch(**join)
        self.assertEqual(combined["counts"]["new"],1)
        self.assertEqual(combined["counts"]["paired_returns"],2)
        self.assertEqual(combined,self.launch(**join))
        for n in range(1,5):
            record=f"{n}.json"
            row=replay._read(self.both/record)["estimates"][0]
            base,ctrl=replay._read(self.f4/record)["estimates"]
            expected=replay._read(self.laser/record)["estimates"][0] if n==1 else base
            self.assertEqual(replay._estimate(row),replay._estimate(expected))
            self.assertEqual(row["range_m"],expected["range_m"])
            self.assertEqual(row["f4n_controls"],ctrl.get("controls"))
        for key in ("f4_sha","laser_sha","side_sha"):
            with self.assertRaises(ValueError):
                self.launch(**dict(join,**{key:"bad"}))
        f=self.f4/"1.json"
        f.write_bytes(f.read_bytes()+b" ")
        with self.assertRaisesRegex(ValueError,"F4 stream"):
            self.launch(**join)

    def test_no_destination_overlap(self):
        with self.assertRaisesRegex(ValueError,"separate"):
            replay.run(self.sensor,self.sensor/"bad",**self.opts)

    def test_wide_fixture_declines_competing_background(self):
        f = self.sensor.parent/"9"
        _make(f,"laser")
        self.assertEqual(replay._measure(f)["reason"],"coverage:competing")
