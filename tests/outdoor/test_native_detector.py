"""No-network tests for binding later native exposures to the central query."""
import json
import hashlib
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
import numpy as np

from tools.outdoor import highres_detect as h


class NativeDetector(unittest.TestCase):
    def test_missing_is_not_a_paid_detection(self):
        with patch.object(h,"detect") as call:
            r=h.q4_record(self.root,self.row,{self.key},"registry")
            self.assertEqual(r["status"],"no_registered_view")
            self.assertEqual(r["cost_cny"],0.)
            self.assertIsNone(r["ledger_id"])
            self.assertIsNone(r["box"])
            self.assertFalse((self.root/self.key/"native1024.json").exists())
            with self.assertRaises(ValueError):
                h.q4_record(self.root,self.row,{self.key},"other")
            (self.root/self.key/"native1024.json").write_bytes(b"{}")
            with self.assertRaises(ValueError):
                h.q4_record(self.root,self.row,{self.key},"registry")
            call.assert_not_called()

    def test_all_keys_and_expected_registry_required(self):
        data=json.dumps(dict(schema="native-registration-v1",aligned=[],rejected=[self.key],
                             plan_sha=hashlib.sha256(b"plan").hexdigest())).encode()
        (self.aux.parent/"eligibility.json").write_bytes(data)
        good=hashlib.sha256(data).hexdigest()
        with patch("tools.outdoor.highres_fixture._plan",return_value=b"plan"):
            self.assertEqual(h.registration([self.row],self.aux,set(),good),{self.key})
            for keys,sha in [(set(),"old"),({self.key},good),({"extra"},good)]:
                with self.assertRaises(ValueError):
                    h.registration([self.row],self.aux,keys,sha)

    def setUp(self):
        tmp=tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root=Path(tmp.name)/"main"
        self.aux=Path(tmp.name)/"aux"
        self.key="a"
        for folder in [self.root,self.aux]:
            (folder/self.key).mkdir(parents=True)
        self.photo=np.random.RandomState(17).randint(0,255,(1024,1024,3),np.uint8)
        self.meta=dict(png_sha="pixels",query_sha256=hashlib.sha256(b"target").hexdigest(),time_ns=43)
        raw=b'{"query":"target"}'
        (self.root/self.key/"sensor.json").write_bytes(raw)
        (self.aux/self.key/"highres.json").write_text(json.dumps(self.meta),encoding="utf8")
        self.row=dict(sensor_id=self.key,central_sha=hashlib.sha256(raw).hexdigest(),exposure_sha="a")
        m=patch("tools.outdoor.highres_fixture.load_sensor",return_value=(self.meta,self.photo))
        m.start()
        self.addCleanup(m.stop)
        self.previous=None

    def test_direct_native_image_and_cache(self):
        reply=dict(query="target",status="not_found",box=None,ledger_id=1,cost_cny=.001)
        def spy(photo,query,job,previous):
            self.assertIs(photo,self.photo)
            self.assertEqual(query,"target")
            self.assertIn("native",job)
            self.assertEqual(previous,self.previous)
            self.previous=reply
            return reply,previous is not None
        with patch.object(h,"detect",side_effect=spy):
            self.assertEqual(h.one(self.root,self.aux,self.row),(reply,False))
            self.assertEqual(h.one(self.root,self.aux,self.row),(reply,True))
            self.meta["time_ns"]+=1
            with self.assertRaises(ValueError):
                h.one(self.root,self.aux,self.row)

    def test_modified_query_blocked(self):
        self.meta["query_sha256"]="bad"
        with patch.object(h,"detect") as detect:
            with self.assertRaises(ValueError):
                h.one(self.root,self.aux,self.row)
            detect.assert_not_called()
