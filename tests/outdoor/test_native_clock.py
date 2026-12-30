import struct
import time
import unittest
from types import SimpleNamespace as N
from unittest.mock import patch
from adapters.airsim.clock_bridge import BootSamples, unwrap, WRAP, MS


def packet(ms=1,x=1.,y=2.,z=-3.,seq=4):
    data=struct.pack("<I6f",ms,x,y,z,.0,.0,.0).rstrip(b"\0")
    return N(msgid=32,sysid=1,compid=1,framing_status=1,magic=253,seq=seq,
             len=len(data),payload64=[int.from_bytes(data[k:k+8],"little") for k in range(0,len(data),8)])


class NativeClockTest(unittest.TestCase):
    def setUp(self):
        self.s=BootSamples(1,lambda *args,**kwargs:None)
        self.enu=(2.,1.,3.)

    def test_unwrap_nearest_and_no_retime(self):
        self.assertEqual(unwrap(0,35*WRAP+12*MS),35*WRAP)
        self.assertEqual(unwrap(WRAP-MS,35*WRAP+12*MS),35*WRAP-MS)
        self.assertEqual(unwrap(0,35*WRAP-MS),35*WRAP)
        for t,now in [(123,WRAP),(WRAP,2*WRAP),(1*MS,WRAP+252*MS),
                      (60*MS,WRAP+10*MS),(10*MS,10*MS),(MS+7,WRAP+MS+7)]:
            with self.assertRaises(ValueError):
                unwrap(t,now)

    def feed(self,t):
        ms=t%(1<<32)
        self.s.raw(packet(ms=ms))
        r=self.s.qualify(ms*MS,9*WRAP+t*MS+MS,self.enu)
        self.assertEqual(r["stamp_ns"],9*WRAP+t*MS)
        self.s.accepted(r,r["stamp_ns"]+MS)

    def test_rollover_and_missing_receipt(self):
        for k in range(12):
            self.feed((1<<32)-6+k)
        self.assertTrue(self.s.ready())
        self.assertEqual(self.s.record()["valid"],12)
        with patch("time.monotonic_ns",return_value=time.monotonic_ns()+251*MS):
            self.assertFalse(self.s.ready())
        self.assertIsNone(self.s.qualify(1*MS,10*WRAP+1*MS,(3.,2.,1.)))
        self.assertFalse(self.s.ready())
        self.assertIsNotNone(self.s.error)

    def test_duplicates_and_conflicts(self):
        for _ in range(15):
            self.feed(12)
        self.assertEqual(self.s.valid,1)
        self.assertFalse(self.s.ready())
        self.s.raw(packet(ms=12,x=.45))
        self.assertEqual(self.s.conflicts,1)
        self.assertIsNone(self.s.qualify(12*MS,WRAP+13*MS,self.enu))

    def test_check_wire_and_headers(self):
        for key,value in [("sysid",2),("compid",0),("framing_status",2),("msgid",31),
                          ("magic",0),("payload64",[]),("len",40)]:
            p=packet()
            setattr(p,key,value)
            self.s.raw(p)
        self.assertEqual(len(self.s.wire),0)
        self.assertIsNone(self.s.qualify(MS,2*WRAP+MS,self.enu))
        self.assertEqual(self.s.dropped,1)
        self.s.raw(packet())
        self.assertIsNone(self.s.qualify(2*MS,2*WRAP+2*MS,self.enu))
        self.assertIsNone(self.s.qualify(0,2*WRAP+300*MS,self.enu))

    def test_stale_after_wait(self):
        for i in range(12):
            self.feed(i+1)
        self.assertTrue(self.s.ready())
        self.s.raw(packet(23))
        r=self.s.qualify(23*MS,9*WRAP+23*MS,self.enu)
        self.s.accepted(r,r["stamp_ns"]-1)
        self.assertFalse(self.s.ready())
