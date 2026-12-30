import unittest
from types import SimpleNamespace as N
from unittest.mock import patch
from adapters.airsim.clock_bridge import SyncEvidence


def sample(offset=1_600_000_000_000_001_579, rtt=3.1, bias=0,i=0):
    remote=203_000_000_000+i*20_000_000
    stamp=N(to_nsec=lambda:remote+offset+bias)
    return N(header=N(stamp=stamp),remote_timestamp_ns=remote,estimated_offset_ns=offset,
             round_trip_time_ms=rtt)


class NativeSyncTest(unittest.TestCase):
    def test_require_boot_millisecond_phase(self):
        s=SyncEvidence()
        good=sample(i=509)
        for i in range(510):
            s.status(sample(i=i))
        for i in range(12):
            s.observe(good.header.stamp.to_nsec()+i*1000000+1)
        self.assertFalse(s.ready())
        self.assertEqual(s.record()["ticks"],12)
        for i in range(12):
            s.observe(good.header.stamp.to_nsec()+(12+i)*1000000)
        self.assertTrue(s.ready())
        with patch("time.monotonic_ns",return_value=s.last[1]+500000001):
            self.assertFalse(s.ready())
        s.observe(good.header.stamp.to_nsec()+30000001)
        self.assertFalse(s.ready())

    def test_duplicates_never_count_twice(self):
        s=SyncEvidence()
        for _ in range(530):
            s.status(sample())
            s.observe(sample().header.stamp.to_nsec())
        self.assertEqual(s.valid,1)
        self.assertFalse(s.ready())
        for i in range(1,510):
            s.status(sample(i=i))
        for _ in range(530):
            s.observe(sample(i=509).header.stamp.to_nsec())
        self.assertEqual(s.matched,1)
        self.assertFalse(s.ready())

    def test_invalid_timing_never_unlocks(self):
        s=SyncEvidence()
        for _ in range(510):
            for bad in (sample(0),sample(rtt=10.),sample(rtt=-1.),sample(bias=90000000)):
                s.status(bad)
            s.observe(sample().header.stamp.to_nsec())
        self.assertEqual(s.valid,0)
        self.assertFalse(s.ready())
