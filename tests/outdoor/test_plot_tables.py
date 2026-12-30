import unittest
from tools.outdoor.plot_tables import check_id, timeline


class Bins(unittest.TestCase):
    def sample(self):
        meta = dict(flight_s=1., flight_samples=5,
                    events=[dict(event="rolling_brake",time_s=.85),dict(event="ignore",time_s=.6)],
                    stops=[dict(start_s=.12,end_s=.75)],
                    switches=[dict(time_s=.13)],
                    gaps=[(.18,.88)], gates=[dict(point=(102,43,8),hit_s=None)],
                    retarget_s=None)
        data = dict(times=[-.1,0.,.1,.1,.18,.88,1.,1.5], speeds=[2.,0.,5.,1.,0.,2.,1.,8.],
                    points=[(100+t,42,8) for t in range(8)])
        raw = [dict(velocity_ned=[0.,v,0.]) for v in data["speeds"]]
        return meta, data, raw

    def test_relative_extrema_and_interruption(self):
        s = timeline(*self.sample())
        self.assertEqual(s["buckets"][1:3], [None,None])
        self.assertEqual(s["buckets"][0][4:],[0.,.333,1.,11.25,3])
        self.assertEqual(s["buckets"][-1][4:],[1.,1.5,2.,8.333,2])
        self.assertEqual(s["buckets"][0][1:4],[1.67,0.,0.])
        self.assertEqual(s["targets"],[[1.,1.,0.,None]])
        self.assertEqual(s["events"],[["rolling_brake",.85]])
        self.assertEqual(s["stops"],[[.12,.75]])
        self.assertEqual(s["switches"],[.13])
        self.assertEqual(s["gaps"],[[.18,.88]])

    def test_reject(self):
        for path in ["../junk","a/b",None,"","run\nopt"]:
            with self.assertRaises(ValueError):
                check_id(path)
        a,b,c = self.sample()
        b["times"][4] = .03
        with self.assertRaises(ValueError):
            timeline(a,b,c)
        a,b,c = self.sample()
        c[3]["velocity_ned"][0] = float("inf")
        with self.assertRaises(ValueError):
            timeline(a,b,c)
        with self.assertRaises(ValueError):
            timeline(a,b,c[:5])
