"""The video recorder, unlike the fixed-route recorder, runs past post_hold."""
from copy import deepcopy
from unittest import TestCase

from tools.outdoor.flight_score import MAX_GAP, NS, video_close


def example():
    def marker(event, value):
        return dict(event=event, s=value, mono_ns=int(value*NS), sim_ns=int(value*NS),
                    wall_ns=int(value*NS), ros_ns=int(value*NS))
    frames = [dict(file="%06d.png" % i, index=i, sha256="h%d" % i,
                   mono_ns=s*NS, sim_ns=s*NS) for i, s in enumerate((1, 7, 9))]
    def pair(i, phase):
        f = frames[i]
        return [dict(event="demo_exposure", phase=phase, **f),
                dict(event="demo_detection", phase=phase, stamp_ns=f["sim_ns"], index=i,
                     cached=False, ledger_id=25+i, received_mono_ns=f["mono_ns"]+NS//2,
                     status="ok", box=[100, 200, 250, 500])]
    journal = (pair(0, "start")+[marker("flight_begin", 2), marker("post_hold", 6)]+
               pair(1, "finish")+[marker("video_end", 9), marker("clock_summary", 9.2)])
    return [dict(kind="video", split="D", vertices=[]), dict(stage="video", ended_ns=10*NS),
            journal, [marker("row", 9.1)], frames]


class VideoClose(TestCase):
    def test_last_bound(self):
        args = example()
        self.assertEqual(video_close(*args), int(9.2*NS))
        args[2][-1]["sim_ns"] = int(10*NS)
        self.assertEqual(video_close(*args), 9*NS+int(MAX_GAP*NS))

    def test_only_verified_confirmation(self):
        for path, value in (
                ((0, "kind"), "straight"), ((0, "split"), "H"), ((0, "vertices"), [[0,0,0]]),
                ((1, "stage"), "route"), ((1, "ended_ns"), NS),
                ((2, 4, "phase"), "start"), ((2, 5, "cached"), True),
                ((2, 5, "ledger_id"), 25), ((2, 5, "stamp_ns"), 6*NS),
                ((2, 5, "received_mono_ns"), 10*NS), ((2, 6, "s"), 6),
                ((2, 6, "wall_ns"), 2*NS), ((2, 7, "sim_ns"), 8*NS),
                ((3, 0, "mono_ns"), 10*NS), ((3, 0, "ros_ns"), 6*NS),
                ((4, 1, "sha256"), "changed"), ((4, 2, "sim_ns"), 10*NS)):
            with self.subTest(path=path), self.assertRaises(ValueError):
                args = example()
                at = args
                for part in path[:-1]:
                    at = at[part]
                at[path[-1]] = value
                video_close(*args)

    def test_missing_or_repeated_marker(self):
        for index in range(8):
            for extra in (False, True):
                args = example()
                events = args[2]
                if extra:
                    events.append(deepcopy(events[index]))
                else:
                    events.pop(index)
                with self.subTest(index=index, duplicate=extra), self.assertRaises(ValueError):
                    video_close(*args)
