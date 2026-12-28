import io
import contextlib
import json
from pathlib import Path
from types import SimpleNamespace
from unittest import TestCase, mock
import xml.etree.ElementTree as ET

from adapters.airsim.stack import HERE, PORTS, idle
from benchmarks.uav_on.continuous_score import bounded
from tools.experiments.continuous import queue
from run import main


class Deployment(TestCase):
    @mock.patch.object(queue, "read_tasks", return_value=[dict(episode_id=str(i)) for i in range(51)])
    def test_serial_matrix(self, tasks):
        args = SimpleNamespace(data=Path("/missing-data"), upstream=Path("/no-source"), out=Path("/unused"),
                               ue_bin="sample", ue_user="uavsim", sitl_build="sample", model="mock")
        jobs = list(queue.matrix(args.data, "CabinLake", "full"))
        self.assertEqual(len(jobs), 255)
        self.assertEqual(len({queue.result_file(args.out, r) for r in jobs}), len(jobs))
        for phase, size in (("stationary", 2), ("smoke", 2), ("single", 5), ("pilot", 15), ("controls", 6)):
            batch = list(queue.matrix(args.data, "CabinLake", phase))
            self.assertEqual(len(batch), size)
            for row in batch:
                if row["motion"] == "discrete":
                    continue
                with contextlib.redirect_stdout(io.StringIO()) as stream:
                    main([*queue.continuous_cmd(args, row)[2:], "--dry-run"])
                plan = json.loads(stream.getvalue())
                self.assertEqual(plan["workers_per_host"], 1)
                self.assertEqual(plan["stage"], row["stage"])
        with self.assertRaises(ValueError):
            list(queue.matrix(args.data, "Slum", "full"))

    def test_caps_keep_failed_denominator(self):
        row = dict(path_m=180., wall_s=855, surveys=23, vlm_calls=21, sr=1, spl=.3)
        self.assertEqual(bounded(row)["bounded_sr"], 1)
        for k, value in (("path_m", 201.), ("surveys", 25), ("wall_s", 901), ("vlm_calls", 33)):
            result = bounded(dict(row, **{k: value}))
            self.assertEqual(result["bounded_spl"], 0)
            self.assertEqual(result["over_budget"], [k])

    def test_loopback_telemetry_only(self):
        self.assertEqual(len(set(PORTS.values())), len(PORTS))
        node = ET.parse(str(HERE/"telemetry.launch")).find("node")
        self.assertEqual(node.find("param[@name='fcu_url']").get("value"),
                         "udp://127.0.0.1:14550@127.0.0.1:18570")
        self.assertNotIn("setpoint", node.find("rosparam").text)
        inc = ET.parse(str(HERE/"planner.launch")).find("include")
        self.assertEqual(inc.find("arg[@name='require_known_space']").get("value"), "true")

    def test_occupied_rpc_refused(self):
        with mock.patch("socket.socket") as create:
            create.return_value.__enter__.return_value.bind.side_effect = OSError("busy")
            with self.assertRaises(RuntimeError):
                idle()
            create.return_value.__enter__.return_value.bind.assert_called_once_with(("127.0.0.1", 41451))
