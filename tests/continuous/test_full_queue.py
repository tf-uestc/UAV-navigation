import concurrent.futures as cf
from contextlib import closing
import json
import tempfile
from pathlib import Path
import unittest
import xml.etree.ElementTree as ET

from adapters.airsim.instances import ports, isolated_settings, telemetry, startup, endpoint
from adapters.airsim.stack import HERE
from benchmarks.uav_on.wallet import Wallet, RESERVE, CAP, NoFunds, amount
from tools.experiments.continuous.full import jobs, select


class Full(unittest.TestCase):
    def test_slots_and_destination(self):
        self.assertEqual(len({v for i in range(3) for v in ports(i).values()}),21)
        for invalid in (-1,3,True):
            with self.assertRaises(ValueError):
                ports(invalid)
        with tempfile.TemporaryDirectory() as f:
            root=Path(f)
            init=root/"etc/init.d-posix"
            init.mkdir(parents=True)
            name="init.d-posix/px4-rc.mavlink"
            (root/"etc"/name).write_text("mavlink start -x -u $udp_gcs_port_local -r 4000000 -f\n")
            for i in range(3):
                cfg=isolated_settings(dict(Vehicles=dict(Drone_1=dict(VehicleType="PX4Multirotor"))),i)
                v=cfg["Vehicles"]["Drone_1"]
                self.assertEqual(v["TcpPort"],4560+i)
                self.assertNotEqual(v["VehicleSysID"],i+1)
                self.assertEqual(cfg["ApiServerPort"],41451+i)
                path=startup(root/"etc",root/str(i),i)/name
                self.assertIn("-o %d -t 127.0.0.1"%(14550+i),path.read_text())
                node=ET.parse(telemetry(HERE/"telemetry.launch",root/"out.xml",i)).find("node")
                self.assertEqual(node.find("param[@name='fcu_url']").get("value"),endpoint(i))
                self.assertEqual(int(node.find("param[@name='target_system_id']").get("value")),1+i)

    def test_pairing_and_freeze(self):
        plan=jobs()
        self.assertEqual(len(plan),255)
        with self.assertRaises(ValueError):
            select(plan[:152])
        for arm in ("P1","P3","A4"):
            rows=[]
            for row in plan[:153]:
                r=dict(episode_id=row["episode"],bounded_sr=int(row["policy"]==arm),
                       collision=0,bounded_spl=.1,cost_cny=.03,vlm_calls=4)
                rows.append(dict(row,state="COMPLETED",result=json.dumps(r)))
            self.assertEqual(select(rows)["winner"],arm)
            rows[0]["state"]="RUNNING"
            with self.assertRaises(ValueError):
                select(rows)

    def test_concurrent_ceiling(self):
        with tempfile.TemporaryDirectory() as td:
            ledger=Wallet(Path(td)/"wallet.db")
            k=ledger.reserve("a","start",1,"x")
            with closing(ledger.connect()) as db:
                db.execute("update spend set units=?,status='billed' where id=?",(CAP-2*RESERVE,k))
            def reserve(i):
                try:
                    return ledger.reserve("b",str(i),1,"test")
                except NoFunds:
                    return None
            with cf.ThreadPoolExecutor(max_workers=3) as pool:
                grants=[x for x in pool.map(reserve,range(6)) if x]
            self.assertEqual(len(grants),2)
            self.assertEqual(ledger.status()["remaining_units"],0)
            usage=dict(prompt_tokens=1000,completion_tokens=100,total_tokens=1100,
                       prompt_tokens_details=dict(cached_tokens=200))
            self.assertEqual(amount(usage),9300)
            ledger.finish(grants[0],usage,"id")
            ledger.unknown(grants[1])
            self.assertEqual(ledger.status()["unknown"],1)
            self.assertEqual(ledger.status()["remaining_units"],RESERVE-9300)
            with self.assertRaises(RuntimeError):
                ledger.finish(grants[0],usage,"id")
