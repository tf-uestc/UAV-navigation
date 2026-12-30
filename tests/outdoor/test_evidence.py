"""Analytic, scene-independent fixtures for post-flight OGW and route witnesses."""
from copy import deepcopy
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
import zlib

import numpy as np

from tools.outdoor import evidence as c, flight_score as m, witness as w
if __package__:
    from .test_flight_score import BASE, ROS, STEP, WALL, canonical, fixture
else:
    from test_flight_score import BASE, ROS, STEP, WALL, canonical, fixture


SID = "12345678-1234-4123-8123-123456789abc"
EYE = np.eye(3).tolist()


def grid(stamp=BASE):
    meta = dict(kind="grid",session=SID,seq=1,dropped_grids=0,dropped_splines=0,
                fresh=True,previous_fresh=True,scan_ns=stamp,fusion_ros_ns=stamp+1,
                fusion_wall_ns=stamp+1000,resolution=.1,origin=[-8.,-8.,-4.],
                lo=[0,0,49],shape=[161,161,12],window_lo=[0,0,0],window_hi=[160,160,79],
                laser_xyz=[0.,0.,1.37],laser_xyzw=[0,0,0,1],inflation_m=.35,
                inflation_cells=4,ceiling_index=78,max_ray_m=7.5,point_count=8,
                cloud_crc32=0,embedded=False,base_scan_ns=0)
    return w.Grid(meta,np.ones(meta["shape"],dtype=np.uint8),None)


def put(g, point, value):
    g.voxels[tuple(np.asarray(g.index(point))-g.metadata["lo"])] = value


def bind(g):
    m0 = g.metadata
    m1 = dict(kind="spline",session=SID,seq=m0["seq"]+1,dropped_grids=0,dropped_splines=0,
              scan_ns=m0["scan_ns"], validation_ros_ns=m0["scan_ns"]+10_000_000,
              goal=1, trajectory=1, fresh=True, anchor_tolerance=.05, voxel_half=.05,
              sample_step_s=.01, inflation_m=.35,inflation_cells=4,body_half=[.235,.235,.055],
              body_xyz=[0.,0.,1.45],body_xyzw=[0.,0.,0.,1.])
    return w.Binding(m1,g)


def packet(meta, data=b""):
    raw = canonical(meta)+b"\n"+data
    z = zlib.compress(raw)
    return w.FRAME.pack(len(z),len(raw),zlib.crc32(raw))+z


def forest(root, forged=False, split="D", second=None):
    design, flight = root/"design",root/"flight"
    design.mkdir()
    flight.mkdir()
    route,trace,events,attempt,save = fixture(flight,kind="forest")
    route.update(mount_z=-.08,horizon=2.8,retarget_route=None,unknown=None,split=split)
    attempt["split"] = split
    pairs = [dict(point=[x,0.,10.],normal=[1.,0.],left=dict(center=[x,1.5]),
                  right=dict(center=[x,-1.5])) for x in (.7,3.3)]
    detail = dict(**route,patch="a"*64,geometry=dict(pairs=pairs))
    route["obstacle"] = dict(id=route["id"],sha256=m.digest(detail))
    proofs = {route["id"]:detail}
    roster = [route]
    if split == "H":
        for kind in sorted(m.KINDS):
            for _ in range(3 if kind == "forest" else 4):
                name = "test-"+str(len(roster))
                roster.append(dict(route,id=name,kind=kind,vertices=[[4.,len(roster),10.]]))
                proofs[name] = dict(id=name,kind=kind)
    attempt["manifest_sha"] = m.digest(roster)
    stats = dict(split=split,schema="cabinlake-routes-v1",manifest_sha=attempt["manifest_sha"],
                 witnesses_sha=m.digest(proofs),sources=[dict(patch=detail["patch"])],
                 prior_bounds=[[40,40,60,60]],exclusions=["b"*64],missing={})
    receipt = dict(geometry_replayed=True,raw_replayed=split=="H",routes=len(roster),split=split,
                   design_sha=m.digest(stats),manifest_sha=attempt["manifest_sha"],witnesses_sha=m.digest(proofs),
                   by_kind=dict(m.Counter(r["kind"] for r in roster)))
    replay = "verified-raw" if split == "H" else "compact-verification"
    for name,data in [("design",stats),("manifest",roster),("witnesses",proofs),(replay,receipt)]:
        (design/(name+".json")).write_bytes(canonical(data))
    (flight/"route.json").write_bytes(canonical(route))
    (flight/"manifest.json").write_bytes(canonical(roster))
    config = m.one(events,"map_config")
    config.update(use_sim_time=True,mount_z=-.08)
    config["settings"]["manager/planning_horizon"] = 2.8
    config["session"]["planner_session_id"] = SID
    m.one(events,"registered")["origin"] = [0.,0.,1.]
    events.append(dict(event="outdoor_map_session",session=config["session"],origin=[0.,0.,-.45],
                       mode="E2",mount_z=-.08,s=config["s"]-.02))
    for row in trace:
        stamp = row["sim_ns"]
        row.update(sim_begin_ns=stamp,sim_end_ns=stamp,wall_ns=row["ros_ns"],ros_ns=stamp,
                   repeated=False,slow_read=False,odom_ns=stamp)
    for event in events:
        if event.get("planner"):
            event["planner"] = SID
        if event["event"] == "raw_spline":
            index = (event["start_ns"]-ROS)//WALL
            event["start_ns"] = event["ros_ns"] = BASE+index*STEP
            event["xyz"] = [[trace[index]["ned"][1]+i*1.5,0.,1.45] for i in range(4)]
        elif "ros_ns" in event:
            i = (event["ros_ns"]-ROS)//WALL
            event["wall_ns"],event["ros_ns"] = event["ros_ns"],BASE+i*STEP
            if event["event"] == "rolling_reference":
                event.update(reference=[trace[i]["ned"][1],0.,10.],reference_velocity=[.5,0.,0.])
    obs = grid()
    for pair in pairs:
        for side in ("left","right"):
            put(obs,[*pair[side]["center"],1.45],9 if forged else 10)
    cells = obs.voxels.ravel()
    packed = (cells[::2] | (cells[1::2] << 4)).tobytes()
    packets = [w.MAGIC]
    # The first 18 scans model map warm-up before movement.
    for tick in range(-20,75):
        stamp = BASE+tick*STEP-10_000_000
        x = trace[max(0,tick)]["ned"][1]
        events.append(dict(event="lidar_sent",s=10.+tick*.125-.03,stamp_ns=stamp,sim_ns=stamp,
                           rotation=EYE,body=[x,0.,1.],n=8))
        cloud = np.ones((8,3),dtype="<f4").tobytes()
        meta = dict(grid(stamp).metadata,seq=len(packets),embedded=tick == -20,cloud_crc32=zlib.crc32(cloud),
                    laser_xyz=[x,0.,1.37])
        packets.append(packet(meta,packed+(cloud if tick == -20 else b"")))
        if tick in (5,35):
            binding = bind(grid(stamp))
            meta = dict(binding.metadata,seq=len(packets),trajectory=1 if tick==5 else 2,body_xyz=[x,0.,1.45])
            packets.append(packet(meta))
    packets.append(packet(dict(session=SID,kind="end",seq=len(packets),dropped_grids=0,dropped_splines=0,grids=95)))
    (flight/"witness").mkdir()
    (flight/"witness"/(SID+".ogw")).write_bytes(b"".join(packets))
    m.one(events,"lidar_summary").update(fused=95,published=95,points_fused=95*8)
    if second is not None:
        sid = "12345678-1234-4123-8123-123456789abd"
        new = dict(ready=True,gateway_session_id="gx",planner_session_id=sid)
        events.extend([dict(event="map_reset",local_origin=[0.,0.,-.45],s=19.),
                       dict(event="outdoor_map_session",session=new,origin=[0.,0.,-.45],
                            mode="E2",mount_z=-.08,s=19.1),
                       dict(config,session=new,s=19.2)])
        data = [w.MAGIC]
        for tick in range(75,93):
            stamp = BASE+tick*STEP
            events.append(dict(event="lidar_sent",s=10.+tick*.125,stamp_ns=stamp,sim_ns=stamp,
                               rotation=EYE,body=[4.,0.,1.],n=8))
            embedded = tick == 75 and second
            meta = dict(grid(stamp).metadata,session=sid,seq=len(data),embedded=embedded,
                        cloud_crc32=zlib.crc32(cloud),laser_xyz=[4.,0.,1.37])
            data.append(packet(meta,packed+(cloud if embedded else b"")))
        data.append(packet(dict(session=sid,kind="end",seq=len(data),dropped_grids=0,dropped_splines=0,grids=18)))
        (flight/"witness"/(sid+".ogw")).write_bytes(b"".join(data))
        m.one(events,"lidar_summary").update(maps=2,fused=113,published=113,points_fused=113*8)
    save()
    return design,flight,route


class EndToEnd(unittest.TestCase):
    def test_bound_replay_uses_every_log_and_two_true_gates(self):
        with TemporaryDirectory() as tmp:
            design,flight,route = forest(Path(tmp))
            report = c.evaluate(design,flight)
            self.assertTrue(report["obstacle_verified"],report["errors"])
            self.assertEqual(report["replayed_splines"],2)
            self.assertEqual(len(report["crossings"]),2)
            self.assertFalse(c.bound_receipt(flight,route,"E2",report))
            c.archive(flight,report,design/"compact-verification.json")
            self.assertTrue(c.bound_receipt(flight,route,"E2",report))
            self.assertFalse(c.bound_receipt(flight,route,"E0",report))
            self.assertFalse(c.bound_receipt(flight,route,"E2",{"obstacle_verified":True}))
            copy = deepcopy(report)
            copy["static"]["witness"]["geometry"]["pairs"].reverse()
            copy.pop("receipt_sha")
            copy["receipt_sha"] = m.digest(copy)
            self.assertFalse(c.bound_receipt(flight,route,"E2",copy))
            with (flight/"events.jsonl").open("ab") as f:
                f.write(b" ")
            self.assertFalse(c.bound_receipt(flight,route,"E2",report))

    def test_full_receipt_recomputed_after_mutation_even_when_rehashed(self):
        def mutate(obj, path, value):
            for field in path[:-1]:
                obj = obj[field]
            obj[path[-1]] = value
        for split in ("D","H"):
            with TemporaryDirectory() as tmp:
                design,flight,route = forest(Path(tmp),split=split)
                report = c.evaluate(design,flight)
                self.assertTrue(report["scene_verified"],report["errors"])
                c.archive(flight,report,c.verification_file(design,None))
                stored = c.load(flight/"evidence.json")
                self.assertTrue(c.bound_receipt(flight,route,"E2",stored))
                self.assertEqual(c.file_sha(flight/c.STATIC_FILE),stored["static"]["verification_sha"])
                for path,value in [
                    (("crossings",0,"occupied"),[True]),
                    (("crossings",0,"passage_binding","distance_m"),1000.),
                    (("crossings",0,"position"),[1.,2.,3.]),
                    (("sessions",0,"grids"),1),
                    (("references","n"),0),
                    (("static","verification_sha"),"f"*64),
                    (("static","verification","design_sha"),"f"*64),
                    (("emergency",),[[SID,1,7]]),
                    (("extra",),True)]:
                    with self.subTest(split=split,path=path):
                        copy = deepcopy(stored)
                        mutate(copy,path,value)
                        copy["static"]["verification_sha"] = (
                            value if path[-1] == "verification_sha" else m.digest(copy["static"]["verification"]))
                        copy.pop("receipt_sha")
                        copy["receipt_sha"] = m.digest(copy)
                        self.assertFalse(c.bound_receipt(flight,route,"E2",copy))
                (flight/c.STATIC_FILE).write_bytes(b"{}")
                self.assertFalse(c.bound_receipt(flight,route,"E2",stored))

    def test_every_session_requires_first_cloud(self):
        for second in (True,False):
            with TemporaryDirectory() as tmp:
                design,flight,_ = forest(Path(tmp),second=second)
                result = c.evaluate(design,flight)
                if second:
                    self.assertTrue(result["scene_verified"],result["errors"])
                    self.assertEqual([s["embedded"] for s in result["sessions"]],[1,1])
                else:
                    self.assertFalse(result["scene_verified"])
                    self.assertIn("first-grid cloud",str(result["errors"]))

    def test_inflation_without_true_occupancy_is_insufficient(self):
        with TemporaryDirectory() as tmp:
            design,flight,_ = forest(Path(tmp),forged=True)
            result = c.evaluate(design,flight)
            self.assertFalse(result["obstacle_verified"])
            self.assertIn("no bound physical observation",str(result["errors"]))
            c.archive(flight,result,design/"compact-verification.json")
            before = (flight/"evidence.json").read_bytes()
            with self.assertRaises(FileExistsError):
                c.archive(flight,dict(result,scene_verified=True),design/"compact-verification.json")
            self.assertEqual((flight/"evidence.json").read_bytes(),before)

    def test_corrupt_reference_and_truncated_footer_fail(self):
        with TemporaryDirectory() as tmp:
            design,flight,_ = forest(Path(tmp))
            f = flight/"witness"/(SID+".ogw")
            raw = f.read_bytes()
            f.write_bytes(raw[:-1])
            result = c.evaluate(design,flight)
            self.assertIn("incomplete OGW", str(result["errors"]))
            self.assertFalse(result["scene_verified"])
            f.write_bytes(raw)
            (design/"witnesses.json").write_bytes(b"{}")
            result = c.evaluate(design,flight)
            self.assertIn("static receipt changed",str(result["errors"]))
            self.assertFalse(result["scene_verified"])


class Checks(unittest.TestCase):
    def test_nonuniform_cubic_samples_match_original_pva(self):
        random = np.random.default_rng(30)
        knots = np.r_[np.full(4,-.05),np.sort(random.random(9)),np.full(4,2.22)]
        raw = dict(xyz=random.normal(size=(13,3)).tolist(),degree=3,knots=knots.tolist(),start_ns=BASE)
        positions = c.sample_curve(raw,.04)
        for k,x in enumerate(positions):
            when = BASE+min(k*40_000_000,2_270_000_000)
            np.testing.assert_allclose(x,m._pva(raw,when)[0],atol=1.e-10)

    def test_rotated_or_changed_origin_and_false_exemptions(self):
        pose = dict(origin=[0.,0.,1.],translation=[0.,0.,9.],transform=EYE,s=0.)
        ready = dict(ready=True,planner_session_id=SID,gateway_session_id="gw")
        state = dict(session=ready,origin=[0.,0.,-.45],mount_z=.39,mode="E2",s=2.)
        rows = [dict(event="registered",**pose),dict(event="map_reset",s=1.,local_origin=[0.,0.,-.45]),
                dict(event="outdoor_map_session",**state),
                dict(event="map_config",s=3.,mount_z=.39,use_sim_time=True,session=ready)]
        route = dict(mount_z=.39,start_enu=[0.,0.,10.])
        frame = c.sessions(rows,route,"E2")[SID]
        rows[0]["transform"] = [[0,-1,0],[1,0,0],[0,0,1]]
        with self.assertRaisesRegex(ValueError,"registration"):
            c.sessions(rows,route,"E2")
        rows[0]["transform"] = EYE
        rows[1]["local_origin"][2] += .01
        with self.assertRaisesRegex(ValueError,"frame"):
            c.sessions(rows,route,"E2")
        g = grid()
        b = bind(g)
        raw = dict(planner=SID,goal=1,trajectory=1,gateway="gw",mode="E2",degree=3,
                   xyz=[[x,0.,1.45] for x in (0.,.33,.66,1.)],knots=[0.]*4+[2.]*4,
                   start_ns=BASE+10_000_000,ros_ns=BASE+25_000_000)
        trace = SimpleNamespace(begin=BASE,end=BASE+2*c.NS,t=[0.,2.],local=np.array([[0,0,1],[1,0,1]]))
        put(g,[0.,0.,1.45],0)
        _,dist = c.replay_curve(b,raw,frame,trace)
        self.assertGreater(dist["unknown_at_anchor"],0)
        put(g,[.7,0.,1.45],0)
        with self.assertRaisesRegex(ValueError,"unsafe"):
            c.replay_curve(b,raw,frame,trace)
        b.metadata["body_half"] = [5.,5.,5.]
        with self.assertRaisesRegex(ValueError,"binding"):
            c.replay_curve(b,raw,frame,trace)
        b = bind(g)
        b.metadata["fresh"] = False
        with self.assertRaisesRegex(ValueError,"stale"):
            c.replay_curve(b,raw,frame,trace)

    def test_visually_occluded_strip_requires_actual_zero_to_one_and_validity(self):
        points = [[x,0.,1.45] for x in (2.,2.2,2.4)]
        g = grid()
        report = {}
        capture = c.Reveal(points, BASE+5*STEP, report)
        with self.assertRaisesRegex(ValueError,"initially"):
            capture.start(bind(g), np.zeros(3))
        for p in points:
            put(g,p,8)
        capture.start(bind(g), np.zeros(3))
        with self.assertRaisesRegex(ValueError,"not proven"):
            capture.passage(bind(g))
        clear = grid(BASE+STEP)
        capture.update(clear)
        self.assertEqual(len(report["transitions"]),3)
        capture.passage(bind(clear))
        lost = grid(BASE+2*STEP)
        put(lost,points[0],9)
        put(lost,points[1],0)
        capture.update(lost)
        self.assertEqual(len(report["losses"]),2)
        with self.assertRaisesRegex(ValueError,"continuously"):
            capture.finish()
        recovered = grid(BASE+3*STEP)
        capture.update(recovered)
        capture.finish()
        self.assertTrue(report["observed_before_execution"])
        self.assertEqual(len(report["transitions"]),4)
        later = grid(BASE+4*STEP)
        later.metadata["session"] = "wrong"
        with self.assertRaisesRegex(ValueError,"session"):
            capture.update(later)

    def test_forward_true_detour_and_unknown_crossing(self):
        x = np.linspace(0.,9.,181)
        times = np.arange(len(x),dtype=np.int64)*STEP+BASE
        north = np.minimum(np.minimum(x,9.-x),1.)
        pos = np.c_[x,north,np.full_like(x,1.6)]
        trace = SimpleNamespace(pos=pos,sim=times,first=0,last=len(x)-1,begin=int(times[0]),end=int(times[-1]))
        cmd = [dict(ros_ns=int(t),holding=False,goal=1,trajectory=1) for t in times]
        target = [4.5,0.,1.6]
        route = dict(kind="detour")
        detail = dict(geometry=dict(normal=[1.,0.],blocker=dict(point=target)))
        check, = c.passages(route,detail,trace,cmd)
        self.assertAlmostEqual(check["lateral_m"],1.)
        self.assertEqual(check["bracket_ns"][-1],times[90])
        trace.pos[:,1] = 0.
        with self.assertRaisesRegex(ValueError,"bypass"):
            c.passages(route,detail,trace,cmd)
        route.update(kind="unknown",vertices=[[2.,0.,1.6],[9.,0.,1.6]])
        detail["geometry"].update(strip=[[4.3,0.,1.6],target,[4.7,0.,1.6]],blockers=[dict(point=target)]*3)
        check, = c.passages(route,detail,trace,cmd)
        self.assertEqual(check["sim_ns"],times[90])
        cmd[90]["holding"] = True
        with self.assertRaisesRegex(ValueError,"command"):
            c.passages(route,detail,trace,cmd)
        trace.pos = trace.pos[::-1]
        with self.assertRaisesRegex(ValueError,"passage"):
            c.passages(route,detail,trace,cmd)


if __name__ == "__main__":
    unittest.main()
