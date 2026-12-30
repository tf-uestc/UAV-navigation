import unittest
import numpy as np

from navigation_core.outdoor import proposals as q, relook
from navigation_core.outdoor.contracts import CameraModel, Cloud


K = np.array([[256.,0.,255.5],[0.,256.,255.5],[0.,0.,1.]])
CAM = CameraModel(900_000_001,512,512,K,np.array([8.,3.,10.]),np.diag([1.,-1.,-1.]),"optical")


def site(slope=0., background=False, shift=0, reversed_rows=False, multiplicity=1):
    y,x = np.mgrid[2:512:4,2:512:4]
    a = (x-256.)/256.
    b = (y-256.)/256.
    t = 10./(1.+slope*a)
    surface = np.stack((a*t,-b*t,-t),axis=-1)+CAM.origin
    inside = (abs(x-112-shift) < 30) & (abs(y-232) < 23)
    if not background:
        local = np.stack((a*7,-b*7,-np.ones_like(a)*7),axis=-1)
        surface = np.concatenate((surface.reshape(-1,3),CAM.origin+local[inside]))
    rec = surface.reshape(-1,3)
    if multiplicity != 1:
        rec = np.r_[rec,np.repeat(rec[-5:],multiplicity,axis=0)]
    return Cloud(900_000_000, rec[::-1] if reversed_rows else rec, CAM.origin)


def vote(n, window, box, cut=False):
    return dict(name=window.name, window=window, ledger_id=n, digest="record"+str(n), cut=cut,
                box=box,status="ok" if box else "not_found")


class TestRayRegions(unittest.TestCase):
    def test_center_independence_order_density(self):
        g = q.propose(CAM,[site()])
        self.assertEqual(len(g["groups"]),1)
        self.assertEqual(g,q.propose(CAM,[site(reversed_rows=True,multiplicity=20)]))
        r = q.propose(CAM,[site(shift=288)])
        self.assertEqual(r["groups"][0]["quality"],g["groups"][0]["quality"])
        self.assertEqual(r["groups"][0]["box"][0]-g["groups"][0]["box"][0],288.)

    def test_slope_not_foreground(self):
        for s in [-.21,-.08,0.,.17]:
            self.assertEqual(q.propose(CAM,[site(s,True)])["reason"],"no_region")
            self.assertEqual(q.propose(CAM,[site(s)])["reason"],"regions")

    def test_freshness_and_density(self):
        self.assertEqual(q.propose(CAM,[])["reason"],"no_scan")
        for stamp in (1, CAM.stamp_ns+1):
            self.assertEqual(q.propose(CAM,[Cloud(stamp,site().points_enu,CAM.origin)])["reason"],
                             "clock_mismatch")
        scan = Cloud(CAM.stamp_ns,np.repeat([[8.,3.,4.]],600,axis=0),CAM.origin)
        self.assertEqual(q.propose(CAM,[scan])["reason"],"no_ground")
        self.assertEqual(q.propose(CAM,[scan,scan])["reason"],"clock_mismatch")

    def test_real_ray_first(self):
        a = q._returns(CAM,[site()])[0]
        self.assertEqual(len(a[0]),128*128)
        self.assertEqual(float(a[2].min()),7.)
        self.assertEqual(float(a[2].max()),10.)

    def test_one_side_is_not_two_sides(self):
        cloud = site()
        uv,z = CAM.project(cloud.points_enu)
        a,b = (uv+.5).T
        obj = (z == 7) & (a>=94) & (a<=118) & (b>=220) & (b<=246)
        floor = (a<82)|(a>132)|(b<205)|(b>260)
        for mask in [((a==122)&(b==230)), ((a==122)&(b>=222)&(b<=246))]:
            pts = cloud.points_enu[obj | ((z==10) & (floor | mask))]
            self.assertEqual(q.propose(CAM,[Cloud(900_000_000,pts,CAM.origin)])["reason"],"no_region")

    def test_inner_holes_are_not_a_boundary(self):
        image = np.array([[3.,2.],[5.,5.],[4.,7.],[11.,2.],[11.,5.],[11.,7.]])
        lo,hi = np.zeros(2),np.ones(2)*10.
        inside = np.arange(6)
        ok = np.ones(6,bool)
        self.assertEqual(q._boundary(image,lo,hi,inside,inside,ok),(3,3,1))
        self.assertEqual(q._boundary(image,lo,hi,inside,np.array([0,1,2,3,3,3]),ok),(3,1,1))

    def test_registration_mirror(self):
        for i,window in enumerate(q.windows(q.propose(CAM,[site()])["groups"])):
            b, cut = window.project([100,200,450,800])
            self.assertFalse(cut)
            x,y,r,_ = window.rect
            self.assertAlmostEqual(b[0], (x+(r-x)*(.55 if i else .10))*1000./512)
            self.assertAlmostEqual(b[3], (y+(r-x)*.8)*1000./512)


class TestVoting(unittest.TestCase):
    def setUp(self):
        self.g = [dict(box=[100,100,126,126],windows=[[60,60,160,160],[25,25,205,205]])]
        self.box = [195.,196.,248.,247.]
        self.other = [710,700,760,754]
        self.base = dict(box=None,selected=None,status="no_consensus")
        self.pair = [vote(7+i,w,self.box) for i,w in enumerate(q.windows(self.g))]
        self.old = [vote(1+i,w,self.box if i==2 else None) for i,w in enumerate(relook.ORIGINAL)]

    def test_requires_original_and_intact_pair(self):
        new = q.decide(self.base,self.old,self.pair,self.g)
        self.assertEqual(new["change"],"from_empty")
        self.assertIn(new["selected"],[v["name"] for v in self.pair])
        for alt in ([], self.pair[:1], self.pair[:1]+[dict(self.pair[1],cut=True)],
                    self.pair[:1]+[dict(self.pair[1],box=self.other)]):
            self.assertIsNone(q.decide(self.base,self.old,alt,self.g)["box"])
        self.assertIsNone(q.decide(self.base,[],self.pair,self.g)["box"])

    def test_duplicate_and_ambiguity(self):
        self.assertEqual(q.decide(self.base,self.old,[self.pair[0]]*2,self.g)["change"],"duplicate_request")
        with self.assertRaises(ValueError):
            q.decide(self.base,self.old,[self.pair[0],dict(self.pair[1],ledger_id=7)],self.g)
        self.old[0].update(box=self.other)
        self.old[1].update(box=self.other)
        first = dict(box=self.other,selected="scale2.json",status="ok")
        self.assertEqual(q.decide(first,self.old,self.pair,self.g)["change"],"other_instance")
        self.old[3].update(box=self.other)
        self.assertEqual(q.decide(first,self.old,self.pair,self.g)["change"],"strong_q2")

    def test_alignment(self):
        altered = [dict(self.g[0],box=[64,80,79,95])]
        self.assertIsNone(q.decide(self.base,self.old,self.pair,altered)["box"])

    def test_other_dual_detection_without_original_still_blocks(self):
        groups = self.g+[dict(box=[355,355,388,388], windows=[[317,317,413,413],[288,288,448,448]])]
        pair = self.pair+[vote(9+i,w,self.other) for i,w in enumerate(list(q.windows(groups))[2:])]
        self.assertEqual(q.decide(self.base,self.old,pair,groups)["change"],"distinct_proposals")
