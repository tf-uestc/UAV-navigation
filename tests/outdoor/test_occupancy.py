import unittest
from dataclasses import replace
import numpy as np

from navigation_core.outdoor.contracts import CameraModel, Cloud, TargetView
from navigation_core.outdoor import occupancy


def field(z, n=43, center=(0.,0.,0.), lever=(0.,0.,0.), tilt=0., box=(275.,275.,725.,725.),
          ring=True, step=1., shift=(0.,0.)):
    K = np.array([[260.,0.,256.],[0.,260.,256.],[0.,0.,1.]])
    origin = np.array(center)
    R = np.array([[np.cos(tilt), 0., -np.sin(tilt)],[0.,1.,0.],[np.sin(tilt),0.,np.cos(tilt)]])
    cam = CameraModel(3_000_000_000, 512,512,K,origin,R,"probe")
    x,y=np.meshgrid((np.arange(n)-(n-1)/2.)*3./n, (np.arange(n)-(n-1)/2.)*3./n*step)
    x=x.ravel()+shift[0]
    y=y.ravel()+shift[1]
    u,v=np.indices((n,n)).reshape(2,-1)
    dist = np.broadcast_to(z(x,y,u,v),x.shape)
    valid = (dist>0.) & (np.maximum(abs(x),abs(y)) < (1.6 if ring else 1.))
    uv = np.column_stack((x[valid],y[valid]))*115.2+256.
    p = np.column_stack(((uv-256.)/260.,np.ones(len(uv))))*dist[valid,None]
    scan = Cloud(cam.stamp_ns-45_000_000, origin+p@R.T,origin+R@np.array(lever))
    return TargetView(cam,box,(scan,))


def sheet(z=4., r=.9):
    return lambda x,y,i,j:np.where(np.maximum(abs(x),abs(y))<=r,z,z+3.)


class TestCoverage(unittest.TestCase):
    def good(self, v):
        evidence={}
        e=occupancy.estimate(v,evidence=evidence)
        self.assertIsNotNone(e.surface_enu,str(evidence)[:340])
        self.assertEqual(e.support,len(evidence['rows']))
        self.assertEqual(e.support,len(set(evidence['rows'])))
        self.assertIn(evidence['selected'],evidence['rows'])
        self.assertEqual(tuple(v.scans[-1].points_enu[evidence['selected']]),e.surface_enu)
        return e

    def bad(self, v):
        e=occupancy.estimate(v)
        self.assertIsNone(e.surface_enu, e)
        self.assertTrue(e.reason.startswith("coverage:"))

    def test_plane_visible_and_native_invariance(self):
        for d in (.6,1.6,5.,12.,20.):
            for n in (24,38,49):
                v=field(sheet(d),n=n)
                result=self.good(v)
                self.assertEqual(occupancy.estimate(replace(v,depth_m=np.full((512,512),.3))),result)
                self.assertEqual(occupancy.estimate(replace(v,depth_m=np.full((512,512),61.))),result)
                self.assertEqual(occupancy.estimate(replace(v,depth_m=np.full((512,512),np.nan))),result)
        # A 3 m collar contrast at 33 m fails the 10% + .08 m rule.
        self.bad(field(sheet(33.),n=24))
        self.good(field(lambda x,y,i,j:np.where(np.maximum(abs(x),abs(y))<=.9,33.,38.),n=24))

    def test_translation_angle_offset_and_mirrors(self):
        for sign in (1,-1):
            for tilt in (0.,.6,-1.5):
                a=field(lambda x,y,i,j:np.where(x*x+y*y<=.86,5.+.20*x*sign,13.),
                        n=42,center=(5.,-2.,9.),lever=(.065*sign,-.03,.01),tilt=tilt)
                self.good(a)

    def test_multiplicity_order_age(self):
        v=field(sheet(), n=27)
        c=v.scans[-1]
        points=np.vstack([np.repeat(c.points_enu,2,axis=0),c.points_enu*1.5])[::-1]
        self.assertEqual(self.good(v),self.good(replace(v,scans=(replace(c,points_enu=points),))))
        self.good(replace(v,scans=(replace(c,stamp_ns=v.camera.stamp_ns-200_000_000),)))
        self.bad(replace(v,scans=(replace(c,stamp_ns=v.camera.stamp_ns-200_000_001),)))
        self.bad(replace(v,scans=()))
        self.bad(replace(v,scans=(c,replace(c,stamp_ns=c.stamp_ns+1,points_enu=np.empty((0,3))),)))
        with self.assertRaises(ValueError):
            replace(v,scans=(replace(c,stamp_ns=v.camera.stamp_ns+1),))

    def test_empty_collar_or_static_wall(self):
        self.bad(field(sheet(),ring=False))
        for a in (0., .03, .12, -.25, .35):
            self.bad(field(lambda x,y,i,j:6./(1.+a*y)))
            self.bad(field(lambda x,y,i,j:6./(1.+a*x)))

    def test_diagonal_seam_all_angles(self):
        for yaw in range(0,180,5):
            t=np.radians(yaw)
            def islands(x,y,i,j):
                area = np.maximum(abs(x),abs(y))<=.97
                signed=x*np.cos(t)+y*np.sin(t)
                return np.where(area,np.where(abs(signed)>.12,4.,0.),11.)
            self.bad(field(islands,n=46))

    def test_close_sheets_full_angle_grid(self):
        v=field(sheet(),n=11)
        for a,b in ((20.,20.5),(2.5,2.62)):
            for step in (4.,6.,7.):
                radius=int(177/step)
                u,w=np.meshgrid(*[np.arange(-radius,radius+1)]*2)
                rng=np.random.default_rng(395)
                x=(u+rng.normal(0,.22,u.shape))*step
                y=(w+rng.normal(0,.22,u.shape))*step
                for band in (u,w,u+w,u//2+w//2):
                    for div in (2,3,4):
                        for phase in range(div):
                            z=np.where(np.maximum(abs(x),abs(y))<=105.,
                                       np.where((band+phase)%div==0,b,a),30.)
                            xyz=np.stack((x/260*z,y/260*z,z),-1).reshape(-1,3)
                            self.bad(replace(v,scans=(replace(v.scans[0],points_enu=xyz),)))

    def test_uneven_physical_beams(self):
        v=field(sheet(),n=11)
        for n in (16.,18.,20.):
            for div in (2,3,4):
                for seed in (5,31,395,722):
                    rng=np.random.default_rng(seed)
                    u,w=np.meshgrid(*[np.arange(-11,12)]*2)
                    x=(u+rng.normal(0,.22,u.shape))*n
                    y=(w+rng.normal(0,.22,u.shape))*n
                    z=np.where((np.maximum(abs(x),abs(y))<=105)&(w%div!=0),2.5,10.)
                    xyz=np.stack((x/260*z,y/260*z,z),-1).reshape(-1,3)
                    self.bad(replace(v,scans=(replace(v.scans[0],points_enu=xyz),)))

    def test_actual_origin_vs_projected_bypass(self):
        # A longer ray can project into a near surface while passing
        # entirely to one side from the offset laser's optical center.
        v=field(sheet(1.5),n=27,lever=(.50,0.,0.))
        xy=np.array([[.29,.04],[.31,.04],[.29,-.04],[.31,-.04]])
        points=np.column_stack((xy*9.,np.full(4,9.)))
        raw=v.scans[0].points_enu
        uv,z=v.camera.project(raw)
        base=raw[z<2.]
        cloud=replace(v.scans[0],points_enu=np.vstack([base,points]))
        obs=replace(v,scans=(cloud,))
        proof={}
        occupancy._check_beams(obs,np.arange(len(base)+4),np.arange(len(base)),proof)
        self.assertEqual(proof["pierced"],0)
        coplanar=replace(obs,scans=(replace(cloud,origin=np.zeros(3)),))
        with self.assertRaises(occupancy._Reject):
            occupancy._check_beams(coplanar,np.arange(len(base)+4),np.arange(len(base)),{})

    def test_split_hidden_and_too_narrow(self):
        for d in (.14,.3,.5):
            self.bad(field(lambda x,y,i,j:np.where((abs(x)>d)&(abs(x)<.96)&(abs(y)<.9),4.,13.)))
            self.bad(field(lambda x,y,i,j:np.where(x*x+y*y<d*d,10.,sheet()(x,y,i,j))))
        self.bad(field(lambda x,y,i,j:np.where((abs(x)<.07)&(abs(y)<.90),4.,15.)))
        self.bad(field(lambda x,y,i,j:np.where(x*x+y*y<=.22**2,1.1,sheet()(x,y,i,j))))
        # Foreground blocks one beam. Other rays can still pass alongside.
        self.bad(field(lambda x,y,i,j:np.where((x>-.29)&(x<.09)&(y>-.25)&(y<.08),
                                               2.,sheet()(x,y,i,j)),lever=(.12,0.,.09)))

    def test_physical_disagreement_even_within_tentative_layer(self):
        for separation in (1.1, 2.,10.):
            for div in (2,3,4):
                for k in range(2):
                    for step in (1.,.65):
                        def mixed(x,y,i,j):
                            phase = i+j if k else i
                            return np.where(np.maximum(abs(x),abs(y))<.9,
                                            np.where(phase%div==0,10.+separation,10.),20.)
                        self.bad(field(mixed,n=57,step=step))
