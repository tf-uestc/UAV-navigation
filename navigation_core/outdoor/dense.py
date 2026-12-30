"""F4: complete missing F3 surfaces from stereo disparity and projected returns.

This is a static-rig range estimator. Only tightly rectified actual views qualify.
Keep explicit provenance for a return, a triangulation and an abstention.
"""
import cv2
import numpy as np
from .contracts import Estimate
from ._ranging_geometry import box_pixels, reject
from . import surface
from . import parallax as stereo


def _direction(left, right, flip=False):
    """Disparity in pixels, always positive for an observed correspondence."""
    if flip:
        left, right = left[:, ::-1], right[:, ::-1]
    levels = 144
    # SGBM suppresses the first 'levels' columns. Add a search margin and
    # explicitly reject rays that would intersect it after correspondence.
    a,b = (cv2.copyMakeBorder(x,0,0,levels,0,cv2.BORDER_CONSTANT,value=0)
           for x in (left,right))
    model = cv2.StereoSGBM_create(minDisparity=0,numDisparities=levels,blockSize=5,
                P1=8*25,P2=32*25,disp12MaxDiff=1,preFilterCap=31,uniquenessRatio=8,
                speckleWindowSize=20,speckleRange=2,mode=cv2.STEREO_SGBM_MODE_SGBM_3WAY)
    d = model.compute(a,b)[:,levels:].astype(np.float32)/16.
    d[(d<1.5)|(d>levels-2)|(np.arange(d.shape[1])[None,:]-d<2)] = np.nan
    return d[:,::-1] if flip else d


def _field(cam, image, side, delta):
    """Test the cost minimum against an independent reverse image match."""
    flip=delta<0.
    d=_direction(image,side,flip)
    reverse=_direction(side,image,not flip)
    v,u=np.indices(d.shape)
    corresponding=u-np.sign(delta)*np.nan_to_num(d,nan=0.)
    uu=np.clip(np.rint(corresponding).astype(int),0,cam.width-1)
    back=reverse[v,uu]
    # Check photometric support too. Census-based uniqueness alone can
    # produce a smooth disparity field in untextured and occluded surfaces.
    sample=cv2.remap(side,corresponding.astype(np.float32),v.astype(np.float32),cv2.INTER_LINEAR)
    photo=cv2.blur(cv2.absdiff(image,sample),(5,5))
    ok=np.isfinite(d)&(np.abs(d-back)<=1.1)&(photo<33)
    return np.where(ok,d/(cam.K[0,0]*abs(delta)),np.nan)


def _depths(cam,bgr,others):
    layout=stereo._layout(cam,others)
    center=stereo._gray(cam,bgr)
    inv=[]
    for sign in (-1,1):
        other,image=layout[sign]
        shift=cam.optical_to_enu.T@(other.origin-cam.origin)
        stereo._require(
            np.linalg.norm(shift[1:])<=.001 and .05<=abs(shift[0])<=1.5 and
            np.allclose(cam.K,other.K,rtol=0.,atol=1.e-4) and
            np.linalg.norm(cam.optical_to_enu-other.optical_to_enu)<.0006 and
            other.stamp_ns>cam.stamp_ns,"unrectified_rig")
        inv.append(_field(cam,center,image,shift[0]))
    left,right=inv
    l,r=np.isfinite(left),np.isfinite(right)
    same=l&r&(np.abs(left-right)<=.0045+.025*(left+right))
    one=l^r
    # Keep one-sided occlusion evidence distinct from two-sided matches.
    inverse=np.where(same,.5*(left+right),np.where(one,np.where(l,left,right),np.nan))
    textured=(cv2.dilate(center,np.ones((5,5),np.uint8))-
              cv2.erode(center,np.ones((5,5),np.uint8)))>10
    return 1./inverse,same,textured


def _region(view,depth,both,texture):
    cam=view.camera
    center,half=box_pixels(view)
    v,u=np.indices(depth.shape)
    xx,yy=(u-center[0])/half[0],(v-center[1])/half[1]
    rad=np.maximum(abs(xx),abs(yy))
    inside=(rad<.92)
    keep=inside&np.isfinite(depth)
    if np.count_nonzero(keep)<12:
        return None
    w=np.exp(-2.2*(xx**2+yy**2))*(.23+.77*both)*(.25+.75*texture)
    # Estimate the central robust mode while retaining a spatial coverage
    # test, so isolated matches cannot substitute for an entire surface.
    z=surface._quantile(depth[keep],w[keep],.47)
    radius=.09+.075*z
    cluster=keep&(np.abs(depth-z)<radius)
    strength=w[cluster].sum()/w[keep].sum()
    core=(rad<.53)
    if (strength<.48 or np.count_nonzero(cluster&core)<max(5,.15*core.sum()) or
            np.count_nonzero(cluster&texture)<5):
        return None
    uv=np.stack([u[cluster],v[cluster]],axis=1)
    z_m=depth[cluster]
    xy=(uv-center)/half
    if min(np.ptp(xy,axis=0))<.31:
        return None
    rel=(uv-cam.K[:2,2])/cam.K.diagonal()[:2]
    slant=z_m*np.sqrt(1.+np.sum(rel**2,axis=1))
    med=surface._quantile(slant,w[cluster],.5)
    # One-sided rays can identify a cluster for further laser verification,
    # but an RGB-only point must lie on a locally supported two-sided patch.
    joint=both&cluster&texture
    count=cv2.boxFilter(joint.astype(np.uint8),cv2.CV_16U,(3,3),
                        normalize=False,borderType=cv2.BORDER_CONSTANT)
    candidates=(joint&(count>=5))[cluster]
    bilateral=np.count_nonzero(candidates)
    xyz=None
    if (bilateral>=max(5,.15*np.count_nonzero(cluster&texture)) and
            np.count_nonzero(candidates & (np.max(abs(xy),axis=1)<.55))>=3):
        bilateral_med=surface._quantile(slant[candidates],w[cluster][candidates],.5)
        if abs(bilateral_med-med)<=.06+.045*med:
            hit=np.argmin(np.where(candidates,np.linalg.norm(xy,axis=1)+
                                   6.*np.abs(slant-bilateral_med)/bilateral_med,np.inf))
            xyz=cam.origin+cam.rays(uv[hit])*slant[hit]
    return xyz,med,bilateral,int(cluster.sum()),strength



def _confirmed(view,points,depth,region):
    if points is None:
        return None
    # Do not pool physically distant returns with a similar box-wide median.
    # Require local ray agreement and a distinct cluster in the image.
    _,target,_,_,_=region
    u,v=np.floor(points.uv).astype(int).T
    z=depth[v,u]
    slant=np.linalg.norm(points.xyz-view.camera.origin,axis=1)
    ok=(np.isfinite(z)&(np.abs(z-points.z)<.12+.055*z)&
        (abs(slant-target)<.15+.05*target)&(np.max(abs(points.xy),axis=1)<.85))
    if np.count_nonzero(ok)<3:
        return None
    candidate=points.take(ok)
    newest=candidate.age==view.camera.stamp_ns-view.scans[-1].stamp_ns
    if candidate.pixels()<3 or not np.any(newest):
        return None
    distance=slant[ok]
    pick=np.argmin(np.where(newest,np.linalg.norm(candidate.xy,axis=1)+
                           4.*abs(distance-np.median(distance))/target,np.inf))
    return Estimate(tuple(map(float,candidate.xyz[pick])),None,"lidar",.55,
                    candidate.pixels(),"dense_verified_lidar")


def complete(view,bgr,others,base):
    if base.surface_enu is not None:
        return base
    try:
        depth,mask,texture=_depths(view.camera,bgr,others)
    except stereo._Abstain as exc:
        return reject(str(exc),source="rgb_sgbm")
    except (cv2.error,np.linalg.LinAlgError):
        return reject("dense_matching_error",source="rgb_sgbm")
    region=_region(view,depth,mask,texture)
    if region is None:
        return reject("no_consistent_dense_patch",source="rgb_sgbm")
    points=surface._measured(view)
    value=_confirmed(view,points,depth,region)
    if value is None:
        xyz,_,both,count,strength=region
        if xyz is None or both<max(5,.035*count):
            return reject("weak_bilateral_support",both,source="rgb_sgbm")
        value=Estimate(tuple(map(float,xyz)),None,"rgb_sgbm",min(.65,.3+.35*float(strength)),
                       int(both),"dense_bilateral")
    return surface._check_nearer(view,points,value)


def estimate(view,bgr,others):
    return complete(view,bgr,others,surface.estimate(view,bgr,others))
