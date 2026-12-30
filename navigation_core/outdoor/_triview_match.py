"""Calibrated, rectified three-exposure matching for the offline F15 experiment."""
from dataclasses import dataclass

import cv2
import numpy as np

from . import visibility
from ._ranging_geometry import box_pixels


class NoEvidence(Exception):
    pass


def require(ok, reason):
    if not ok:
        raise NoEvidence(reason)


@dataclass(frozen=True)
class Peak:
    x: np.ndarray
    score: np.ndarray
    rival: np.ndarray
    ok: np.ndarray


def _sum(p, width):
    cols = p.sum(axis=1, dtype=np.float64)
    r = width//2
    return cv2.boxFilter(cols, -1, (width, 1), normalize=False)[:, r:-r]


def _line(a, b, x, y, direction, r):
    """Search the *complete* positive half epipolar line, including fractional peaks.

    A centre between consecutive columns interpolates their centred vectors.
    Its ZNCC is (c+dt)/sqrt(A+Bt+Ct²). Test the stationary maximum, both
    endpoints and the clipped ends of the exclusion zone for the runner-up.
    Neither an SGBM seed nor a nominal distance limits the search.
    """
    width, size = b.shape[1], 2*r+1
    left = np.arange(r, width-r-1, dtype=float)[None, :]
    out = np.zeros(len(x))
    strength = np.full(len(x), -1.)
    second = strength.copy()
    ok = np.zeros(len(x), bool)
    axis = np.arange(-r, r+1)
    for k in range(0, len(x), 64):
        ids = slice(k, k+64)
        origin = x[ids, None]
        lo = np.maximum(0., origin-left) if direction > 0 else np.zeros_like(origin)
        hi = np.minimum(1., origin-left) if direction < 0 else np.ones_like(origin)
        feasible = lo <= hi
        row = y[ids, None]+axis
        start = np.floor(origin).astype(int).clip(r, width-r-2)
        ix = start+axis
        first = a[row[:, :, None], ix[:, None, :]].astype(float)
        first += (origin-start)[:, :, None]*(a[row[:, :, None], ix[:, None, :]+1]-first)
        first -= first.mean(axis=(1, 2), keepdims=True)
        norm = np.sqrt((first*first).sum(axis=(1, 2)))
        first /= np.maximum(1., norm)[:, None, None]
        strip = b[row].astype(float)-128.
        dot = sum(np.einsum("nyx,ny->nx", strip[:, :, j:j+width-size+1], first[:, :, j])
                  for j in range(size))
        sums = _sum(strip, size)
        norm2 = np.maximum(0., _sum(strip*strip, size) - sums*sums/(size*size))
        ab = _sum(strip[:, :, 1:]*strip[:, :, :-1], size) - sums[:, 1:]*sums[:, :-1]/(size*size)
        aa, bb, da, db = norm2[:, :-1], norm2[:, 1:], dot[:, :-1], dot[:, 1:]
        rise, fall = db*aa-da*ab, da*bb-db*ab
        peak = (rise > 0.) & (fall > 0.)
        t = np.divide(rise, rise+fall, out=np.zeros_like(rise), where=peak)

        def score(u):
            v = 1.-u
            power = v*v*aa+2.*u*v*ab+u*u*bb
            return (v*da+u*db)/np.sqrt(np.maximum(1., power)), power

        low, p0 = score(lo)
        high, p1 = score(hi)
        interior, p2 = score(t)
        high_wins = high > low
        best = np.where(high_wins, high, low)
        use = peak & (t > lo) & (t < hi) & (interior > best)
        best = np.where(feasible, np.where(use, interior, best), -2.)
        j = np.arange(len(best)), best.argmax(axis=1)
        location = left[0, j[1]]+np.where(use, t, np.where(high_wins, hi, lo))[j]
        power = np.where(use, p2, np.where(high_wins, p1, p0))[j]
        candidate = best[j].clip(-1., 1.)
        # A periodic alias may fall between integer columns. Also test the
        # exact two boundary positions inside the winning peak's shoulders.
        offset = location[:, None]-left
        competing = np.where((hi <= offset-3.) | (lo >= offset+3.), best, -2.)
        for cut, far, allowed in ((offset-3., low, t <= offset-3.),
                                  (offset+3., high, t >= offset+3.)):
            here = feasible & (lo <= cut) & (cut <= hi)
            limits = np.maximum(score(cut.clip(0., 1.))[0], far)
            limits = np.where(use & allowed, np.maximum(limits, interior), limits)
            competing = np.maximum(competing, np.where(here, limits, -2.))
        rival = competing.max(axis=1).clip(-1., 1.)
        out[ids], strength[ids], second[ids] = location, candidate, rival
        ok[ids] = ((norm >= 3.*size) & (power >= (3.*size)**2) & (candidate >= .78)
                   & (candidate-rival >= .04) & ((location-x[ids])*direction >= 1.5))
    return Peak(out, strength, second, ok)


@dataclass(frozen=True)
class Pair:
    peak: Peak
    reverse: Peak
    cycle: np.ndarray
    ok: np.ndarray


def _pair(a, b, x, y, direction):
    # Forward and reverse use different patch widths. Both compete against
    # every physically possible disparity, including the zero-disparity limit.
    f = _line(a, b, x, y, direction, 3)
    ids = np.flatnonzero(f.ok)
    r = _line(b, a, f.x[ids], y[ids], -direction, 2)
    p = Peak(np.zeros(len(x)), np.full(len(x), -1.), np.full(len(x), -1.), np.zeros(len(x), bool))
    for dest, values in zip((p.x, p.score, p.rival, p.ok), (r.x, r.score, r.rival, r.ok)):
        dest[ids] = values
    cycle = abs(p.x-x)
    return Pair(f, p, cycle, f.ok & p.ok & (cycle <= .65))


def _grid(view):
    cam = view.camera
    mid, half = box_pixels(view)
    n = np.minimum(24, np.maximum(8, np.ceil(half/2.))).astype(int)
    n = np.minimum(n, np.floor(half).astype(int))
    require(min(n) >= 4, "tiny_grid")
    xs = []
    for c, h, m, width in zip(mid, half, n, (cam.width, cam.height)):
        halo = int(np.ceil(m*.25))
        line = np.floor(c+h*((np.arange(-halo, m+halo)+.5)*2./m-1.)+.5).astype(int)
        xs.append(line[(line >= 3) & (line < width-3)])
    x, y = np.meshgrid(*xs)
    require(min(x.shape) >= 4, "tiny_visible_grid")
    uv = np.stack((x.ravel(), y.ravel()), axis=1)
    q = (uv-mid)/half
    return uv, q, x.shape, 2.*half/n


def _point(cam, uv, z):
    ray = np.column_stack(((uv-cam.K[:2, 2])/cam.K.diagonal()[:2], np.ones(len(z))))
    return cam.origin+(ray*z[:, None]) @ cam.optical_to_enu.T


def _linear(cam, uv, side, x):
    """Linear equation a + b/Z = 0 for each measured horizontal coordinate."""
    ray = np.column_stack(((uv-cam.K[:2, 2])/cam.K.diagonal()[:2], np.ones(len(x))))
    direction = (ray @ cam.optical_to_enu.T) @ side.optical_to_enu
    offset = (cam.origin-side.origin) @ side.optical_to_enu
    nx = (x-side.K[0, 2])/side.K[0, 0]
    return direction[:, 0]-nx*direction[:, 2], offset[0]-nx*offset[2]


def _reciprocal(a, b):
    return np.divide(-a, b, out=np.zeros_like(a), where=abs(b) > .01)


def _fit(side, p, x, y):
    uv, z = side.project(p)
    err = np.linalg.norm(uv-np.column_stack((x, y)), axis=1)
    return ((z > .01) & (err <= 1.) &
            (uv >= 3.).all(axis=1) & (uv <= [side.width-4., side.height-4.]).all(axis=1))


def _outside(cam, p):
    uv, z = cam.project(p)
    # The entire other patch must be off the imager even with uncertainty.
    return (z > .01) & ((uv[:, 0] < -5.-1.e-7) | (uv[:, 0] > cam.width-1+5.+1.e-7))


def _unique(valid, x, y, width):
    """Two central samples mapping to a single side pixel cannot cast two votes."""
    ids = np.flatnonzero(valid)
    keys = y[ids]*width+np.floor(x[ids]+.5).astype(int)
    result = np.ones(len(x), bool)
    result[ids] = np.bincount(keys)[keys] == 1
    return result


@dataclass(frozen=True)
class Field:
    uv: np.ndarray
    q: np.ndarray
    shape: tuple
    step: np.ndarray
    inside: np.ndarray
    triple: np.ndarray
    left: np.ndarray
    right: np.ndarray
    point: np.ndarray
    z: np.ndarray
    disp: np.ndarray
    fb: float
    pairs: tuple
    sides: tuple

    def record(self, i):
        out = dict(pixel=self.uv[i].tolist(), point=self.point[i].tolist(), z=float(self.z[i]),
                   kind="triple" if self.triple[i] else ("left" if self.left[i] else "right"))
        for name, pair in zip(("left", "right", "across"), self.pairs):
            if pair.ok[i]:
                out[name] = dict(x=float(pair.peak.x[i]), peak=float(pair.peak.score[i]),
                                 rival=float(pair.peak.rival[i]), reverse_x=float(pair.reverse.x[i]),
                                 reverse=float(pair.reverse.score[i]), reverse_rival=float(pair.reverse.rival[i]),
                                 cycle=float(pair.cycle[i]))
        return out


def reconstruct(view, bgr, others, proof):
    cam = view.camera
    try:
        image, ((left, a), (right, b)) = visibility._rig(cam, bgr, others)
    except visibility._Stop as exc:
        raise NoEvidence(str(exc)) from exc
    require(left.stamp_ns != right.stamp_ns, "reused_exposure")
    offsets = [(side.origin-cam.origin) @ cam.optical_to_enu for side in (left, right)]
    require(all(abs(offset[0]-sign*.64) <= .015 for offset, sign in zip(offsets, (-1, 1))),
            "unexpected_baseline")
    uv, q, shape, step = _grid(view)
    x, y = uv.T
    lp, rp = _pair(image, a, x, y, 1), _pair(image, b, x, y, -1)
    la, lb = _linear(cam, uv, left, lp.peak.x)
    ra, rb = _linear(cam, uv, right, rp.peak.x)
    il, ir = _reciprocal(la, lb), _reciprocal(ra, rb)
    centre = _reciprocal(la*lb+ra*rb, lb*lb+rb*rb)
    fb = cam.K[0, 0]*(offsets[1][0]-offsets[0][0])*.5
    both = lp.ok & rp.ok & (il > 0.) & (ir > 0.) & (abs(il-ir)*fb <= 1.)
    only_l = lp.ok & ~rp.ok & (il > 0.)
    only_r = rp.ok & ~lp.ok & (ir > 0.)
    inverse = np.where(only_l, il, np.where(only_r, ir, centre))
    z = np.divide(1., inverse, out=np.zeros_like(inverse), where=inverse > 0.)
    point = _point(cam, uv, z)
    left_ok = _fit(left, point, lp.peak.x, y)
    right_ok = _fit(right, point, rp.peak.x, y)
    only_l &= left_ok & _outside(right, point)
    only_r &= right_ok & _outside(left, point)
    ids = np.flatnonzero(both & left_ok & right_ok)
    # Measure L -> R directly. Projecting a centre-derived depth into the two
    # wings would close a loop algebraically without observing the long pair.
    across = _pair(a, b, lp.peak.x[ids], y[ids], -1)
    triple = np.zeros(len(x), bool)
    triple[ids] = (across.ok & (abs(across.peak.x-rp.peak.x[ids]) <= .9)
                   & (abs(across.reverse.x-lp.peak.x[ids]) <= .65))
    def expand(peak):
        fields = []
        for v in (peak.x, peak.score, peak.rival, peak.ok):
            w = np.zeros(len(x), dtype=v.dtype)
            w[ids] = v
            fields.append(w)
        return Peak(*fields)
    long_pair = Pair(expand(across.peak), expand(across.reverse), np.zeros(len(x)), np.zeros(len(x), bool))
    long_pair.cycle[ids] = across.cycle
    long_pair.ok[ids] = across.ok
    independent = (_unique(triple | only_l, lp.peak.x, y, cam.width) &
                   _unique(triple | only_r, rp.peak.x, y, cam.width) &
                   _unique(triple, long_pair.peak.x, y, cam.width))
    triple &= independent
    only_l &= independent
    only_r &= independent
    inside = ((q >= -1.) & (q < 1.)).all(axis=1)
    proof.update(grid=list(shape), step=step.tolist(), origins=[s.origin.tolist() for s in (cam, left, right)],
                 stamps=[s.stamp_ns for s in (cam, left, right)], inside=int(inside.sum()),
                 pairs=[int(p.ok.sum()) for p in (lp, rp)], triple=int(triple.sum()),
                 left_only=int(only_l.sum()), right_only=int(only_r.sum()), long=int(len(ids)),
                 disagreement=int((lp.ok & rp.ok & ~both).sum()), repeated=int((~independent).sum()))
    # Reject a periodic surface even when its two cropped ends leave a few
    # unambiguous-looking interior samples. Count both directions at the *same*
    # central point, never two votes for one image.
    core = (abs(q) <= .70).all(axis=1)
    alias = core.copy()
    for p in (lp.peak, rp.peak):
        alias &= (p.score >= .85) & (p.rival >= p.score-.04)
    conflicts = int((core & lp.ok & rp.ok & ~both).sum())
    proof.update(core=int(core.sum()), alias=int(alias.sum()), conflict_core=conflicts)
    require(alias.sum() < max(4., core.sum()/3.), "repeated_core")
    require(conflicts < max(6., core.sum()/4.), "conflicting_views")
    return Field(uv, q, shape, step, inside, triple, only_l, only_r, point, z, inverse*fb, fb,
                 (lp, rp, long_pair), (left, right))
