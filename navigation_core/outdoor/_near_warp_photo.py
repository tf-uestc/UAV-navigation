"""Photometric tests on an irregular, constant set of measured rays for F16."""
import numpy as np


def sample(image, uv):
    """Bilinear image values only. Never interpolate a measured range."""
    x, y = uv.T
    u, v = np.floor(uv).astype(int).T
    a = image[v, u]*(1.-(x-u))+image[v, u+1]*(x-u)
    b = image[v+1, u]*(1.-(x-u))+image[v+1, u+1]*(x-u)
    return a*(1.-(y-v))+b*(y-v)


def _normal(values):
    s = values-values.mean()
    scale = float(np.linalg.norm(s))
    return s/max(scale, 1.), scale/np.sqrt(len(values))


def _moments(before, after):
    """Cumulate the one changed sample at each sorted fractional-column knot."""
    start = before.sum(axis=0, keepdims=True)
    return np.concatenate((start, start+np.cumsum(after-before, axis=0)))


def peak(template, source, target, image, sign):
    """Find continuous ZNCC maxima of a physically signed common shift.

    A fixed surface patch projects to an irregular cloud, so each ray changes
    its horizontal interpolant at a different fractional position. At a knot
    only that ray changes. Prefix sums give all seven moments for each affine
    interval, including the limiting positions imposed by image boundaries.
    """
    lower = -float(target[:, 0].min())
    upper = image.shape[1]-1.-float(target[:, 0].max())
    delta = source[:, 0]-target[:, 0]
    if sign == 1:
        lower = max(lower, float(delta.max()))
    else:
        upper = min(upper, float(delta.min()))
    if lower > 0. or upper < 0.:
        raise ValueError("opposite disparity")
    x, y = target.T
    frac = x-np.floor(x)
    order = np.argsort(-frac, kind="stable")
    knot = 1.-frac[order, None]
    # Search every admissible offset of the same samples. No alternative
    # gets a smaller patch at an image border or in a textureless region.
    k = np.arange(np.floor(lower), np.ceil(upper)+1, dtype=int)[None, :]
    intercept = np.floor(x[order, None]).astype(int)
    cols = np.clip(intercept+np.arange(k[0, 0], k[0, -1]+3), 0, image.shape[1]-1)
    rows = np.floor(y[order, None]).astype(int)
    f = y[order, None]-rows
    values = (1.-f)*image[rows, cols]+f*image[rows+1, cols]-128.
    m = values[:, 1:-1]-values[:, :-2]
    n = values[:, 2:]-values[:, 1:-1]
    a = values[:, :-2]+(1.-knot)*m
    b = values[:, 1:-1]-knot*n
    w = template[order, None]
    count = len(template)
    s = _moments(a, b)
    t = _moments(m, n)
    aa = _moments(a*a, b*b)-s*s/count
    ab = _moments(a*m, b*n)-s*t/count
    bb = _moments(m*m, n*n)-t*t/count
    da = _moments(a*w, b*w)
    db = _moments(m*w, n*w)
    lo = np.maximum(np.vstack(([0.], knot)), lower-k)
    hi = np.minimum(np.vstack((knot, [1.])), upper-k)
    # r(t) = (da+t db) / sqrt(aa+2t ab+t² bb). Its derivative's numerator
    # is affine in t. Check both endpoints plus any stationary maximum.
    rise = db*aa-da*ab
    fall = da*bb-db*ab
    root = np.divide(rise, fall, out=np.zeros_like(rise), where=fall > 0.)
    def corr(u):
        power = aa+u*(2.*ab+u*bb)
        return (da+u*db)/np.sqrt(np.maximum(power, 1.))
    low, high = corr(lo), corr(hi)
    right = high > low
    score = np.maximum(low, high)
    mid = corr(root.clip(0., 1.))
    best = (fall > 0.) & (root > lo) & (root < hi) & (mid > score)
    score = np.where(lo <= hi, np.where(best, mid, score), -2.)
    j = np.unravel_index(score.argmax(), score.shape)
    shift = k[0, j[1]]+np.where(best, root, np.where(right, hi, lo))[j]
    # +/-2 are integer boundaries, so both sides of each cutoff are covered.
    rival = np.where((k <= -3) | (k >= 2), score, -2.).max()
    return dict(shift=float(shift), peak=float(np.clip(score[j], -1., 1.)),
                rival=float(np.clip(rival, -1., 1.)))


def verify(a, b, source, target, sign):
    """Predict one complete physical warp first. Test it in *both* directions."""
    for img, uv in ((a, source), (b, target)):
        if (uv.shape != (25, 2) or not np.isfinite(uv).all() or np.any(uv < 2.) or
                np.any(uv > [img.shape[1]-3., img.shape[0]-3.])):
            return {"reason": "truncated"}
    if np.min((target[:, 0]-source[:, 0])*sign) < 1.5:
        return {"reason": "wrong_direction"}
    first, std_a = _normal(sample(a, source))
    second, std_b = _normal(sample(b, target))
    correlation = float(np.clip(first @ second, -1., 1.))
    result = dict(at_zero=correlation, texture=float(min(std_a, std_b)))
    if min(std_a, std_b) < 3. or correlation < .78:
        return dict(result, reason="weak_appearance")
    for key, tmpl, start, end, scene, sense in (("forward", first, source, target, b, sign),
                                               ("reverse", second, target, source, a, -sign)):
        item = result[key] = peak(tmpl, start, end, scene, sense)
        if (abs(item["shift"]) > .8 or item["peak"]-correlation > .05 or
                correlation-item["rival"] < .05):
            return dict(result, reason="ambiguous_warp")
    closure = abs(result["forward"]["shift"]+result["reverse"]["shift"])
    return dict(result, closure=closure, reason="confirmed" if closure <= .65 else "open_cycle")
