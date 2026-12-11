"""Estimate chassis roll relative to the road using only one pass's telemetry."""
import numpy as np


def _consistent(estimates, tolerance):
    """Require positive, repeatable geometry in at least three quarters of the lap."""
    if len(estimates) < 3:
        return None
    values = np.asarray(estimates)
    center = np.median(values, axis=0)
    if not np.all(np.isfinite(center) & (center > 0.)):
        return None
    agree = (abs(values-center) <= tolerance*center).reshape(len(values),-1).all(axis=1)
    return np.median(values[agree],axis=0) if agree.sum() >= 3 else None


def _axle_width(read, wheels, speed, yaw_rate, clean, blocks):
    wl, wr = (read('wheel_'+w) for w in wheels)
    sl, sr = (read('slip_ratio_'+w) for w in wheels)
    rolling = (clean & (speed > 6.) & (wl > 0.) & (wr > 0.)
               & (abs(sl-sr) < .008) & (np.maximum(abs(sl), abs(sr)) < .18))
    relative = np.divide(2*(wl-wr), wl+wr, out=np.zeros_like(speed), where=rolling)
    # Remove straight-line wheel-speed bias before using the outer/inner speed difference.
    straight = rolling & (abs(yaw_rate) < .03)
    if straight.sum() < 12:
        return None
    bias = np.median(relative[straight])
    turns = rolling & (abs(yaw_rate) > .18)
    estimates = []
    for block in blocks:
        ix = block[turns[block]]
        if len(ix) < 5:
            continue
        width = (relative[ix]-bias)*speed[ix]/yaw_rate[ix]
        median = np.median(width)
        if median > 0. and np.median(abs(width-median)) < .12*median:
            estimates.append(median)
    return _consistent(estimates, .15)


def _recorded_strokes(read, suspension, clean):
    # Convert normalized travel to metres. Offsets and the packet's sign convention
    # cancel when we use the measured stroke per wheel and a left/right difference.
    slopes = []
    for wheel, normalized in zip(('fl','fr','rl','rr'), suspension):
        metres = read('susp_m_'+wheel)
        valid = clean & np.isfinite(metres)
        if valid.sum() < 16 or np.ptp(normalized[valid]) < .05:
            return None
        x, y = normalized[valid], metres[valid]
        x, y = x-x.mean(), y-y.mean()
        scale = np.dot(x,y)/np.dot(x,x)
        if abs(scale) < .001 or np.linalg.norm(y-scale*x) > .08*np.linalg.norm(y):
            return None
        slopes.append(abs(scale))
    pairs = np.array(slopes).reshape(2,2)
    if np.any(np.ptp(pairs, axis=1) > .12*pairs.mean(axis=1)):
        return None
    return pairs.mean(axis=1)


def _legacy_strokes(s, height, pitch, roll, suspension, clean, blocks):
    # Older recordings only have normalized travel. Estimate axle spacing from the
    # distance between matching bumps, then fit the two strokes to the height of
    # the same piece of road as the front and rear axles pass over it.
    front, rear = suspension.reshape(2,2,-1).mean(axis=1)
    def bump(travel):
        return travel - .5*(np.interp(s-2.,s,travel) + np.interp(s+2.,s,travel))
    front_bump, rear_bump = bump(front), bump(rear)
    lags = np.arange(0., 8.1, .1)
    lo = np.maximum(0, np.searchsorted(s, s-2.)-1)
    hi = np.minimum(len(s)-1, np.searchsorted(s, s+lags[-1]+2.))
    invalid = np.r_[0, np.cumsum(~clean)]
    clear = (invalid[hi+1] == invalid[lo]) & (s-2.>=s[0]) & (s+lags[-1]+2.<=s[-1])
    sections = [block[clear[block]] for block in blocks]
    spacings = []
    for ix in sections:
        if len(ix) < 40 or np.std(front_bump[ix]) < .003:
            continue
        a = front_bump[ix]-front_bump[ix].mean()
        scores = []
        for lag in lags:
            b = np.interp(s[ix]+lag, s, rear_bump)
            b -= b.mean()
            scores.append(np.dot(a,b)/max(1.e-12, np.linalg.norm(a)*np.linalg.norm(b)))
        scores = np.asarray(scores)
        peak = np.argmax(scores)
        lag = lags[peak]
        if (1. <= lag < lags[-1] and scores[peak] > .55
                and scores[peak]-max(scores[abs(lags-lag) >= .7]) > .06):
            spacings.append(lag)
    spacing = _consistent(spacings, .15)
    if spacing is None:
        return None

    def at_rear(a):
        return np.interp(s+spacing, s, a)
    sine = np.sin(pitch)
    up = np.cos(pitch)*np.cos(roll)
    # Height of the wheel contact at each axle = body height, plus its pitch
    # displacement, plus vertical suspension compression and a static offset.
    rise = at_rear(height)-height + .5*spacing*(sine+at_rear(sine))
    design = np.column_stack((front*up, -at_rear(rear*up), np.ones_like(s)))
    # When pitch hardly changes across one wheelbase the result is insensitive
    # to where the car's position origin lies between the axles.
    stable = abs(sine-at_rear(sine)) < .004
    strokes = []
    for ix in sections:
        ix = ix[stable[ix]]
        if len(ix) < 40:
            continue
        x, y = design[ix], rise[ix]
        fit, _, _, singular = np.linalg.lstsq(x,y,rcond=None)
        if (singular[-1] > .01*singular[0] and min(fit[:2]) > 0.
                and np.std(y-x@fit) < .4*np.std(y)):
            strokes.append(fit[:2])
    return _consistent(strokes, .20)


def axle_lean(read, s, height, pitch, roll, suspension, speed, clean):
    """Return signed front and rear chassis lean in radians, or None for weak evidence."""
    blocks = np.array_split(np.arange(len(s)), 4)
    yaw_rate = read('angvel_y')
    widths = [_axle_width(read, wheels, speed, yaw_rate, clean, blocks)
              for wheels in (('fl','fr'), ('rl','rr'))]
    if any(w is None for w in widths):
        return None
    strokes = _recorded_strokes(read, suspension, clean)
    if strokes is None:
        strokes = _legacy_strokes(s, height, pitch, roll, suspension, clean, blocks)
    if strokes is None:
        return None
    fl, fr, rl, rr = suspension
    return np.arctan(np.array([fl-fr, rl-rr]) * (strokes/widths)[:,None])
