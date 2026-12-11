"""Display-only longitudinal observations from one reference lap.

No driving or learning code consumes these curves.
"""
import math

import numpy as np
from scipy.optimize import nnls


def longitudinal_graph(frames,*,braking):
    """Recorded points and a quadratic fit to full-pedal peaks per 10 km/h."""
    points=[];peaks={}
    for frame in frames:
        speed=frame['speed_kmh']
        g=(-1. if braking else 1.)*frame['longitudinal_g']
        pedal=frame['brake'] if braking else frame['throttle']
        other=frame['throttle'] if braking else frame['brake']
        if not all(math.isfinite(v) for v in (speed,g,pedal,other)):
            continue
        if speed<0. or g<=0. or pedal<=0. or other>.02:
            continue
        point=(speed,g,frame)
        points.append(point)
        if speed<12.6 or pedal<(.94 if braking else .98):
            continue
        bucket=10*int(speed/10.+.5)
        if bucket not in peaks or g>peaks[bucket][1]:peaks[bucket]=point
    anchors=sorted(peaks.values(),key=lambda p:p[0])
    curve=[];r2=None
    if len(anchors)>=3 and anchors[-1][0]-anchors[0][0]>=10.:
        speed=np.asarray([p[0] for p in anchors]);observed=np.asarray([p[1] for p in anchors])
        low,high=speed[0]**2,speed[-1]**2
        fraction=(speed**2-low)/(high-low)
        # Fitting nonnegative endpoint values gives a*v²+c without allowing
        # negative acceleration inside the observed speed range. The slope
        # may be positive or negative; propulsion need not behave like aero.
        design=np.column_stack((1.-fraction,fraction))
        ends,_=nnls(design,observed)
        prediction=design@ends
        variance=float(np.sum((observed-observed.mean())**2))
        error=float(np.sum((observed-prediction)**2))
        r2=1.-error/variance if variance>1e-12 else (1. if error<1e-12 else 0.)
        xs=np.linspace(speed[0],speed[-1],241)
        blend=(xs**2-low)/(high-low)
        curve=[(float(x),float(y)) for x,y in zip(xs,ends[0]+blend*(ends[1]-ends[0]))]
    return dict(points=points,peaks=anchors,curve=curve,r2=r2)
