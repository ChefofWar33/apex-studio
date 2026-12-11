"""Fixed Anna-derived grip versus speed and racing-line curvature."""
import numpy as np

from .v5_grip import grip_fit_points,grip_parabola


def reference_corner_limit(requested,baseline,curvature,source_curvature,reference):
    """Constrain added speed; the demonstrated neutral baseline is preserved.

    Candidate lateral demand is v² |curvature| / g. Grip is evaluated at that
    candidate speed, not at current speed or Anna's approach speed. Calibration
    preserves source-line demand already demonstrated by Anna where geometric
    curvature and the fitted acceleration curve disagree. Only the selected
    reference's immutable evidence is used; no live learning values participate.
    """
    requested=np.asarray(requested,dtype=float)
    baseline=np.asarray(baseline,dtype=float)
    if len(grip_fit_points(reference))<2:return requested.copy()
    grip=grip_parabola(reference)
    if not np.isfinite((grip.a,grip.b,grip.c)).all():return requested.copy()
    curvature=np.abs(curvature)
    source_curvature=np.abs(source_curvature)
    calibration=np.maximum(1.,baseline**2*source_curvature/(9.80665*grip(baseline)))
    upper=np.maximum(baseline,requested)
    # Find the first unsupported speed, rather than jumping across a possible
    # infeasible interval in an unusual fitted curve with a negative intercept.
    trials=baseline[None,:]+np.linspace(0.,1.,33)[:,None]*(upper-baseline)[None,:]
    supported=trials**2*curvature[None,:]<=9.80665*calibration[None,:]*grip(trials)+1e-9
    prefix=np.logical_and.accumulate(supported,axis=0)
    last=np.maximum(0,prefix.sum(axis=0)-1)
    columns=np.arange(len(baseline))
    low=trials[last,columns]
    high=trials[np.minimum(last+1,32),columns]
    for _ in range(18):
        middle=(low+high)*.5
        safe=middle**2*curvature<=9.80665*calibration*grip(middle)+1e-9
        low=np.where(safe,middle,low)
        high=np.where(safe,high,middle)
    return np.maximum(baseline,np.minimum(requested,low))
