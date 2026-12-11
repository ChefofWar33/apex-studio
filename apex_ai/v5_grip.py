from dataclasses import dataclass
from statistics import median
from functools import lru_cache

import numpy as np

from .v5_control_types import clip


MAX_OBSERVATION_SPEED = 150.
GRIP_SPEED_STEP = 10. / 3.6
STARTING_GRIP_G = 2.
MAX_GRIP_G = 10.


def starting_grip_g(pi):
    return 4. if 900<=pi<=999 else STARTING_GRIP_G


def apply_starting_grip(profile):
    """Upgrade unmeasured defaults without replacing an actual grip curve."""
    values=profile['values']
    measured=(values.get('grip_limit_curve') or values.get('outside_grip_ceilings') or
              any(p.get('windows',0)>=4 or p.get('front_confirmed')
                  for p in values.get('grip_limit_observations',{}).values()) or
              any(p.get('windows',0)>=4 or p.get('samples',0)>=35
                  for p in values.get('grip_curve',{}).values()))
    if profile.get('reset_to_defaults') and not measured:
        values['Grp']=starting_grip_g(profile.get('pi',0))


def grip_speed_bucket(speed):
    """Nearest 10 km/h point, stored in m/s alongside existing speed keys."""
    kmh = max(0., float(speed)) * 3.6
    return canonical_speed((10 * int(kmh/10 + .5)) / 3.6)


def canonical_speed(speed):
    return round(float(speed),6)


def canonical_signal(name):
    kind,separator,bucket=name.partition('/')
    if separator and kind in ('limit_grip','tested_grip','outside_grip','rear_grip'):
        return kind+'/'+str(canonical_speed(bucket))
    return name


def normalize_grip_values(values):
    """Merge floating-point aliases without weakening an existing grip limit."""
    if values.get('anna_baseline') or values.get('grip_limit_fit')=='local':
        values['grip_limit_fit']='parabolic'
    for name in ('grip_limit_observations','outside_grip_ceilings','online_grip_ceilings'):
        merged={}
        for speed,value in values.get(name,{}).items():
            key=str(canonical_speed(speed))
            if key not in merged:
                merged[key]=dict(value) if isinstance(value,dict) else value
            elif isinstance(value,dict):
                prior=merged[key]
                prior['observed_g']=min(prior['observed_g'],value['observed_g'])
                prior['windows']=max(prior.get('windows',0),value.get('windows',0))
                prior['front_confirmed']=prior.get('front_confirmed',False) or value.get('front_confirmed',False)
            else:
                merged[key]=min(merged[key],value)
        if name in values:values[name]=merged
    curve={}
    for speed,g in values.get('grip_limit_curve',[]):
        key=canonical_speed(speed)
        curve[key]=min(curve.get(key,g),g)
    if curve:
        values['grip_limit_curve']=[[v,curve[v]] for v in sorted(curve)]
        if values.get('grip_limit_fit') not in ('linear','local'):
            values['grip_limit_fit']='parabolic'
    discovery=values.get('grip_discovery') or {}
    if discovery.get('ranges'):
        ranges={}
        priority={'complete':3,'holding':2,'ramping':1}
        for speed,point in discovery['ranges'].items():
            key=str(grip_speed_bucket(float(speed)))
            old=ranges.get(key)
            if old is None:
                ranges[key]=dict(point)
            else:
                chosen=point if priority.get(point['phase'],0)>priority.get(old['phase'],0) else old
                ranges[key]={**chosen,'target_g':min(old['target_g'],point['target_g']),
                             'advance_m':max(old['advance_m'],point['advance_m'])}
        discovery['ranges']=ranges
        discovery['current_bucket']=str(grip_speed_bucket(float(discovery['current_bucket'])))


@dataclass(frozen=True)
class GripParabola:
    a: float
    b: float
    c: float
    min_speed: float = 0.
    max_speed: float = float('inf')

    def __call__(self, speed):
        if isinstance(speed, np.ndarray):
            v = np.clip(speed, self.min_speed, self.max_speed)
            return np.clip((self.a*v + self.b)*v + self.c, .35, MAX_GRIP_G)
        v = clip(speed, self.min_speed, self.max_speed)
        return clip((self.a*v + self.b)*v + self.c, .35, MAX_GRIP_G)


@lru_cache(maxsize=128)
def _fit_parabola(points, reference_bins):
    """Equal weight per measured speed. Fit on a scaled axis for stability."""
    speeds, grip = zip(*points)
    if min(grip) == max(grip):
        return GripParabola(0., 0., grip[0])
    degree = min(2, len(points)-1)
    coefficients = np.polynomial.Polynomial.fit(speeds, grip, degree).convert().coef
    c, b, a = np.pad(coefficients, (0, 3-len(coefficients)))
    if reference_bins:
        return GripParabola(float(a), float(b), float(c), speeds[0], speeds[-1])
    return GripParabola(float(a), float(b), float(c))


def grip_fit_points(profile):
    """One qualified observation per speed; learned points replace reference points."""
    points={}
    for speed,point in profile.get('grip_curve',{}).items():
        fine_reference=(profile.get('reference_grip_bin_kmh')==1 and
                        point.get('windows',0)>=2 and point.get('samples',0)>=4)
        peak_reference=(profile.get('reference_grip_statistic')=='peak_lateral_limit' and point.get('samples',0)>=1)
        if peak_reference or fine_reference or point.get('windows',0)>=4 or point.get('samples',0)>=35:
            points[canonical_speed(speed)]=float(point['observed_g'])
    learned={}
    for speed,point in profile.get('grip_limit_observations',{}).items():
        if point.get('windows',0)>=4 or point.get('front_confirmed'):
            learned[canonical_speed(speed)]=float(point['observed_g'])
    for speed,cap in profile.get('outside_grip_ceilings',{}).items():
        speed=canonical_speed(speed)
        learned[speed]=min(learned.get(speed,float(cap)),float(cap))
    if not points and not any(p.get('windows',0)>=4 or p.get('front_confirmed')
                              for p in profile.get('grip_limit_observations',{}).values()):
        points={canonical_speed(v):float(g) for v,g in profile.get('grip_limit_curve',[])}
    points.update(learned)
    return tuple(sorted(points.items()))


def grip_parabola(profile):
    points=grip_fit_points(profile)
    if not points:
        return GripParabola(0., 0., profile.get('Grp', .9))
    return _fit_parabola(points, profile.get('reference_grip_bin_kmh') == 1)


def parabolic_grip(speed,profile):
    return grip_parabola(profile)(speed)


def prepare_envelope_grip(profile):
    """Reuse one fitted curve for every station in this immutable plan build."""
    if profile.get('grip_limit_fit') != 'parabolic':
        return profile
    return {**profile, '_envelope_grip_curve': grip_parabola(profile)}


def grip_g(speed,profile):
    grip = _curve_grip(speed, profile)
    if profile.get('grip_limit_fit')=='local':
        return clip(grip+profile.get('grip_curve_raise_g',0.),.35,MAX_GRIP_G)
    if profile.get('grip_limit_fit')=='parabolic':
        # Limit evidence participates in the fit. Reapplying each raw point as
        # a hard speed-bin ceiling would recreate the dip we just smoothed.
        return clip(grip+profile.get('grip_curve_raise_g',0.),.35,MAX_GRIP_G)
    reduction = 0.
    for bucket, ceiling in profile.get('outside_grip_ceilings', {}).items():
        weight = max(0., 1. - abs(speed - float(bucket)) / GRIP_SPEED_STEP)
        reduction = max(reduction, weight * max(0.,grip-ceiling))
    return clip(grip-reduction+profile.get('grip_curve_raise_g',0.),.35,MAX_GRIP_G)


def corner_grip_points(profile):
    """One inferred grip target per measured km/h. Fine evidence supersedes older bins."""
    reductions={**profile.get('corner_grip_reduction_pct',{}),**profile.get('corner_grip_1kmh_pct',{})}
    return {int(k):_planning_base_grip(int(k)/3.6,profile)*(1.-.01*percent)
            for k,percent in reductions.items()}


def fit_corner_grip(profile):
    """Fit the broad quadratic correction and local evidence around measured speeds."""
    if not (profile.get('corner_grip_reduction_pct') or profile.get('corner_grip_1kmh_pct')):
        return (0.,0.,0.,{})
    profile=prepare_envelope_grip(profile)
    learned=corner_grip_points(profile)
    reference={round(v*3.6):g for v,g in grip_fit_points(profile)}
    anchor=max((k for k in reference if k<min(learned)),default=0)
    # For each supported speed, fit g = base_g + slope * (v² - anchor²).
    # Missing speeds contribute no evidence. Each measured speed has one vote.
    numerator=denominator=0.
    # The reference already defines base_g. Reference-only speeds are not
    # observations of zero correction and must not dilute the learned slope.
    for kmh,g in learned.items():
        x=kmh**2-anchor**2
        if x<=0:continue
        numerator+=x*(g-_planning_base_grip(kmh/3.6,profile))
        denominator+=x*x
    slope=min(0.,numerator/denominator) if denominator else 0.
    # Cache local weights at integer km/h once when the vehicle profile changes.
    # Each measured bin contributes its median once through the same symmetric
    # kernel. One vote for the broad trend keeps isolated points smooth.
    radius=4
    reductions={**profile.get('corner_grip_reduction_pct',{}),**profile.get('corner_grip_1kmh_pct',{})}
    local={}
    for measured,reduction_pct in reductions.items():
        centre=int(measured)
        for delta in range(1-radius,radius):
            kmh=centre+delta
            if kmh<=anchor:continue
            weight=(1.-(delta/radius)**2)**2
            votes,total=local.get(kmh,(0.,0.))
            local[kmh]=(votes+weight,total+weight*reduction_pct*.01)
    return anchor**2,max(learned)**2,slope,local


def planning_grip_g(speed,profile):
    grip=_planning_base_grip(speed,profile)
    fit=profile.get('_corner_grip_fit')
    if fit is None:
        if not (profile.get('corner_grip_reduction_pct') or profile.get('corner_grip_1kmh_pct')):return grip
        fit=fit_corner_grip(profile)
    anchor_squared,last_squared,slope,local=fit
    kmh=max(0.,speed)*3.6
    # At higher untested speeds, hold the last fitted reduction.
    speed_squared=min(last_squared,kmh**2)
    reduction=slope*max(0.,speed_squared-anchor_squared)
    low=int(kmh)
    mix=kmh-low
    w0,r0=local.get(low,(0.,0.))
    w1,r1=local.get(low+1,(0.,0.))
    weight=w0+mix*(w1-w0)
    weighted_fraction=r0+mix*(r1-r0)
    broad_reduction=max(-.1*grip,reduction)
    correction=(broad_reduction-grip*weighted_fraction)/(1.+weight)
    return max(.35,.9*grip,grip+correction)


def _planning_base_grip(speed,profile):
    discovery=profile.get('grip_discovery') or {}
    if discovery.get('schema')==2 and discovery.get('enabled',True):
        kmh=round(max(0.,speed)*3.6,5)
        lower=10*int(kmh//10)
        def target(at):
            v=at/3.6
            point=discovery['ranges'].get(str(grip_speed_bucket(v)),{})
            if point.get('trial_withdrawn'):
                return min(grip_g(v,profile),point['target_g'])
            if point.get('phase') in ('ramping','holding'):
                return max(grip_g(v,profile),point['target_g'])
            return grip_g(v,profile)
        weight=(kmh-lower)/10.
        return target(lower)*(1.-weight)+target(lower+10.)*weight
    if discovery.get('enabled',True) and discovery.get('phase') in ('ramping','holding'):
        return max(grip_g(speed,profile),float(discovery['target_g']))
    return grip_g(speed,profile)


def discovery_range(discovery,speed):
    if discovery.get('schema')==2:
        return discovery['ranges'].get(str(grip_speed_bucket(speed)),{})
    return discovery


def _curve_grip(speed,profile):
    if profile.get('grip_limit_fit')=='parabolic':
        fitted=profile.get('_envelope_grip_curve')
        return fitted(speed) if fitted is not None else parabolic_grip(speed,profile)
    supported=_supported_grip(speed,profile)
    curve=profile.get('grip_limit_curve') or []
    if profile.get('grip_limit_fit')=='local':
        # A speed-bin observation changes only its own 10 km/h neighbourhood.
        # Unmeasured speeds continue to use the demonstrated reference envelope.
        delta=weight_sum=0.
        points={key:float(point['observed_g']) for key,point in profile.get('grip_limit_observations',{}).items()
                if point.get('windows',0)>=4 or point.get('front_confirmed')}
        for key,cap in profile.get('outside_grip_ceilings',{}).items():
            points[key]=min(points.get(key,float(cap)),float(cap))
        for key,measured in points.items():
            distance=abs(speed-float(key))
            if distance<1e-6:return clip(measured,.35,MAX_GRIP_G)
            weight=0. if distance>=GRIP_SPEED_STEP-1e-6 else 1.-distance/GRIP_SPEED_STEP
            delta+=weight*(measured-supported)
            weight_sum+=weight
        return clip(supported+delta/max(1.,weight_sum),.35,MAX_GRIP_G)
    if len(curve)>=2 and profile.get('grip_limit_fit')=='linear':
        a,ga=curve[0]
        b,gb=curve[-1]
        return clip(ga+(gb-ga)*(max(0.,float(speed))-a)/(b-a),.35,MAX_GRIP_G)
    if curve and profile.get('grip_limit_fit') == 'interpolated':
        v = max(0., float(speed))
        for (a, ga), (b, gb) in zip(curve, curve[1:]):
            if a <= v <= b:
                return clip(ga+(gb-ga)*(v-a)/(b-a), .35, MAX_GRIP_G)
        return clip(curve[0][1] if v < curve[0][0] else curve[-1][1], .35, MAX_GRIP_G)
    if curve:
        # The fitted curve can correct an optimistic prior as well as raise
        # it. Fade into the existing estimate outside measured speed coverage.
        v=max(0.,float(speed))
        distance=max(curve[0][0]-v,v-curve[-1][0],0.)
        if distance<4.:
            fitted=curve[0][1] if v<=curve[0][0] else curve[-1][1]
            for (a,ga),(b,gb) in zip(curve,curve[1:]):
                if a<=v<=b:
                    fitted=ga+(gb-ga)*(v-a)/(b-a)
                    break
            weight=1.-distance/4.
            return clip(supported+weight*(fitted-supported),.35,MAX_GRIP_G)
    ceilings=profile.get('online_grip_ceilings')
    if ceilings:
        # Fade each observed saturation ceiling out over one speed bucket.
        centre=8*int(max(0.,speed)//8)+4
        for bucket in (centre-8,centre,centre+8):
            ceiling=ceilings.get(str(bucket))
            if ceiling is not None:
                weight=max(0.,1.-abs(speed-bucket)/8.)
                supported-=weight*max(0.,supported-ceiling)
    return supported


def _supported_grip(speed,profile):
    grp=max(.35,float(profile.get('Grp',.9)))
    aero=max(0.,float(profile.get('Dwf',0.)))
    baseline=clip(grp*(1.+aero*(max(0.,speed)/30.)**2),.35,MAX_GRIP_G)
    curve=profile.get('grip_curve') or {}
    # Evidence from fast, high-downforce corners can strengthen only the
    # matching speed range, not the low-speed mechanical grip parameter.
    if not curve:return baseline
    measured=sorted((float(k),float(v['observed_g'])) for k,v in curve.items()
                    if isinstance(v,dict) and (int(v.get('samples',0))>=35 or v.get('windows',0)>=4))
    if not measured:return baseline
    v=max(0.,float(speed))
    # No extrapolation into unobserved speeds: the endpoint estimate is
    # allowed only within one 8-m/s speed bucket of observed coverage.
    if v<measured[0][0]-4 or v>measured[-1][0]+4:return baseline
    for i in range(len(measured)-1):
        a,ga=measured[i];b,gb=measured[i+1]
        if a<=v<=b:
            interp=ga+(gb-ga)*(v-a)/max(1.,b-a)
            return clip(max(baseline,interp),.35,MAX_GRIP_G)
    nearest=min(measured,key=lambda pair:abs(pair[0]-v))
    return clip(max(baseline,nearest[1]),.35,MAX_GRIP_G)


def fit_limit_curve(observations):
    """Keep qualified speed points as the evidence for the parabolic fit."""
    return [[float(speed), clip(point['observed_g'], .35, MAX_GRIP_G)]
            for speed, point in sorted(observations.items(), key=lambda item: float(item[0]))
            if int(point.get('windows', 0)) >= 4]


def interpolate_profile(values):
    """Migrate a saved curve without reintroducing its historical raw samples."""
    normalize_grip_values(values)
    if not values.get('grip_limit_curve') or values.get('grip_limit_fit') in ('parabolic','local'):
        return
    speeds = {0., MAX_OBSERVATION_SPEED, *(float(v) for v,g in values['grip_limit_curve']),
              *(float(v) for v in values.get('outside_grip_ceilings', {}))}
    points = {v: grip_g(v, values) for v in speeds}
    for bucket, cap in values.get('outside_grip_ceilings', {}).items():
        points[float(bucket)] = min(points[float(bucket)], cap)
    values['grip_limit_curve'] = [[v, points[v]] for v in sorted(points)]
    values['grip_limit_fit'] = 'parabolic'
    normalize_grip_values(values)


def update_outside_grip(previous, values, admitted, evidence):
    """Update only speed points supported by newly accepted evidence."""
    previous = dict(previous)
    interpolate_profile(previous)
    normalize_grip_values(values)
    def normalized(signals):
        merged={}
        for name,samples in signals.items():
            merged.setdefault(canonical_signal(name),[]).extend(samples)
        return merged
    admitted=normalized(admitted)
    evidence=normalized(evidence)
    raise_g=previous.get('grip_curve_raise_g',0.)
    if raise_g and any(name.startswith('outside_grip/') and any(
            value<grip_g(float(name.partition('/')[2]),previous) for value in samples)
            for name,samples in admitted.items()):
        # A failed whole-curve trial withdraws its accumulated increase.
        values['grip_curve_raise_g']=0.
    previous['grip_curve_raise_g']=0.  # Fit stored measurements independently of the trial.
    points = dict(previous.get('grip_limit_curve', []))
    caps = dict(previous.get('outside_grip_ceilings', {}))
    observations = dict(previous.get('grip_limit_observations', {}))
    clean = set()
    restricted = {}
    rear = {}
    for name, samples in admitted.items():
        kind, _, bucket = name.partition('/')
        if kind == 'outside_grip':
            restricted[bucket] = samples
        elif kind == 'rear_grip' and len(evidence[name]) >= 4:
            rear[bucket] = samples
        elif kind in ('limit_grip', 'tested_grip') and len(evidence[name]) >= 4:
            clean.add(bucket)

    def anchor(bucket, value):
        speed = float(bucket)
        # Preserve neighbouring unmeasured speeds when inserting a new point.
        # Existing measured points retain their own independent values.
        if speed not in points:
            for v in (max(0., speed-GRIP_SPEED_STEP), min(MAX_OBSERVATION_SPEED, speed+GRIP_SPEED_STEP)):
                v=grip_speed_bucket(v)
                points.setdefault(v, grip_g(v, previous))
        points[speed] = clip(value, .35, MAX_GRIP_G)

    for bucket in clean - restricted.keys():
        point = values.get('grip_limit_observations', {}).get(bucket)
        if point:
            anchor(bucket, point['observed_g'])
            observations[bucket] = dict(point)
            caps.pop(bucket, None)

    # Rear saturation can demonstrate extra capacity during rotation. Front
    # evidence has priority when both axles contribute at this speed.
    for bucket in rear.keys() - clean - restricted.keys():
        measured = median(rear[bucket])
        if bucket not in caps and measured > grip_g(float(bucket),previous):
            anchor(bucket,measured)
            observations[bucket] = {'observed_g': measured,
                                   'windows':len(evidence['rear_grip/'+bucket])}

    for bucket, samples in restricted.items():
        current = min(grip_g(float(bucket), previous), caps.get(bucket, float('inf')))
        lower = [g for g in samples if g < current]
        if not lower:
            continue
        # Each admitted failure already spans a sustained front-limit window
        # and survives the delayed impact check. Do not require repeated visits
        # to a narrow speed bin before correcting an unsafe starting estimate.
        measured = median(lower)
        anchor(bucket, measured)
        caps[bucket] = measured
        observations[bucket] = {'observed_g': measured,
                               'windows': len(evidence['outside_grip/'+bucket]),
                               'front_confirmed': True}

    values['grip_limit_observations'] = observations
    values['outside_grip_ceilings'] = caps
    values['grip_limit_curve'] = [[v, points[v]] for v in sorted(points)]
    if points:
        values['grip_limit_fit'] = 'parabolic'
        normalize_grip_values(values)
