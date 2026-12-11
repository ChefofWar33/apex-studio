"""Reference recordings provide the Anna baseline for vehicle learning."""
from collections import defaultdict
from copy import deepcopy
import csv
import hashlib
import json
import math
from pathlib import Path
from statistics import median
from functools import lru_cache

import numpy as np

from . import v5_vehicle as vehicles
from .v5_control_types import G
from .v5_grip import canonical_speed


def at_lateral_limit(row):
    """Require normalized lateral tyre saturation and corroborating corner motion."""
    slip=row.get('max_axle_lateral_slip')
    if slip is None or slip<1. or row['speed']<3.:
        return False
    lateral=row['lat']
    turning=row['speed']*row['yaw']/G
    return (lateral*turning>0. and min(abs(lateral),abs(turning))>.35
            and abs(lateral-turning)<.25+.20*abs(lateral))


def reference_peak_grip(rows):
    curve={}
    for row in rows:
        if not at_lateral_limit(row):
            continue
        kmh=int(row['speed']*3.6+.5)
        key=str(canonical_speed(kmh/3.6))
        point=curve.setdefault(key,dict(observed_g=0.,samples=0,evidence='Peak lateral g at axle slip limit'))
        point['observed_g']=max(point['observed_g'],abs(row['lat']))
        point['samples']+=1
    return curve


def steering_grip_samples(rows):
    """Retain each frame's input/response relationship, including transients."""
    return [dict(time_s=r['t'],speed_kmh=r['speed']*3.6,steering_input=r['steer'],
                 lateral_g=r['lat'],at_lateral_limit=at_lateral_limit(r),longitudinal_g=r['long'],brake=r['brake'],
                 throttle=r['gas'],gear=r['gear'],rpm=r['rpm'],power_w=r['power'],torque_nm=r['torque'],
                 yaw_rate=r['yaw'],heading=r['angle'],
                 front_slip=r.get('front_slip'),rear_slip=r.get('rear_slip'),
                 front_slip_angle=r.get('front_slip_angle'),rear_slip_angle=r.get('rear_slip_angle')) for r in rows]


def steering_grip_surface(samples):
    """Observed maxima in 10 km/h × 5% signed input cells; empty cells stay empty."""
    groups=defaultdict(list)
    for sample in samples:
        speed=10*int(sample['speed_kmh']/10.+.5)
        steer=5*int(math.floor(sample['steering_input']*100./5.+.5))
        groups[(speed,steer)].append(sample)
    cells=[]
    for (speed,steer),group in sorted(groups.items()):
        peak=max(group,key=lambda r:abs(r['lateral_g']))
        gs=[abs(r['lateral_g']) for r in group]
        cells.append(dict(speed_kmh=speed,steering_percent=steer,frames=len(group),
                          max_lateral_g=max(gs),p95_lateral_g=float(np.percentile(gs,95)),
                          mean_lateral_g=float(np.mean(gs)),peak_time_s=peak['time_s'],
                          peak_speed_kmh=peak['speed_kmh'],peak_steering_percent=100.*peak['steering_input'],
                          peak_brake_percent=100.*peak['brake'],
                          peak_front_slip_angle=peak.get('front_slip_angle'),
                          peak_rear_slip_angle=peak.get('rear_slip_angle')))
    return dict(frames=len(samples),speed_step_kmh=10,steering_step_percent=5,cells=cells,
                min_speed_kmh=min(r['speed_kmh'] for r in samples),max_speed_kmh=max(r['speed_kmh'] for r in samples),
                max_front_slip_angle=max((abs(r['front_slip_angle']) for r in samples if r.get('front_slip_angle') is not None),default=0.),
                max_rear_slip_angle=max((abs(r['rear_slip_angle']) for r in samples if r.get('rear_slip_angle') is not None),default=0.),
                front_slip_frames=sum(abs(r.get('front_slip_angle') or 0.)>1. for r in samples),
                rear_slip_frames=sum(abs(r.get('rear_slip_angle') or 0.)>1. for r in samples),
                min_steering_percent=min(r['steering_input'] for r in samples)*100.,
                max_steering_percent=max(r['steering_input'] for r in samples)*100.,
                max_lateral_g=max(abs(r['lateral_g']) for r in samples))


def inspect_lap(path, car):
    path=Path(path).resolve()
    meta=json.loads(path.with_suffix('.json').read_text(encoding='utf8'))
    identity=tuple(meta.get(k) for k in ('car_ordinal','car_pi','drivetrain'))
    if identity!=tuple(car):
        raise ValueError('The reference lap must use this car ID, PI and drivetrain.')
    if not meta.get('complete') or not meta.get('valid') or meta.get('reasons'):
        raise ValueError('Choose a complete, valid reference lap without incidents.')
    if str(meta.get('source','')).upper() in ('APEX_AI','AI','NEURAL','AI_SELF'):
        raise ValueError('An Apex-driven lap cannot be used as a reference baseline.')
    if not (car[0]>0 and 0<car[1]<=999 and car[2] in (0,1,2)):
        raise ValueError('The recording needs a known car ID, PI and drivetrain.')
    with path.open(encoding='utf-8-sig',newline='') as stream:
        raw=list(csv.DictReader(stream))
    for row in raw:
        for key,expected in zip(('car_ordinal','car_pi','drivetrain'),car):
            if key in row and int(float(row[key]))!=expected:
                raise ValueError('The recording contains a vehicle change.')
    rows=vehicles.load_lap(path)
    if len(rows)<90:
        raise ValueError('The reference lap has insufficient vehicle telemetry.')
    times=np.asarray([r['t'] for r in rows])
    if np.any(np.diff(times)<=0.) or np.max(np.diff(times))>.5:
        raise ValueError('The reference lap contains a telemetry gap or restart.')
    if max(r['speed'] for r in rows)<5.:
        raise ValueError('The reference lap needs driving telemetry at speed.')
    return path,meta,rows


def _ratio_traction_ok(row,drivetrain):
    # Lateral cornering slip does not break the engine/road-speed relationship.
    # Reject longitudinal slip on the driven wheels, including braking slip.
    wheels={0:('fl','fr'),1:('rl','rr'),2:('fl','fr','rl','rr')}[drivetrain]
    values=[row.get('slip_ratio_by_wheel',{}).get(wheel) for wheel in wheels]
    if any(value is None for value in values):
        # Older recordings lack separate longitudinal slip. Keep their previous
        # conservative qualification rather than treating unknown slip as zero.
        return row['slip']<.3
    return max(abs(value) for value in values)<.3


def build_baseline(path,car):
    path,meta,rows=inspect_lap(path,car)
    curve=reference_peak_grip(rows)
    brakes=defaultdict(list)
    ratios=defaultdict(list);powers=defaultdict(list)
    decel=[]
    speeds=np.asarray([r['speed'] for r in rows])
    times=np.asarray([r['t'] for r in rows])
    rates=np.gradient(speeds,times)/G
    # Distinct 100 ms windows establish response without weighting high packet
    # rates more heavily. Large genuine g loads remain eligible.
    windows=defaultdict(list)
    for i,row in enumerate(rows):windows[int(row['t']*10)].append((row,float(rates[i])))
    for window in windows.values():
        if window[-1][0]['t']-window[0][0]['t']<.05:continue
        sample=[r for r,_ in window]
        if min(r['speed'] for r in sample)<3.:continue
        if any(abs(rate)>12. for _,rate in window):continue
        lateral=median(abs(r['lat']) for r in sample)
        longitudinal=median(r['long'] for r in sample)
        rate=median(a for _,a in window)
        pedal=median(r['brake'] for r in sample)
        if (pedal>.1 and max(r['gas'] for r in sample)<.02 and rate<-.2 and longitudinal<-.2
                and abs(rate-longitudinal)<.3 and max(r['brake'] for r in sample)-min(r['brake'] for r in sample)<.1):
            band='straight' if lateral<.45 else 'loaded'
            brakes[(band,round(pedal,1))].append(min(-rate,-longitudinal)*G)
            if min(r['brake'] for r in sample)>=.94:decel.append(min(-rate,-longitudinal))
        gear=sample[0]['gear']
        if (1<=gear<=10 and all(r['gear']==gear and r['rpm']>700.
                               and _ratio_traction_ok(r,car[2]) for r in sample)):
            values=[r['rpm']/r['speed'] for r in sample]
            if max(values)<min(values)*1.035:ratios[str(gear)].append(median(values))
    for row in rows:
        if row['gas']>=.98 and row['brake']<=.02 and row['power']>0. and row['rpm']>700.:
            powers[str(round(row['rpm']))].append(row['power'])
    values=vehicles.starting_values(car[1],car[2])
    low=sorted(curve,key=float)[:max(1,len(curve)//3)]
    starting=round(median(curve[k]['observed_g'] for k in low),5) if low else 2.
    values.update(Grp=starting,Dwf=0.,grip_curve=curve,grip_limit_fit='parabolic',reference_grip_bin_kmh=1,reference_grip_statistic='peak_lateral_limit',
                  observed_max_speed_mps=max(speeds))
    measured=['grip'] if curve else []
    provisional=['Lag','Bal','Yst','Ltr','Drg']
    # Keep a reference-only planning capacity, never a learned vehicle value
    # or a pressure map. Live pressure follows this frame's measured response.
    braking_g=(round(median(decel[-32:]),5) if decel else
               round(max(median(v[-32:]) for v in brakes.values())/G,5) if brakes else .9)
    shift=dict(rpm_per_mps_by_gear={k:round(median(v[-32:]),5) for k,v in ratios.items()},
               power_w_by_rpm={k:float(max(v)) for k,v in powers.items()},
               power_sample_mode='max_rpm',learning_gears=True)
    # Reaching a recorded RPM does not establish the limiter. The existing live
    # limiter detector continues to supply that value.
    if powers:values['Pwr']=max(shift['power_w_by_rpm'].values());measured.append('Pwr')
    else:provisional.append('Pwr')
    descriptor=dict(schema=1,reference_file=str(path),reference_id=meta.get('id',path.stem),
                    sha256=hashlib.sha256(path.read_bytes()).hexdigest(),vehicle=vehicles.vehicle_key(*car),
                    created=vehicles.utc_now(),lap_time_s=meta['elapsed'],measured=measured,
                    provisional=provisional+['rev limiter'],grip_values=deepcopy({k:values[k] for k in ('Grp','Dwf','grip_curve','grip_limit_fit','reference_grip_bin_kmh','reference_grip_statistic')}),
                    braking_g=braking_g)
    descriptor['steering_grip']=steering_grip_surface(steering_grip_samples(rows))
    values['anna_baseline']=descriptor
    values=vehicles.clean_response_data(values)
    baseline=dict(values=values,shift=shift,confidence={k:.25 for k in measured if k!='grip'},generation=0,
                  trained_at=descriptor['created'],laps=1,samples=len(rows),
                  summary=f"Reference baseline · {meta['elapsed']:.3f} s · gearing and power learning")
    profile=dict(key=descriptor['vehicle'],ordinal=car[0],pi=car[1],drivetrain=car[2],reset_to_defaults=False,**baseline)
    return dict(vehicle=profile['key'],profile=profile,limits=_baseline_limits(profile),history={}),meta


def _baseline_limits(profile):
    baseline={k:profile[k] for k in ('values','shift','confidence','generation','trained_at','laps','samples','summary')}
    return dict(schema=1,vehicle=profile['key'],revision=0,windows=0,updated=vehicles.utc_now(),
                observations={},candidates={},capacity_estimates={},learning_baseline=baseline,
                published=dict(values=profile['values'],shift=profile['shift']))


def initialize(path,car):
    from .v5_vehicle_saves import _restore
    entry,meta=build_baseline(path,car)
    profile=_restore(car,entry)
    meta['anna_baseline']=entry['profile']['values']['anna_baseline']
    vehicles.atomic_json(Path(path).with_suffix('.json'),meta)
    return profile


def ensure_reference_baseline(path,car,*,force=False):
    """Seed an unlearned vehicle once. Only an explicit reset replaces its seed."""
    from .v5_online_limits import read_limits,writer_lock
    source=reference_profile(path)
    if source['key']!=vehicles.vehicle_key(*car):
        raise ValueError('Reference measurements belong to a different vehicle configuration')
    if force:return initialize(path,car)
    folder=vehicles.vehicle_dir(*car)
    with writer_lock(folder):
        current=vehicles.load_profile(*car)
        previous=current['values'].get('anna_baseline') or {}
        if previous:
            descriptor=source['values']['anna_baseline']
            if any(previous.get(k)!=descriptor.get(k) for k in ('sha256','reference_id')):
                return current
            return _initialize_missing_ratios(folder,car,current,source)
        # Earlier cars can have power, gearing or corner evidence without an
        # Anna seed. Their percentages were learned against the vehicle prior.
        measured=any(current.get(k) for k in ('learning_revision','learning_windows','generation','samples',
                                              'laps','trained_at','confidence','shift'))
        adjusted=any(current['values'].get(k) for k in ('corner_grip_reduction_pct','corner_grip_1kmh_pct'))
        if not current.get('reset_to_defaults') or measured or adjusted:
            return current
        document=read_limits(folder,current['key'])
        if any(document.get(k) for k in ('observations','candidates','capacity_estimates','powertrain_samples')):
            return current
        # Hold the same lock used to commit measurements, so a concurrent
        # first drive cannot overwrite an already seeded or measured car.
        limits_path=folder/'online_limits.json'
        vehicles.atomic_json(limits_path,_baseline_limits(source))
        try:
            vehicles.atomic_json(folder/'profile.json',source)
        except OSError:
            if document:vehicles.atomic_json(limits_path,document)
            else:limits_path.unlink(missing_ok=True)
            raise
        return vehicles.load_profile(*car)


def _initialize_missing_ratios(folder,car,current,source):
    """Repair missing ratios from the original seed while holding its writer lock."""
    from .v5_online_limits import read_limits
    reference=source['shift'].get('rpm_per_mps_by_gear',{})
    known=current.get('shift',{}).get('rpm_per_mps_by_gear',{})
    missing={gear:ratio for gear,ratio in reference.items() if gear not in known}
    if not missing:return current
    profile_path=folder/'profile.json'
    try:base=json.loads(profile_path.read_bytes())
    except FileNotFoundError:base=vehicles.load_profile(*car,include_learning=False)
    base.setdefault('shift',{}).setdefault('rpm_per_mps_by_gear',{}).update(missing)
    doc=read_limits(folder,current['key'])
    if doc:
        doc.setdefault('published',{}).setdefault('shift',{})['rpm_per_mps_by_gear']={**known,**missing}
        if 'learning_baseline' in doc:
            doc['learning_baseline'].setdefault('shift',{}).setdefault('rpm_per_mps_by_gear',{}).update(missing)
        vehicles.atomic_json(folder/'online_limits.json',doc)
    vehicles.atomic_json(profile_path,base)
    return vehicles.load_profile(*car)


@lru_cache(maxsize=32)
def _reference_record(path,mtime,size,metadata_mtime):
    meta=json.loads(Path(path).with_suffix('.json').read_text(encoding='utf8'))
    car=tuple(meta.get(k) for k in ('car_ordinal','car_pi','drivetrain'))
    entry,_=build_baseline(path,car)
    return entry['profile']


def reference_descriptor(path):
    return reference_profile(path)['values']['anna_baseline']


def reference_profile(path):
    path=Path(path).resolve()
    stamp=path.stat()
    return deepcopy(_reference_record(str(path),stamp.st_mtime_ns,stamp.st_size,
                                          path.with_suffix('.json').stat().st_mtime_ns))


@lru_cache(maxsize=8)
def _reference_frames(path,mtime,size,metadata_mtime):
    meta=json.loads(Path(path).with_suffix('.json').read_text(encoding='utf8'))
    car=tuple(meta.get(k) for k in ('car_ordinal','car_pi','drivetrain'))
    _,_,rows=inspect_lap(path,car)
    return steering_grip_samples(rows)


def reference_frames(path):
    path=Path(path).resolve()
    stamp=path.stat()
    return deepcopy(_reference_frames(str(path),stamp.st_mtime_ns,stamp.st_size,
                                     path.with_suffix('.json').stat().st_mtime_ns))
