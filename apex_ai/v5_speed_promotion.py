"""Position-aligned speeds from one complete clean lap; no geometry or gear changes."""
import csv
import math
from pathlib import Path
import numpy as np


def baseline_generation(profile):
    return (profile.get('values',{}).get('_mini_sector_speed_percent') or {}).get('baseline_generation',0)


def may_adopt_profile(active,candidate,initial,crossed_start):
    def identity(profile):
        values=profile.get('values',{});pedals=values.get('_pedal_corrections') or {}
        return (baseline_generation(profile),(values.get('_promoted_speed_profile') or {}).get('record_id',''),
                values.get('_reference_speed_tracking',False),pedals.get('key'),pedals.get('revision',0))
    return initial or identity(active)==identity(candidate) or crossed_start


def build_speed_profile(file,meta,gates,vehicle,source_generation=0,source_record_id=''):
    """Read saved telemetry on the event worker, with strict source/coverage checks."""
    if not meta.get('valid') or not meta.get('complete') or meta.get('reasons') or meta.get('incident_stations'):
        raise ValueError('Speed promotion requires a complete clean lap')
    if vehicle!=f"car_{meta['car_ordinal']}_pi_{meta['car_pi']}_dt_{meta['drivetrain']}":
        raise ValueError('Speed promotion vehicle mismatch')
    file=Path(file)
    if file.stem!=meta['id']:raise ValueError('Speed promotion recording mismatch')
    elapsed=float(meta['elapsed']);length=float(gates[-1]);times=[];stations=[];speeds=[]
    if not math.isfinite(elapsed) or elapsed<=0.:raise ValueError('Invalid promoted lap duration')
    with file.open(encoding='utf-8-sig',newline='') as stream:
        for row in csv.DictReader(stream):
            t=float(row['lap_t']);s=float(row['reference_progress_m']);v=float(row['speed_mps'])
            if not all(map(math.isfinite,(t,s,v))) or not 0.<=v<=200.:raise ValueError('Invalid recorded speed')
            if row.get('command_state')!='APEX5':raise ValueError('Interrupted control in promoted lap')
            if tuple(int(float(row[k])) for k in ('car_ordinal','car_pi','drivetrain'))!=(meta['car_ordinal'],meta['car_pi'],meta['drivetrain']):
                raise ValueError('Vehicle changed during promoted lap')
            # The final recorder sample can wrap into the next lap. Use it only
            # as the finish endpoint, never as evidence of a mixed first mini.
            finish=bool(stations and stations[-1]>length-10. and s<10. and abs(t-times[0]-elapsed)<.025)
            if finish:s=length
            elif int(float(row.get('speed_baseline_generation') or 0))!=source_generation:
                raise ValueError('Mixed speed baselines in promoted lap')
            elif (row.get('speed_baseline_record_id') or '')!=source_record_id:
                raise ValueError('Mixed speed profile records in promoted lap')
            if times and (not 0.<t-times[-1]<=.100 or s<stations[-1]-2.):raise ValueError('Telemetry gap or reset in promoted lap')
            times.append(t)
            if not stations or s>stations[-1]:stations.append(s);speeds.append(v)
    if (len(stations)<3 or not 0.<=times[0]<=.100 or stations[0]>10. or length-stations[-1]>10.
            or abs(times[-1]-times[0]-elapsed)>.025):raise ValueError('Incomplete promoted speed coverage')
    axis=np.r_[np.arange(0.,length,1.),length]
    values=np.interp(axis,stations,speeds)
    return dict(record_id=meta['id'],lap=meta['lap_no'],lap_ms=round(elapsed*1000),vehicle=vehicle,
                stations=axis.tolist(),speed_mps=values.tolist(),length_m=length,
                margin_signature=meta.get('margin_signature'),source_generation=source_generation,
                source_record_id=source_record_id)


def validate_speed_profile(profile,gates,vehicle=None):
    if profile is None:return
    axis=profile['stations'];speed=profile['speed_mps']
    if (len(axis)<3 or len(axis)!=len(speed) or axis[0]!=0. or abs(axis[-1]-gates[-1])>1e-6
            or any(not math.isfinite(v) for v in (*axis,*speed)) or any(b<=a for a,b in zip(axis,axis[1:]))
            or any(not 0.<=v<=200. for v in speed) or profile['lap_ms']<=0
            or (vehicle is not None and profile['vehicle']!=vehicle)):
        raise ValueError('Invalid saved speed profile')
