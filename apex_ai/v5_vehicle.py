"""Per-configuration vehicle dynamics and saved generation history."""
from __future__ import annotations
from copy import deepcopy
from datetime import datetime,timezone
from pathlib import Path
import csv,json,math,os,tempfile,shutil,re,time
import numpy as np
from .paths import DATA
from .v5_live_response import clean_response_data, RETIRED_VALUES
from .v5_profile_compat import physics_profile
from .v5_online_limits import apply_limits, read_limits
from .v5_grip import STARTING_GRIP_G,apply_starting_grip,starting_grip_g,fit_corner_grip

PERSISTENT_VEHICLES=DATA/'vehicles'
VEHICLES=Path(os.environ.get('APEX_WORKING_VEHICLES',PERSISTENT_VEHICLES))
PARAMETERS=('Grp','Dwf','Trc','Bal','Yst','Ltr','Pwr','Drg','Shf')
BASE={'Grp':STARTING_GRIP_G,'Dwf':0.,'Trc':.65,'Brk':.80,'Rsp':.70,'Lag':.09,'Bal':0.,'Yst':.65,
      'Ltr':0.,'Pwr':0.,'Drg':0.,'Shf':0.,'steering_polarity':-1.}


def vehicle_key(ordinal,pi,drivetrain=None):
    key=f'car_{int(ordinal)}_pi_{int(pi)}'
    if drivetrain is not None:key+=f'_dt_{int(drivetrain)}'
    return key


def vehicle_dir(ordinal,pi,drivetrain=None):
    return VEHICLES/vehicle_key(ordinal,pi,drivetrain)


def utc_now():return datetime.now(timezone.utc).isoformat(timespec='seconds')


def atomic_json(path,obj,*,compact=False):
    path=Path(path);path.parent.mkdir(parents=True,exist_ok=True)
    fd,tmp=tempfile.mkstemp(prefix='.apex_write_',dir=path.parent)
    try:
        with os.fdopen(fd,'w',encoding='utf-8') as f:
            if compact:
                f.write(json.dumps(obj,separators=(',',':'),allow_nan=False))
            else:
                json.dump(obj,f,indent=2,allow_nan=False)
            f.write('\n')
        for attempt in range(4):
            try:
                os.replace(tmp,path)
                break
            except PermissionError:
                if attempt==3:raise
                time.sleep(.01*(2**attempt))
    finally:
        if os.path.exists(tmp):os.unlink(tmp)


def driving_defaults(pi,drivetrain):
    """Start grip from PI while retaining separate drivetrain defaults."""
    values=BASE.copy()
    values["Grp"]=starting_grip_g(pi)
    traction_grip=.90
    if 1<=pi<=999:
        # PI is a broad performance indicator, not a tyre or aero measurement.
        # Interpolate to avoid a step when one upgrade crosses a class boundary.
        traction_grip=float(np.interp(pi,[100,500,700,900,999],[.75,.90,1.10,1.40,1.60]))
    driven_fraction={0:.48,1:.56,2:.74}.get(drivetrain)
    if driven_fraction is not None:
        values['Trc']=round(traction_grip*driven_fraction,3)
    return values


def starting_values(pi,drivetrain):
    return clean_response_data(driving_defaults(pi,drivetrain))


def driving_profile(profile,reference):
    """Build reference-only driving parameters without changing historical saves."""
    original=profile['values'].get('anna_baseline') or profile['values'].get('speed_reconstruction_reference') or {}
    profile=deepcopy({**profile,'values':{k:v for k,v in profile['values'].items() if k!='anna_baseline'}})
    values=profile['values']
    # Keep the car's own single-lap evidence when another car supplies track
    # geometry. This is transient drive context, never a learned profile write.
    source=reference if reference.get('vehicle')==profile.get('key') else original
    if source.get('vehicle')==profile.get('key'):
        values['speed_reconstruction_reference']=deepcopy(source)
        values['anna_baseline']=deepcopy(source)
        from .v5_shift import reference_shift_ranges
        values['reference_shift_ranges']=reference_shift_ranges(source['reference_file'])
        if values['reference_shift_ranges']['vehicle']!=profile['key']:
            raise ValueError('Reference gear speed ranges belong to another vehicle.')
    else:
        values.pop('speed_reconstruction_reference',None)
        values.pop('reference_shift_ranges',None)
    if reference.get('vehicle')==profile.get('key') and reference.get('grip_values'):
        values['anna_baseline']=deepcopy(reference)
        values['lap_speed_trial_mode']=True
    # Reference grip is fixed. Retain old saves on disk, but do not apply any
    # Apex-derived reductions, discovery, speed trials or grip curve overlays.
    for name in ('Grp','Dwf','grip_curve','grip_limit_curve','grip_limit_fit',
                 'reference_grip_bin_kmh','reference_grip_statistic',
                 'corner_grip_reduction_pct','corner_grip_1kmh_pct','_corner_grip_fit',
                 'grip_limit_observations','outside_grip_ceilings','online_grip_ceilings',
                 'grip_discovery','grip_curve_raise_g','mini_sector_grip','mini_sector_speed',
                 'lap_speed_offset_kmh','grip_observe_only','grip_learning_lock','observed_grip_values'):
        values.pop(name,None)
    if source.get('vehicle')==profile.get('key'):
        values.update(deepcopy(source.get('grip_values',{})))
    defaults=driving_defaults(profile.get('pi',0),profile.get('drivetrain'))
    for name in ('Grp','Dwf','Trc'):
        values.setdefault(name,defaults[name])
    return profile


def load_profile(ordinal,pi,drivetrain=None,*,include_learning=True):
    dest=vehicle_dir(ordinal,pi,drivetrain)
    path=dest/'profile.json'
    legacy=False
    if not (dest/'profile.json').is_file() and drivetrain is not None:
        old=vehicle_dir(ordinal,pi,None)
        if (old/'profile.json').is_file():
            path=old/'profile.json'
            legacy=True
    try:
        raw=physics_profile(json.loads(path.read_text(encoding='utf8')))
    except (OSError,ValueError):raw={}
    if legacy and raw.get('drivetrain')!=drivetrain:raw={}
    defaults=starting_values(pi,drivetrain)
    values={**defaults,**raw.get('values',{})}
    anna=deepcopy(raw.get('values',{}).get('anna_baseline')) if raw.get('values',{}).get('anna_baseline') else None
    for k,v in list(values.items()):
        try:
            values[k]=float(v)
            if not math.isfinite(values[k]):raise ValueError()
        except (ValueError,TypeError):
            if k in defaults:values[k]=defaults[k]
            else:values.pop(k)
    if anna:values['anna_baseline']=anna
    values['grip_curve']=raw.get('grip_curve',{})
    if (not raw or raw.get('reset_to_defaults')) and drivetrain in (0,1,2):
        values['provisional_traction']=True
    profile={'key':vehicle_key(ordinal,pi,drivetrain),'ordinal':int(ordinal),'pi':int(pi),
        'drivetrain':drivetrain,'values':values,'confidence':raw.get('confidence',{}),
        'generation':int(raw.get('generation',0)),'trained_at':raw.get('trained_at'),
        'laps':int(raw.get('laps',0)),'samples':int(raw.get('samples',0)),
        'shift':raw.get('shift',{}),
        'reset_to_defaults':not raw or raw.get('reset_to_defaults',False),
        'summary':'Reference speed baseline · gearing and power learning',
        'file':str(path if raw else dest/'profile.json')}
    if include_learning and drivetrain in (0,1,2):
        try:profile=apply_limits(profile,read_limits(dest,profile['key']))
        except (OSError,ValueError,KeyError,TypeError):pass
    profile['values'].pop('grip_discovery',None)
    profile['values'].pop('mini_sector_grip',None)
    return clean_response_data(profile)


def _num(row,*keys,default=0.):
    for k in keys:
        try:
            value=float(row[k])
            if math.isfinite(value):return value
        except (KeyError,ValueError,TypeError,OverflowError):pass
    return default


def load_lap(path):
    with Path(path).open(encoding='utf-8-sig',newline='') as f:
        rows=list(csv.DictReader(f))
    if len(rows)<90:return []
    output=[]
    for r in rows:
        old='pos_x' not in r
        speed=_num(r,'speed_mps',default=_num(r,'speed_kmh')/3.6)
        rpm=_num(r,'rpm');maxrpm=max(1000.,_num(r,'max_rpm',default=8000.))
        t=_num(r,'cur_lap_time','lap_t')
        steer=_num(r,'steering_input',default=_num(r,'steer') if old else _num(r,'steer')/127.)
        gas=_num(r,'throttle_input',default=_num(r,'throttle') if old else _num(r,'accel')/255.)
        brk=_num(r,'brake_input',default=_num(r,'brake') if old else _num(r,'brake')/255.)
        yaw=_num(r,'angvel_y',default=float('nan'))
        wheel_slip={wheel:_num(r,'slip_ratio_'+wheel,default=float('nan'))
                    for wheel in ('fl','fr','rl','rr')}
        wheel_slip={wheel:value if math.isfinite(value) else None
                    for wheel,value in wheel_slip.items()}
        angles=[abs(_num(r,'slip_angle_'+wheel,default=float('nan'))) for wheel in ('fl','fr','rl','rr')]
        axle_slip=[(left+right)*.5 for left,right in (angles[:2],angles[2:])
                   if math.isfinite(left) and math.isfinite(right)]
        row={'t':t,'speed':speed,'rpm':rpm,'maxrpm':maxrpm,'gear':int(_num(r,'gear')),
            'max_axle_lateral_slip':max(axle_slip,default=None),
            'steer':max(-1.,min(1.,steer)),'gas':max(0.,min(1.,gas)),
            'brake':max(0.,min(1.,brk)),'yaw':yaw,'angle':_num(r,'yaw'),
            'lat':_num(r,'ax',default=_num(r,'lat_g')*9.80665)/9.80665,
            'long':_num(r,'az',default=_num(r,'long_g')*9.80665)/9.80665,
            'slip':max(abs(_num(r,k)) for k in ('combined_slip_fl','combined_slip_fr','combined_slip_rl','combined_slip_rr')),
            'slip_ratio_by_wheel':wheel_slip,
            'front_slip':max(abs(_num(r,k)) for k in ('combined_slip_fl','combined_slip_fr')),
            'rear_slip':max(abs(_num(r,k)) for k in ('combined_slip_rl','combined_slip_rr')),
            'front_slip_angle':(_num(r,'slip_angle_fl')+_num(r,'slip_angle_fr'))*.5,
            'rear_slip_angle':(_num(r,'slip_angle_rl')+_num(r,'slip_angle_rr'))*.5,
            'susp':(_num(r,'susp_fl')+_num(r,'susp_rl')-_num(r,'susp_fr')-_num(r,'susp_rr'))*.5,
            'power':_num(r,'engine_power_w'),'torque':_num(r,'engine_torque_nm'),
            'vx':_num(r,'vel_x'),'vz':_num(r,'vel_z'),
            'dt':int(_num(r,'drivetrain'))}
        if row['t']>=0 and 0<=speed<=200 and row['rpm']>=0:output.append(row)
    if len(output)<90:return []
    times=np.asarray([r['t'] for r in output])
    angles=np.unwrap(np.asarray([r['angle'] for r in output]))
    dr=np.gradient(angles,np.maximum.accumulate(times+np.arange(len(times))*1e-5))
    for i,r in enumerate(output):
        if not math.isfinite(r['yaw']):r['yaw']=float(np.clip(dr[i],-12,12))
    # Collision spike filter: acceleration impulse or discontinuous speed.
    for i,r in enumerate(output):
        previous=output[max(0,i-1)]
        dt=max(.001,r['t']-previous['t'])
        sudden=(abs(r['lat']-previous['lat'])>1.9 or abs(r['long']-previous['long'])>1.9)
        r['impact']=(r['lat']**2+r['long']**2)**.5>4.0 or sudden or (i>0 and dt<.12 and abs(r['speed']-previous['speed'])>6.)
    # Discard +-0.3s around suspected collision impulses.
    bad_times=np.asarray(sorted(r['t'] for r in output if r['impact']),dtype=float)
    if len(bad_times):
        for r in output:
            j=int(np.searchsorted(bad_times,r['t']))
            if ((j<len(bad_times) and abs(r['t']-bad_times[j])<.30) or
                (j>0 and abs(r['t']-bad_times[j-1])<.30)):
                r['impact']=True
    return output


def save_generation_note(ordinal,entry,note):
    pi,_,drive=entry['configuration'].partition('_dt_')
    folder=vehicle_dir(ordinal,int(pi),int(drive) if drive else None)
    atomic_json(folder/f"generation_{int(entry['generation'])}_note.json",note)


def vehicle_history(ordinal):
    records=[]
    for folder in VEHICLES.glob(f'car_{int(ordinal)}_pi_*'):
        if not folder.is_dir():continue
        entries={}
        log=folder/'training_history.jsonl'
        if log.is_file():
            for line in log.read_text(encoding='utf8').splitlines():
                try:
                    entry=physics_profile(json.loads(line))
                    entries[int(entry['generation'])]=entry
                except (ValueError,TypeError,KeyError):continue
        try:
            current=physics_profile(json.loads((folder/'profile.json').read_text(encoding='utf8')))
            entries.setdefault(int(current['generation']),current)
        except (OSError,ValueError,KeyError):pass
        previous={}
        for generation,entry in sorted(entries.items()):
            values=entry.get('values',{})
            try:note=json.loads((folder/f'generation_{generation}_note.json').read_text(encoding='utf8'))
            except (OSError,ValueError):note=''
            records.append({**entry,'configuration':folder.name.split('_pi_',1)[1],
                            'previous_values':previous,'note':note if isinstance(note,str) else ''})
            previous=values
    return sorted(records,key=lambda r:(r.get('trained_at') or '',r['generation']),reverse=True)


def delete_vehicle_models(ordinal,entry=None,*,directory=None):
    root=(Path(directory) if directory is not None else VEHICLES).resolve()
    ordinal=int(ordinal)
    if entry is None:
        folders=[p for p in root.glob(f'car_{ordinal}_pi_*')
                 if re.fullmatch(fr'car_{ordinal}_pi_\d+(?:_dt_\d+)?',p.name)]
    else:
        pi,_,dt=entry['configuration'].partition('_dt_')
        folders=[root/vehicle_key(ordinal,int(pi),int(dt) if dt else None)]
    for folder in folders:
        if folder.resolve().parent!=root or folder.is_symlink() or folder.is_junction():
            raise ValueError('Unexpected vehicle directory')
    for folder in folders:
        if entry is None:
            if directory is None:
                match=re.fullmatch(r'car_(\d+)_pi_(\d+)_dt_([012])',folder.name)
                if match:
                    from .v5_grip_tunes import reset
                    reset(tuple(map(int,match.groups())))
            shutil.rmtree(folder)
            continue
        generation=int(entry['generation'])
        profile=folder/'profile.json'
        active=profile.exists() and json.loads(profile.read_text(encoding='utf8'))['generation']==generation
        history=folder/'training_history.jsonl'
        if history.exists():
            lines=history.read_text(encoding='utf8').splitlines()
            keep=[line for line in lines if line.strip() and json.loads(line)['generation']!=generation]
            if keep:
                with tempfile.NamedTemporaryFile(mode='w',encoding='utf8',dir=folder,delete=False) as f:
                    temp=Path(f.name)
                    f.write('\n'.join(keep)+'\n')
                try:os.replace(temp,history)
                finally:temp.unlink(missing_ok=True)
            else:history.unlink()
        if active:
            (folder/'response.pt').unlink(missing_ok=True)
            profile.unlink()
        (folder/f'generation_{generation}_note.json').unlink(missing_ok=True)
        if not any(folder.iterdir()):folder.rmdir()
    if directory is None and os.environ.get('APEX_WORKING_VEHICLES') and root!=PERSISTENT_VEHICLES.resolve():
        delete_vehicle_models(ordinal,entry,directory=PERSISTENT_VEHICLES)


def list_vehicles():
    if not VEHICLES.exists():return []
    result=[]
    for path in VEHICLES.glob('*/profile.json'):
        try:result.append(physics_profile(json.loads(path.read_text(encoding='utf8'))))
        except (OSError,ValueError):continue
    for path in VEHICLES.glob('*/online_limits.json'):
        match=re.fullmatch(r'car_(\d+)_pi_(\d+)_dt_([012])',path.parent.name)
        if match:
            profile=load_profile(*(int(v) for v in match.groups()))
            result=[p for p in result if p['key']!=profile['key']]
            result.append(profile)
    for log in VEHICLES.glob('*/training_history.jsonl'):
        match=re.fullmatch(r'car_(\d+)_pi_(\d+)(?:_dt_(\d+))?',log.parent.name)
        if match and not (log.parent/'profile.json').exists() and not (log.parent/'online_limits.json').exists():
            ordinal,pi,dt=match.groups()
            profile=load_profile(int(ordinal),int(pi),int(dt) if dt else None)
            result.append({**profile,'has_history':True})
    return sorted(result,key=lambda p:(p.get('trained_at') or ''),reverse=True)
