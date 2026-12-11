"""Temporary live learning and explicit, named vehicle calibrations."""
from contextlib import contextmanager
from copy import deepcopy
from pathlib import Path
import json
import os
import re
import shutil
import tempfile
import uuid

from . import v5_vehicle as vehicles, v5_grip_validation as validation
from .v5_online_limits import writer_lock, read_limits
from .v5_live_response import clean_response_data, cleanup_response_storage
from .v5_wheel_slip import VEHICLE_FILE as WHEEL_SLIP_FILE, read_vehicle_evidence


def saved_directory(car):
    return vehicles.PERSISTENT_VEHICLES/vehicles.vehicle_key(*car)/'saved_values'


def saved_values(car):
    rows=[]
    for path in saved_directory(car).glob('*.json'):
        try:
            entry=json.loads(path.read_bytes())
            if entry['vehicle']!=vehicles.vehicle_key(*car):continue
            rows.append({k:entry[k] for k in ('id','name','saved','vehicle')})
        except (OSError,ValueError,KeyError,TypeError):
            continue
    return sorted(rows,key=lambda row:row['saved'],reverse=True)


def _saved_path(car,identifier):
    if not re.fullmatch(r'[a-f0-9]{32}',identifier):
        raise ValueError('Invalid saved values selection')
    return saved_directory(car)/(identifier+'.json')


def _legacy_grip_seed(profile):
    seed=profile.get('values',{}).get('anna_baseline') or {}
    grip=seed.get('grip_values') or {}
    return bool(grip and seed.get('sha256') and seed.get('reference_id')
                and grip.get('reference_grip_statistic')!='peak_lateral_limit'
                and not seed.get('grip_seed_frozen'))


def _freeze_legacy_grip(profile,document):
    """Keep the curve a legacy car used on its original recording before track transfer."""
    from .v5_anna_baseline import reference_descriptor
    base=document.get('learning_baseline') or {}
    records=(base,profile,document.get('published') or {})
    source=next((r['values']['anna_baseline'] for r in records if _legacy_grip_seed(r)),None)
    if source is None or source.get('vehicle')!=profile.get('key'):
        return False
    identity=(source['vehicle'],source['reference_id'],source['sha256'])
    replacement=None
    try:
        original=reference_descriptor(source['reference_file'])
        if tuple(original.get(k) for k in ('vehicle','reference_id','sha256'))==identity:
            replacement=original['grip_values']
    except (OSError,ValueError,KeyError,TypeError):
        pass  # A missing or replaced original leaves its embedded grip seed in force.
    for record in records:
        seed=record.get('values',{}).get('anna_baseline') or {}
        if tuple(seed.get(k) for k in ('vehicle','reference_id','sha256'))==identity:
            if replacement is not None:
                seed['grip_values']=deepcopy(replacement)
            seed['grip_seed_frozen']=True
    return True


def _freeze_working_grip(root):
    for path in root.glob('*/profile.json'):
        try:
            if not _legacy_grip_seed(json.loads(path.read_bytes())):continue
            with writer_lock(path.parent):
                profile=json.loads(path.read_bytes())
                limits_path=path.parent/'online_limits.json'
                document=json.loads(limits_path.read_bytes()) if limits_path.is_file() else {}
                if _freeze_legacy_grip(profile,document):
                    if document:vehicles.atomic_json(limits_path,document,compact=True)
                    vehicles.atomic_json(path,profile)
        except (ValueError,KeyError,TypeError):
            continue


def _restore(car,entry):
    if entry.get('vehicle')!=vehicles.vehicle_key(*car):
        raise ValueError('Saved values belong to a different vehicle configuration')
    if not isinstance(entry.get('profile'),dict) or not isinstance(entry.get('limits'),dict):
        raise ValueError('Saved vehicle values are incomplete')
    entry=clean_response_data(entry)
    folder=vehicles.vehicle_dir(*car)
    profile=deepcopy(entry['profile'])
    document=deepcopy(entry['limits'])
    if profile.get('key')!=entry['vehicle'] or document.get('vehicle')!=entry['vehicle']:
        raise ValueError('Saved values have inconsistent vehicle identities')
    if not all(isinstance(profile.get(key),dict) for key in ('values','shift','confidence')):
        raise ValueError('Saved vehicle values are incomplete')
    history=entry.get('history',{})
    if any(not re.fullmatch(r'\d{8}\.json',name) for name in history):
        raise ValueError('Invalid learning history')
    _freeze_legacy_grip(profile,document)
    # A full baseline in the limits document commits a consistent calibration
    # even if replacing the legacy profile or cleaning history is interrupted.
    with writer_lock(folder):
        mini=entry.get('mini_sector_speed_learning')
        if isinstance(mini,dict) and mini.get('schema')==1 and isinstance(mini.get('contexts'),dict):
            from . import settings
            token=settings.load().get('mini_sector_speed_reset',0)
            mini=deepcopy(mini);contexts={}
            for key,state in mini['contexts'].items():
                if not isinstance(key,str) or not isinstance(state,dict):continue
                stem=key.rsplit('_',1)[0]
                if not re.fullmatch('[a-f0-9]{64}',stem):continue
                key=stem+'_'+str(token);state['key']=key;contexts[key]=state
            mini['contexts']=contexts
            vehicles.atomic_json(folder/'mini_sector_speed_learning.json',mini)
        else:(folder/'mini_sector_speed_learning.json').unlink(missing_ok=True)
        if entry.get('wheel_slip_calibration'):
            vehicles.atomic_json(folder/WHEEL_SLIP_FILE,entry['wheel_slip_calibration'])
        else:
            (folder/WHEEL_SLIP_FILE).unlink(missing_ok=True)
        vehicles.atomic_json(folder/validation.FILE,entry.get('grip_validation',[]))
        vehicles.atomic_json(folder/'online_limits.json',document)
        vehicles.atomic_json(folder/'profile.json',profile)
        (folder/'grip_discovery.json').unlink(missing_ok=True)
        discovery=profile['values'].get('grip_discovery')
        if discovery:vehicles.atomic_json(folder/'grip_discovery.json',discovery)
        for path in folder.glob('*.jsonl'):path.unlink()
        for path in folder.glob('generation_*_note.json'):path.unlink()
        (folder/'response.pt').unlink(missing_ok=True)
        directory=folder/'learning_history'
        for path in directory.glob('*.json'):path.unlink()
        for name,row in history.items():vehicles.atomic_json(directory/name,row)
    return vehicles.load_profile(*car)


def _snapshot(car):
    folder=vehicles.vehicle_dir(*car)
    with writer_lock(folder):
        current=vehicles.load_profile(*car)
        profile={**current,'reset_to_defaults':not current['generation']}
        document=read_limits(folder,current['key'])
        document={**document,'schema':1,'vehicle':current['key'],
                  'revision':current.get('learning_revision',0),
                  'windows':current.get('learning_windows',0),
                  'updated':current.get('learning_updated') or vehicles.utc_now(),
                  'observations':document.get('observations',{}),
                  'learning_baseline':{k:deepcopy(current[k]) for k in
                       ('values','shift','confidence','generation','trained_at','laps','samples','summary')},
                  'published':{k:deepcopy(current[k]) for k in ('values','shift')}}
        history={path.name:json.loads(path.read_bytes()) for path in (folder/'learning_history').glob('*.json')}
        errors=validation.read_errors(folder)
        wheel_slip=read_vehicle_evidence(folder)
        try:mini=json.loads((folder/'mini_sector_speed_learning.json').read_bytes())
        except (OSError,ValueError):mini={}
    return dict(grip_validation=errors,vehicle=current['key'],profile=profile,limits=document,history=history,
                wheel_slip_calibration=wheel_slip,mini_sector_speed_learning=mini)


def save_values(car,name):
    name=name.strip()
    if not name:raise ValueError('Enter a name for these values')
    entry={**_snapshot(car),'schema':1,'id':uuid.uuid4().hex,'name':name,'saved':vehicles.utc_now()}
    path=_saved_path(car,entry['id'])
    vehicles.atomic_json(path,entry)
    vehicles.atomic_json(path.parent.parent/'active_values.json',{'id':entry['id']})
    return entry


def load_values(car,identifier):
    path=_saved_path(car,identifier)
    entry=json.loads(path.read_bytes())
    result=_restore(car,entry)
    vehicles.atomic_json(path.parent.parent/'active_values.json',{'id':identifier})
    return result


def rename_values(car,identifier,name):
    if not name.strip():raise ValueError('Enter a name for these values')
    path=_saved_path(car,identifier)
    entry=json.loads(path.read_bytes())
    entry['name']=name.strip()
    vehicles.atomic_json(path,entry)


def delete_values(car,identifiers):
    paths=[_saved_path(car,identifier) for identifier in identifiers]
    for path in paths:path.unlink(missing_ok=True)
    active=saved_directory(car).parent/'active_values.json'
    try:
        if json.loads(active.read_bytes())['id'] in identifiers:active.unlink()
    except FileNotFoundError:pass


def reset_values(car):
    from .v5_sector_records import reset_records
    reset_records(car)
    ordinal,pi,drive=car
    if ordinal<=0 or not 0<pi<=999 or drive not in (0,1,2):
        raise ValueError('Select a vehicle with a known PI and drivetrain')
    key=vehicles.vehicle_key(*car)
    values=vehicles.starting_values(pi,drive)
    baseline=dict(values=values,shift={},confidence={},generation=0,trained_at=None,
                  laps=0,samples=0,summary='Reference speed baseline · gearing and power learning')
    profile=dict(key=key,ordinal=ordinal,pi=pi,drivetrain=drive,reset_to_defaults=True,**baseline)
    limits=dict(schema=1,vehicle=key,revision=0,windows=0,updated=vehicles.utc_now(),
                observations={},candidates={},capacity_estimates={},learning_baseline=baseline,
                published={'values':values,'shift':{}})
    from .v5_grip_tunes import reset
    reset(car)
    return _restore(car,dict(vehicle=key,profile=profile,limits=limits,history={}))




@contextmanager
def learning_workspace(*,owner=False):
    """Keep unsaved changes for this Studio lifetime, shared by its drivers."""
    if owner:
        roots=[vehicles.PERSISTENT_VEHICLES]
        # Retained sessions and original reference evidence stay historical.
        cleanup_response_storage(*roots)
    if os.environ.get('APEX_WORKING_VEHICLES'):
        root=Path(os.environ['APEX_WORKING_VEHICLES']).resolve()
        cleanup_response_storage(root)
        if owner:_freeze_working_grip(root)
        try:
            yield
        finally:
            if owner:
                parent=root.parent
                if (root.name=='vehicles' and parent.name.startswith('apex_vehicle_learning_')
                        and parent.parent==Path(tempfile.gettempdir()).resolve()):
                    os.environ.pop('APEX_WORKING_VEHICLES',None)
                    shutil.rmtree(parent)
        return
    previous=vehicles.VEHICLES
    with tempfile.TemporaryDirectory(prefix='apex_vehicle_learning_') as temporary:
        root=Path(temporary)/'vehicles'
        if vehicles.PERSISTENT_VEHICLES.exists():
            shutil.copytree(vehicles.PERSISTENT_VEHICLES,root,
                            ignore=shutil.ignore_patterns('saved_values','active_values.json','.limits.lock'))
        else:
            root.mkdir()
        vehicles.VEHICLES=root
        os.environ['APEX_WORKING_VEHICLES']=str(root)
        try:
            for active in vehicles.PERSISTENT_VEHICLES.glob('*/active_values.json'):
                match=re.fullmatch(r'car_(\d+)_pi_(\d+)_dt_([012])',active.parent.name)
                if not match:continue
                car=tuple(map(int,match.groups()))
                try:
                    identifier=json.loads(active.read_bytes())['id']
                    _restore(car,json.loads(_saved_path(car,identifier).read_bytes()))
                except (OSError,ValueError,KeyError,TypeError):continue
            _freeze_working_grip(root)
            yield
        finally:
            os.environ.pop('APEX_WORKING_VEHICLES',None)
            vehicles.VEHICLES=previous
