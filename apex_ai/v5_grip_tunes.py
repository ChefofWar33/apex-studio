"""Durable phase-two state, separate from temporary general vehicle learning."""
import hashlib
import json
from copy import deepcopy
from .v5_sector_grip import GRIP_FIELDS
from . import v5_vehicle as vehicles

def directory():
    return vehicles.PERSISTENT_VEHICLES.parent/'sector_grip_tunes'

def reference_key(path):
    return hashlib.sha256(__import__('pathlib').Path(path).read_bytes()).hexdigest()[:20]

def entries(reference):
    rows=[]
    for path in (directory()/reference).glob('car_*.json'):
        try:
            entry=json.loads(path.read_bytes())
            if entry['state']['active']:rows.append(entry)
        except (OSError,ValueError,KeyError,TypeError):continue
    return sorted(rows,key=lambda e:e['vehicle'])

def select(reference,vehicle):
    vehicles.atomic_json(directory()/reference/'selection.json',{'vehicle':vehicle})

def selected(reference,vehicle):
    try:
        source=json.loads((directory()/reference/'selection.json').read_bytes()).get('vehicle') or vehicle
    except (OSError,ValueError,TypeError):source=vehicle
    try:
        entry=json.loads((directory()/reference/(source+'.json')).read_bytes())
        return entry
    except (OSError,ValueError,KeyError,TypeError):return None

def save(reference,car,local,context):
    if not local.active:return
    key=vehicles.vehicle_key(*car)
    lockfile=directory()/'vehicles'/(key+'.json')
    if not lockfile.exists():
        vehicles.atomic_json(lockfile,dict(schema=2,vehicle=key,car=list(car),
            grip_learning_lock=deepcopy(local.base_grip)))
    vehicles.atomic_json(directory()/reference/(key+'.json'),
        dict(schema=1,vehicle=key,car=list(car),saved=vehicles.utc_now(),
             context=list(context),state=local.snapshot()))

def restore_vehicles():
    """Overlay only frozen grip; preserve all other working calibration."""
    from .v5_online_limits import read_limits,writer_lock
    for path in (directory()/'vehicles').glob('car_*.json'):
        try:
            entry=json.loads(path.read_bytes())
            # Read the original whole-snapshot format without restoring it.
            if entry.get('schema')==2:
                car=tuple(entry['car']);locked=entry['grip_learning_lock']
            else:
                p=entry['profile']
                car=(p['ordinal'],p['pi'],p['drivetrain'])
                locked=entry['limits']['grip_learning_lock']
            key=vehicles.vehicle_key(*car)
            if entry['vehicle']!=key or not isinstance(locked,dict):continue
            locked={k:deepcopy(locked[k]) for k in GRIP_FIELDS if k in locked}
            if not locked:continue
            folder=vehicles.vehicle_dir(*car)
            with writer_lock(folder):
                doc=read_limits(folder,key) or dict(schema=1,vehicle=key,revision=0,
                    windows=0,updated=vehicles.utc_now(),observations={})
                doc['grip_learning_lock']=locked
                vehicles.atomic_json(folder/'online_limits.json',doc)
            if entry.get('schema')!=2:
                vehicles.atomic_json(path,dict(schema=2,vehicle=key,car=list(car),
                                              grip_learning_lock=locked))
        except (OSError,ValueError,KeyError,TypeError):continue

def reset(car):
    key=vehicles.vehicle_key(*car)
    (directory()/'vehicles'/(key+'.json')).unlink(missing_ok=True)
    for path in directory().glob('*/'+key+'.json'):path.unlink()
