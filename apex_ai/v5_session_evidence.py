"""Immutable reference geometry and vehicle parameters for each drive."""
from __future__ import annotations
from datetime import datetime,timezone
from pathlib import Path
import csv,hashlib,json,math,os,re,tempfile,sys

from .v5_profile_compat import physics_profile
from .v5_sector_layout import VERSION as SECTOR_LAYOUT_VERSION


def _sha256(path):
    result=hashlib.sha256()
    with Path(path).open('rb') as fh:
        for chunk in iter(lambda:fh.read(1024*1024),b''):
            result.update(chunk)
    return result.hexdigest()


def _atomic_bytes(path,content):
    path=Path(path);path.parent.mkdir(parents=True,exist_ok=True)
    fd,name=tempfile.mkstemp(prefix='.apex_session_',dir=str(path.parent))
    try:
        with os.fdopen(fd,'wb') as f:
            f.write(content);f.flush();os.fsync(f.fileno())
        os.replace(name,path)
    finally:
        if os.path.exists(name):os.unlink(name)


def _atomic_json(path,document):
    _atomic_bytes(path,(json.dumps(document,indent=2,allow_nan=False)+'\n').encode('utf8'))


def capture_vehicle(run_directory,profile):
    run=Path(run_directory)
    key=str(profile['key'])
    if not re.fullmatch(r'[A-Za-z0-9_-]{1,120}',key):
        raise ValueError('Invalid car-model key')
    dest=run/'vehicle_models'/key
    metadata_file=dest/'snapshot.json'
    effective_file=dest/'profile.json'
    if metadata_file.is_file() and effective_file.is_file():
        document=json.loads(metadata_file.read_text(encoding='utf8'))
        frozen=json.loads(effective_file.read_text(encoding='utf8'))
        if document.get('vehicle_key')!=key or frozen.get('key')!=key:
            raise ValueError('Session vehicle identity mismatch')
        for name,expected in document.get('files',{}).items():
            source=dest/name
            if not source.is_file() or _sha256(source)!=expected['sha256']:
                raise ValueError('Session model snapshot failed integrity check: '+name)
        return {**physics_profile(frozen),'file':str(effective_file)}

    dest.mkdir(parents=True,exist_ok=True)
    source_path=Path(str(profile.get('file') or ''))
    effective={k:v for k,v in physics_profile(profile).items() if k!='file'}
    effective['snapshot_utc']=datetime.now(timezone.utc).isoformat(timespec='milliseconds')
    source_exists=source_path.is_file()
    files={}
    _atomic_json(effective_file,effective)
    files['profile.json']={'sha256':_sha256(effective_file),'bytes':effective_file.stat().st_size}
    metadata={'schema':'APEX5_SESSION_VEHICLE_V1',
        'vehicle_key':key,'generation':effective.get('generation',0),
        'trained_at':effective.get('trained_at'),
        'captured_utc':effective['snapshot_utc'],
        'source_profile_found':source_exists,
        'files':files}
    _atomic_json(metadata_file,metadata)
    return {**effective,'file':str(effective_file)}


def capture_reference(run_directory,track,tune):
    """Embed the path actually used by the controller, independent of source lap."""
    from .v5_sectors import reference_timing
    from .v5_track_surface import TrackSurface
    run=Path(run_directory)
    target=run/'reference_geometry.csv'
    temp=run/'.reference_geometry.part'
    with temp.open('w',encoding='utf8',newline='') as fh:
        writer=csv.writer(fh)
        writer.writerow(('s_m','x','y','z','heading_rad','curvature_m_inv',*TrackSurface.fields))
        surface=track.surface
        for i,(station,p) in enumerate(zip(track.s,track.xyz)):
            j=min(i,len(track.heading)-1)
            writer.writerow((f'{float(station):.8f}',*(f'{float(v):.8f}' for v in p),
                             f'{float(track.heading[j]):.8f}',f'{float(track.curv[j]):.10f}',
                             *(f'{v[i]:.8f}' if math.isfinite(v[i]) else '' for v in
                               (surface.elevation,surface.grade,surface.vertical_curvature,surface.bank)),
                             int(surface.bank_interpolated[i])))
    os.replace(temp,target)
    code_dir=Path(__file__).parent
    modules=('v5_driver.py','v5_drive_worker.py','v5_wheel_slip.py','v5_laps.py','v5_steering_calibration.py','v5_control.py','v5_trajectory.py','v5_shift.py','v5_track.py','v5_vehicle.py',
             'v5_control_types.py','v5_grip.py','v5_grip_observation.py','v5_grip_validation.py','v5_grip_curve_trials.py','v5_lap_speed_trials.py','v5_sequence_speed.py','v5_grip_stage.py','v5_sector_records.py','v5_sector_grip.py','v5_sequence_trials.py','v5_collision_evidence.py','v5_powertrain_discovery.py','v5_track_surface.py','v5_suspension_geometry.py','v5_steering.py','v5_braking.py','v5_traction.py',
             'v5_profile_compat.py','v5_online_limits.py','v5_learning_history.py','v5_session_evidence.py','v5_track_awareness.py','v5_track_map_view.py','v5_sectors.py')
    fingerprints={name:_sha256(code_dir/name) for name in modules if (code_dir/name).is_file()}
    reference_loads,reference_speeds={},{}
    gates,crossings=reference_timing(track.file,track.length,loads=reference_loads,speeds=reference_speeds)
    reference={'schema':'APEX5_SESSION_REFERENCE_V1',
        'created_utc':datetime.now(timezone.utc).isoformat(timespec='milliseconds'),
        'reference_id':track.meta.get('id',track.file.stem),
        'length_m':track.length,'closed':track.closed,
        'sector_layout_version':SECTOR_LAYOUT_VERSION,
        'sector_gates_m':gates,'reference_gate_times_s':crossings,'reference_loads':reference_loads,'reference_speeds':reference_speeds,
        'geometry_file':'reference_geometry.csv','geometry_sha256':_sha256(target),'surface_version':TrackSurface.version,
        'source_file_sha256':_sha256(track.file),
        'controller_module_sha256':fingerprints,
        'python_version':sys.version.split()[0],
        'tuning_on_start':{k:float(getattr(tune,k)) for k in
             tune.__dataclass_fields__ if getattr(tune,k) is not None}}
    _atomic_json(run/'reference_context.json',reference)
    return reference
