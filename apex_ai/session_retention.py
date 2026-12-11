"""Keep five completed driving sessions, expiring older unsaved run history."""
from pathlib import Path
import json
import shutil

from .paths import DATA
from . import v5_vehicle as vehicles
from .v5_online_limits import writer_lock

COMPLETED_SESSION_LIMIT=5


def begin_session(current, *, data=None, working_vehicles=None, reference=None):
    """Retain recent completed runs; preserve calibration and learner inputs.

    Custom external log locations do not authorize cleaning the app library.
    The caller runs this before creating the virtual controller or worker.
    """
    root=Path(DATA if data is None else data).resolve()
    current=Path(current).resolve()
    sessions=root/'sessions'
    if current.parent!=sessions or not current.is_dir():
        return dict(skipped='External session directory')
    marker=current/'history_cleanup.json'
    if marker.exists():return json.loads(marker.read_bytes())
    def checked(target,base):
        resolved=target.resolve()
        if resolved==base.resolve() or not resolved.is_relative_to(base.resolve()):
            raise ValueError('History cleanup target escapes its storage root: '+str(target))
        if target.is_symlink() or target.is_junction():
            raise ValueError('History cleanup refuses redirected storage: '+str(target))
    previous=[p for p in sessions.iterdir() if p!=current]
    # Check before reading metadata as well as before deletion. Retention must
    # not follow a redirected session outside the app-owned library.
    for path in previous:checked(path,sessions)
    completed=[]
    for path in previous:
        if not path.is_dir():continue
        try:document=json.loads((path/'session.json').read_bytes())
        except (FileNotFoundError,ValueError):continue
        ended=document.get('ended_utc') if isinstance(document,dict) else None
        if isinstance(ended,str) and ended:
            completed.append((ended,path.name,path,document))
    retained=sorted(completed,key=lambda row:(row[0],row[1]),reverse=True)[:COMPLETED_SESSION_LIMIT]
    retained_paths={row[2] for row in retained}
    retained_names={row[1] for row in retained}
    protected=set()
    def references(value):
        if isinstance(value,dict):
            for item in value.values():references(item)
        elif isinstance(value,(list,tuple)):
            for item in value:references(item)
        elif isinstance(value,str) and value.lower().endswith('.csv'):
            path=Path(value)
            if not path.is_absolute():path=root.parent/path
            path=path.resolve()
            protected.update((path,path.with_suffix('.json')))
    if reference is not None:references(str(reference))
    try:references(json.loads((root/'settings.json').read_bytes()))
    except FileNotFoundError:pass
    ai=root/'laps'/'apex'
    for _,_,_,document in retained:
        references(document.get('laps',[]))
        # Session/lap files remain related after moving the workspace too.
        for lap in document.get('laps',[]):
            if not isinstance(lap,dict):continue
            lap_id=lap.get('id')
            if isinstance(lap_id,str) and lap_id and Path(lap_id).name==lap_id:
                references(str(ai/(lap_id+'.csv')))
    # References and track configuration are user inputs. A recorded AI lap
    # explicitly selected as reference must remain usable as an input too.
    targets=[(p,sessions) for p in previous if p not in retained_paths]
    if ai.exists():
        retained_recordings=retained_names|{'apex5_'+name for name in retained_names}
        for path in ai.rglob('*.json'):
            checked(path,ai)
            try:metadata=json.loads(path.read_bytes())
            except (FileNotFoundError,ValueError):continue
            if isinstance(metadata,dict) and metadata.get('recording_session') in retained_recordings:
                protected.update((path.resolve(),path.with_suffix('.csv').resolve()))
        targets.extend((p,ai) for p in ai.rglob('*') if p.is_file() and p.resolve() not in protected)
    for name in ('model_backups','sector_records','live_updates','sector_grip_tunes'):
        folder=root/name
        if folder.exists():targets.extend((p,folder) for p in folder.iterdir())
    reports=root.parent/'reports'
    if reports.exists():targets.extend((p,reports) for p in reports.iterdir() if p.suffix in ('.json','.csv','.html'))
    work=Path(vehicles.VEHICLES if working_vehicles is None else working_vehicles).resolve()
    histories=[]
    for base in {root/'vehicles',work}:
        if base.exists():
            for car in base.glob('car_*'):
                history=car/'learning_history'
                if history.exists():histories.append((history,base))
                histories.extend((p,base) for p in car.glob('*.jsonl'))
                histories.extend((p,base) for p in car.glob('generation_*_note.json'))
    # Resolve every top-level target before deleting anything. Never follow
    # an unexpected redirected directory outside its owned storage root.
    for target,base in [*targets,*histories]:
        checked(target,base)
    def remove(path):
        if path.is_dir():shutil.rmtree(path)
        else:path.unlink(missing_ok=True)
    with writer_lock(root/'history_retention'):
        for target,_ in targets:remove(target)
        for history,_ in histories:
            with writer_lock(history.parent):remove(history)
        result=dict(completed=vehicles.utc_now(),deleted_roots=len(targets)+len(histories),
                    completed_session_limit=COMPLETED_SESSION_LIMIT,
                    retained_sessions=[row[1] for row in retained],
                    policy='Keep five completed sessions plus the active session; expire older unsaved history')
        vehicles.atomic_json(marker,result)
    return result
