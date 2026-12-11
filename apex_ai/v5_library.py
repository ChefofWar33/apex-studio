"""One read-only catalogue of historical and APEX 5 laps. No duplicate archive."""
from __future__ import annotations
from datetime import datetime,timezone
from pathlib import Path
import csv,json,math,tempfile,hashlib,shutil
from functools import lru_cache
import numpy as np
from .paths import DATA,RUNS


def _stamp(meta,path):
    for key in ('started','created_at','created','ended','trained_at'):
        if meta.get(key):return str(meta[key])
    # Historical filenames often embed their real recording time. The OS
    # mtime is only a fallback, labelled as such in the raw metadata.
    return datetime.fromtimestamp(path.stat().st_mtime,timezone.utc).isoformat()


def lap_roots():
    return [DATA/'laps',DATA/'demonstrations',DATA/'neural'/'tracks',DATA/'lap_archive',DATA/'lap_bank']


def save_margin_reference(source,controls,track_map):
    """Save geometry settings in the selected recording's existing metadata."""
    from .v5_margin_versions import MarginVersions
    versions=MarginVersions(source)
    return versions.save(controls,track_map,versions.best_times())['snapshot']


def laps():
    output=[];seen=set()
    dirs=lap_roots()
    # Recursively find original metadata and csv without moving/removing files.
    for root in dirs:
        if not root.exists():continue
        for meta_path in root.rglob('*.json'):
            if meta_path.name in ('settings.json','manifest.json') or meta_path.stem.startswith('index_'):continue
            try:meta=json.loads(meta_path.read_text(encoding='utf8'))
            except (OSError,ValueError):continue
            if not isinstance(meta,dict):continue
            path=Path(meta.get('csv_path') or meta_path.with_suffix('.csv'))
            if not path.is_absolute():path=meta_path.parent/path
            if not path.is_file():path=meta_path.with_suffix('.csv')
            if not path.is_file() or path.resolve() in seen:continue
            seen.add(path.resolve())
            src=str(meta.get('source') or meta.get('recording_mode') or '').upper()
            kind='APEX AI Lap' if src in ('AI_SELF','AI','NEURAL','APEX_AI') or src.startswith('AUTONOMOUS') else 'Reference Lap'
            output.append({'id':str(meta.get('id') or path.stem),'kind':kind,'path':str(path),
                'created':_stamp(meta,meta_path),'duration_s':float(meta.get('elapsed') or meta.get('elapsed_s') or 0.),
                'complete':bool(meta.get('complete',meta.get('eligible',False))),
                'car':int(meta.get('car_ordinal') or 0),'pi':int(meta.get('car_pi') or 0),
                'source':src,'meta':meta,'metadata_path':str(meta_path)})
    return sorted(output,key=lambda x:x['created'],reverse=True)


@lru_cache(maxsize=256)
def _track_geometry(path,mtime_ns,size):
    with path.open(encoding='utf-8-sig',newline='') as stream:
        rows=csv.reader(stream)
        header=next(rows,[])
        columns=[header.index(k if k in header else 'pos_'+k) for k in 'xyz']
        points=np.asarray([[float(row[i]) for i in columns] for row in rows if row])
    if len(points)<2 or not np.isfinite(points).all():raise ValueError('Incomplete lap geometry')
    distance=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(points[:,[0,2]],axis=0),axis=1))]
    if distance[-1]<=0:raise ValueError('No lap movement')
    stations=np.linspace(0,distance[-1],17)
    return np.column_stack([np.interp(stations,distance,axis) for axis in points.T])


def reference_tracks(library,names=None):
    groups=[]
    for lap in library:
        if lap['kind']!='Reference Lap' or not lap['complete']:continue
        path=Path(lap['path'])
        try:
            stat=path.stat()
            route=_track_geometry(path,stat.st_mtime_ns,stat.st_size)
        except (OSError,ValueError,IndexError,csv.Error):
            route=None
        meta=lap['meta']
        name=meta.get('original_track_name') or meta.get('track_name')
        key=meta.get('track_key')
        for group in groups:
            if key and group['key'] and key!=group['key']:continue
            other=group['route']
            if route is None or other is None:
                if key and key==group['key']:break
            elif (math.dist(route[0],other[0])<=25 and
                  np.max(np.linalg.norm(route-other,axis=1))<=50):break
        else:
            group={'route':route,'key':key,'name':None,'laps':[]}
            groups.append(group)
        group['laps'].append(lap)
        group['name']=group['name'] or name
        group['key']=group['key'] or key
        if group['route'] is None:group['route']=route
    for index,group in enumerate(groups,1):
        keys=['lap:'+lap['id'] for lap in group['laps']]
        if group['key']:keys.insert(0,'track:'+str(group['key']))
        group['name_keys']=keys
        aliases=names or {}
        group['name']=next((aliases[k] for k in keys if k in aliases),group['name'] or f'Track {index}')
    return groups


def library_tracks(library,names=None,removed_refs=None):
    groups=reference_tracks(library,names)
    by_path={}
    by_reference={}
    by_key={}
    for group in groups:
        if group['key']:
            by_key[group['key']]=group
        for lap in group['laps']:
            by_path[lap['path']]=group
            by_reference[lap['id']]=group
        group['laps']=[]
    orphan_groups={}
    for ref,link in (removed_refs or {}).items():
        group=next((by_reference[k] for k in link['refs'] if k in by_reference),None)
        if group is None:
            identity=link.get('identity',ref)
            if identity not in orphan_groups:
                keys=['lap:'+identity]
                orphan_groups[identity]={'name':(names or {}).get(keys[0],link['name']),'name_keys':keys,'laps':[]}
                groups.append(orphan_groups[identity])
            group=orphan_groups[identity]
        by_reference[ref]=group
    unknown={'name':'Unidentified track','laps':[]}
    for lap in library:
        meta=lap['meta']
        group=(by_path.get(lap['path']) or by_reference.get(meta.get('reference_id'))
               or by_key.get(meta.get('track_key')) or unknown)
        group['laps'].append(lap)
    if unknown['laps']:
        groups.append(unknown)
    return [g for g in groups if g['laps']]


def delete_lap_files(selected,library,whole_track,commit):
    roots=[root.resolve() for root in lap_roots() if root.resolve().is_relative_to(DATA.resolve())]
    files=set()
    csv_paths=set()
    for lap in selected:
        for key in ('path','metadata_path'):
            path=Path(lap[key]).resolve()
            if not any(path.is_relative_to(root) for root in roots) or not path.is_file():
                raise ValueError(f'Lap file is missing or outside the library: {path.name}')
            if path.suffix.lower()!=('.csv' if key=='path' else '.json'):
                raise ValueError(f'Unexpected lap file: {path.name}')
            files.add(path)
        csv_paths.add(Path(lap['path']).resolve())
    if whole_track:
        def map_path(lap):
            digest=hashlib.sha256(Path(lap['path']).read_bytes()).hexdigest()[:20]
            return DATA/'tracks'/(digest+'.json')
        maps={map_path(lap) for lap in selected if lap['kind']=='Reference Lap'}
        if any(path.exists() for path in maps):
            maps.difference_update(map_path(lap) for lap in library if lap['kind']=='Reference Lap'
                                   and Path(lap['path']).resolve() not in csv_paths)
            files.update(path for path in maps if path.is_file())
    stage=Path(tempfile.mkdtemp(prefix='.deleting_laps_',dir=DATA))
    moved=[]
    try:
        for i,path in enumerate(files):
            target=stage/str(i)
            path.replace(target)
            moved.append((path,target))
        commit()
    except Exception:
        for path,target in reversed(moved):target.replace(path)
        raise
    finally:
        if not any(stage.iterdir()):stage.rmdir()
    if stage.exists():shutil.rmtree(stage)


def preferred_reference(track,settings):
    by_path={Path(lap['path']):lap for lap in track['laps']}
    for path in [*settings['reference_history'],settings.get('demonstration_file')]:
        if path and Path(path) in by_path and Path(path).is_file():return by_path[Path(path)]['path']
    available=[lap for lap in track['laps'] if Path(lap['path']).is_file()]
    if available:
        return min(available,key=lambda lap:(not lap['meta'].get('valid',True),
                   lap['duration_s'] if lap['duration_s']>0 else math.inf))['path']


class TrackRecognizer:
    def __init__(self,tracks):
        self.tracks=[track for track in tracks if track['route'] is not None]
        self.near_gate=False
        self.candidates=[]
        self.last_position=None

    def observe(self,position):
        if self.last_position is not None and math.dist(position,self.last_position)>100:
            self.candidates=[]
            self.near_gate=False
        self.last_position=position
        nearby=[t for t in self.tracks if math.dist(t['route'][0],position)<=25.]
        if nearby and not self.near_gate:
            self.near_gate=True
            if len(nearby)==1:
                self.candidates=[]
                return nearby[0]
            self.candidates=nearby
        if not nearby:self.near_gate=False
        if len(self.candidates)>1 and not nearby:
            # Shared start line: wait for a section that distinguishes the routes.
            distances=[]
            for candidate in self.candidates:
                points=candidate['route']
                segments=np.diff(points,axis=0)
                delta=position-points[:-1]
                f=np.clip(np.sum(delta*segments,axis=1)/np.maximum(np.sum(segments**2,axis=1),1e-9),0,1)
                distances.append(float(np.min(np.linalg.norm(delta-f[:,None]*segments,axis=1))))
            order=np.argsort(distances)
            if distances[order[0]]<20 and distances[order[1]]>70:
                match=self.candidates[order[0]]
                self.candidates=[]
                return match


def delete_sessions(session_ids,active=None):
    root=RUNS.resolve()
    if RUNS.is_symlink() or RUNS.is_junction():
        raise ValueError('Unexpected telemetry library location.')
    folders=[]
    for name in dict.fromkeys(session_ids):
        path=RUNS/name
        if (Path(name).name!=name or path.resolve().parent!=root or path.is_symlink()
                or path.is_junction() or not (path/'drive.csv').is_file()):
            raise ValueError(f'Telemetry log is unavailable: {name}')
        if active and path.resolve()==Path(active).resolve():
            raise ValueError('Finish recording the active telemetry log before deleting it.')
        folders.append(path)
    for folder in folders:shutil.rmtree(folder)


def sessions():
    if not RUNS.exists():return []
    items=[]
    for dir in RUNS.iterdir():
        if not dir.is_dir():continue
        if not (dir/'drive.csv').is_file():continue
        try:meta=json.loads((dir/'session.json').read_text(encoding='utf8'))
        except (OSError,ValueError):meta={}
        created=str(meta.get('started_utc') or datetime.fromtimestamp(dir.stat().st_mtime,timezone.utc).isoformat())
        items.append({'id':dir.name,'created':created,'folder':str(dir),
                      'car':meta.get('last_car') or 'Unknown','laps':len(meta.get('laps') or []),
                      'reference':meta.get('reference_id') or Path(meta.get('reference_file') or '').stem,
                      'track_key':meta.get('track_key'),'track_name':meta.get('track_name')})
    return sorted(items,key=lambda x:x['created'],reverse=True)
