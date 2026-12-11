"""Margin snapshots on the original reference lap and matching clean lap records."""
import csv
import hashlib
import json
from datetime import datetime
from functools import lru_cache
from pathlib import Path

from .paths import DATA
from .v5_sectors import reference_gates,reference_timing
from .v5_track import ReferencePath,checkpoint_offsets
from .v5_track_awareness import (atomic_json,checkpoint_controls_path,current_auto_margins,
                                 margin_signature,read_controls,sector_line_settings,remap_sector_layout,utc_now)


PREFERENCES=('margins_locked','auto_margins_enabled','auto_margin_generation','cleared_auto_margins',
             'smooth_metres','reverted_collisions','reverted_checkpoints','sector_line_version','layout_gates_m')


def _read(path):
    return json.loads(path.read_text(encoding='utf-8-sig'))


class MarginVersions:
    def __init__(self,source):
        self.route=ReferencePath(source)
        self.key=hashlib.sha256(self.route.file.read_bytes()).hexdigest()[:20]
        self.gates=reference_gates(self.route.file,self.route.length)
        self.metadata=self.route.file.with_suffix('.json')

    def _signature(self,anchors):
        r=self.route
        return margin_signature(self.key,checkpoint_offsets(r.s,r.length,r.closed,anchors,r.source_curvature))

    def _entry(self,number,stamp,snapshot):
        gates=snapshot['controls'].get('layout_gates_m')
        if gates is None:gates=reference_timing(self.route.file,self.route.length,legacy=True)[0]
        _,anchors=sector_line_settings(gates,snapshot['controls'],snapshot['auto_margins'])
        return dict(version=number,saved_at=stamp,signature=self._signature(anchors),snapshot=snapshot)

    def entries(self,meta=None):
        if meta is None:meta=_read(self.metadata)
        if 'margin_versions' in meta:return list(meta['margin_versions'])
        old=meta.get('saved_margins')
        return [self._entry(0,None,old)] if old else []

    def save(self,controls,track_map,bests):
        prefs={k:v for k,v in controls.items() if k.startswith('mini_') or k in PREFERENCES}
        prefs['sector_line_version']=2
        prefs.setdefault('layout_gates_m',self.gates)
        snapshot={'controls':prefs,'auto_margins':current_auto_margins(track_map,controls)}
        meta=_read(self.metadata)
        entries=self.entries(meta)
        number=meta.get('next_margin_version',max((e['version'] for e in entries),default=0)+1)
        entry=self._entry(number,utc_now(),snapshot)
        if len(entries)==1 and entries[0]['version']==0 and entries[0]['snapshot']==snapshot:
            entries=[]
        entries.append(entry)
        for e in entries:
            best=bests.get(e['signature'])
            if best and (not e.get('best_ms') or best<e['best_ms']):e['best_ms']=best
        meta.update(saved_margins=snapshot,margin_versions=entries,next_margin_version=number+1)
        atomic_json(self.metadata,meta)
        return entry

    def delete(self,numbers):
        meta=_read(self.metadata)
        entries=self.entries(meta)
        meta['margin_versions']=[e for e in entries if e['version'] not in numbers]
        atomic_json(self.metadata,meta)

    def restore(self,number,path,track_map):
        if path.stem!=self.key:raise ValueError('The reference lap has changed.')
        entry=next((e for e in self.entries() if e['version']==number),None)
        if entry is None:raise ValueError('That margin version is no longer available.')
        saved=entry['snapshot']
        if self._entry(number,None,saved)['signature']!=entry['signature']:
            raise ValueError('The saved margin geometry does not match this reference.')
        old=read_controls(path,_read(self.metadata).get('saved_margins',{}).get('controls'))
        controls={k:v for k,v in old.items() if k not in PREFERENCES and
                  not k.startswith(('mini_','turn_','curve_'))}
        controls.update(saved['controls'])
        controls['auto_margin_generation']=1+max(old.get('auto_margin_generation',0),
                                                  track_map.get('auto_margin_generation',0))
        # A single atomic controls write publishes manual and automatic geometry
        # together. The worker seeds its own map once on seeing this generation.
        controls['restored_auto_margins']=saved['auto_margins']
        basis=saved['controls'].get('layout_gates_m') or reference_timing(self.route.file,self.route.length,legacy=True)[0]
        controls=remap_sector_layout(None,controls,dict(auto_margin_generation=controls['auto_margin_generation'],
            auto_margins=saved['auto_margins']),self.gates,basis)
        atomic_json(path,controls)
        return controls

    def best_times(self,data=DATA):
        best={}
        for entry in self.entries():
            if entry.get('best_ms'):
                sig=entry['signature']
                best[sig]=min(entry['best_ms'],best.get(sig,entry['best_ms']))
        controls_path=checkpoint_controls_path(data/'tracks',self.key)
        locked_since=None
        if controls_path.is_file() and read_controls(controls_path).get('margins_locked'):
            locked_since=controls_path.stat().st_mtime

        @lru_cache(maxsize=None)
        def legacy_session(name):
            if locked_since is None or not name.startswith('apex5_'):return None
            folder=name[6:]
            if not folder or Path(folder).name!=folder:return None
            run=data/'sessions'/folder
            session=_read(run/'session.json')
            if (not session.get('ended_utc') or session.get('track_map_key')!=self.key
                    or datetime.fromisoformat(session['started_utc']).timestamp()<=locked_since):
                return None
            track=_read(run/'track_awareness.json')
            events=[json.loads(line) for line in (run/'track_events.jsonl').read_text().splitlines() if line]
            if len(events)!=session.get('track_event_count') or any(e.get('line_correction') for e in events):
                return None
            return self._signature(track['racing_line_anchors']),[e['utc'] for e in events]

        for path in (data/'laps'/'apex').glob('*.json'):
            try:
                lap=_read(path)
                if not lap.get('complete') or not lap.get('valid'):continue
                if 'margin_signature' in lap:
                    signature=lap['margin_signature']
                    if not signature or not signature.startswith(self.key+':'):continue
                    ms=lap['margin_lap_ms']
                else:
                    if lap.get('reference_id')!=self.route.meta.get('id',self.route.file.stem):continue
                    evidence=legacy_session(lap.get('recording_session',''))
                    if evidence is None:continue
                    signature,events=evidence
                    if any(lap['started']<=stamp<=lap['ended'] for stamp in events):continue
                    ms=round(lap['elapsed']*1000)
                    if ms>=best.get(signature,float('inf')):continue
                    with path.with_suffix('.csv').open(encoding='utf-8-sig',newline='') as stream:
                        if float(next(csv.DictReader(stream))['lap_t'])!=0.:continue
                if ms>0:best[signature]=min(ms,best.get(signature,ms))
            except (OSError,ValueError,KeyError,TypeError,StopIteration,csv.Error):continue
        return best
