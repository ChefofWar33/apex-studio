"""Telemetry-only Rivals track awareness for APEX 5.

One confirmed checkpoint teleport gives an authoritative *recovery* waypoint.
This module does not perform visual recognition, never blocks driving on
per-frame disk I/O, and emits full causal evidence to the session event log.
"""
from __future__ import annotations
from collections import deque
from datetime import datetime, timezone
from pathlib import Path
from copy import copy,deepcopy
import hashlib, json, math, os, tempfile, time
import numpy as np
from .v5_collision_history import recover_marker_steps,effective_point



def utc_now():
    return datetime.now(timezone.utc).isoformat(timespec='milliseconds')


def atomic_json(path, data, *, compact=False):
    target = Path(path)
    target.parent.mkdir(parents=True, exist_ok=True)
    fd, temp = tempfile.mkstemp(prefix='.apex_map_', dir=str(target.parent))
    try:
        with os.fdopen(fd, 'w', encoding='utf8') as f:
            if compact:
                f.write(json.dumps(data,separators=(',',':'),allow_nan=False))
            else:
                json.dump(data, f, indent=2, allow_nan=False)
            f.write('\n')
            f.flush()
            os.fsync(f.fileno())
        os.replace(temp, target)
    finally:
        if os.path.exists(temp):
            os.unlink(temp)


def planar_distance(a, b):
    return math.hypot(float(a.pos_x)-float(b.pos_x), float(a.pos_z)-float(b.pos_z))


def position_teleport(old,new,elapsed):
    return (.004<=elapsed<.35 and
            planar_distance(old,new)>max(15.,2.5*max(1.,float(old.speed_mps))*elapsed+8.))


def checkpoint_controls_path(directory,key):
    if len(key)!=20 or any(c not in '0123456789abcdef' for c in key):
        raise ValueError('Invalid reference key')
    return Path(directory)/'checkpoint_controls'/(key+'.json')


def read_controls(path,default=None):
    try:return json.loads(path.read_text(encoding='utf8'))
    except FileNotFoundError:return dict(default or {})


from bisect import bisect_right
from .v5_track import circuit_turns,checkpoint_turns,signed_anchor,checkpoint_offsets,MAX_CHECKPOINT_MARGIN_M
from .v5_sectors import reference_gates,reference_timing


def visible_waypoints(records,controls):
    visible=[]
    retired=set(controls.get('retired_collision_ids',()))
    for record in records:
        override=controls.get(record['id'],{})
        if override.get('deleted') or record['id'] in retired:continue
        if 'margin_m' in override:record={**record,'margin_m':override['margin_m']}
        elif 'margin' in override:
            record={**record,'margin_override':override['margin']}
        if 'direction' in override:record={**record,'direction':override['direction']}
        visible.append(record)
    return visible


def turn_line_settings(geometry,checkpoints,controls,length,closed):
    """Resolve each displayed turn to its line anchor. Turn numbers may change."""
    turns=checkpoint_turns(geometry,checkpoints,length,closed)
    anchors={r['s_m']:dict(r) for r in checkpoints}
    for _,station,_ in turns:
        if station not in anchors:
            key=f'turn_{station:.3f}'
            anchors[station]={'id':key,'s_m':station,'margin_m':0.,**controls.get(key,{})}
        else:
            # Carry a manually tuned apex forward if a new checkpoint joins it.
            def gap(apex):
                delta=abs(station-apex)
                return min(delta,length-delta) if closed else delta
            apex=min((p for _,p,_ in geometry),key=gap,default=None)
            record=anchors[station]
            if apex is not None and gap(apex)<=50. and record['id'] not in controls:
                record.update(controls.get(f'turn_{apex:.3f}',{}))
    return turns,anchors


def _detach_markers(controls,track_map,gates,geometry,stations,curvature,length,closed):
    records=track_map.get('checkpoint_recovery_waypoints',[])
    if 'checkpoint_strength' in track_map:
        records=[{'initial_margin':track_map['checkpoint_strength'],**r} for r in records]
    checkpoints=visible_waypoints(records,controls)
    _,old=turn_line_settings(geometry,checkpoints,controls,length,closed)
    updated=dict(controls,sector_line_version=1)
    groups={}
    for record in [*old.values(),*visible_waypoints(track_map.get('collisions',[]),controls)]:
        if record['id'].startswith('turn_'):
            if record['id'] in controls:
                updated['curve_'+record['id'][5:]]=dict(controls[record['id']])
            continue
        station,offset=signed_anchor(stations,length,closed,record,curvature)
        if offset:
            mini=min(len(gates)-1,max(1,bisect_right(gates,station)))
            groups.setdefault(mini,[]).append((station,offset,record.get('kind')=='collision'))
    _store_profiles(updated,groups)
    return updated


def _store_profiles(updated,groups):
    for mini,points in groups.items():
        peak=max(points,key=lambda p:abs(p[1]))[1]
        updated[f'mini_{mini}']={'margin_m':abs(peak),'direction':'left' if peak>0 else 'right',
            'profile':[{'s_m':s,'ratio':d/peak,'additive':extra} for s,d,extra in points]}


def migrate_sector_controls(path,controls,track_map,gates,geometry,stations,curvature,length,closed,previous_gates=None):
    if controls.get('sector_line_version')==2:
        return remap_sector_layout(path,controls,track_map,gates,previous_gates) if previous_gates is not None else controls
    target_gates=gates
    if previous_gates is not None:gates=controls.get('layout_gates_m',previous_gates)
    if controls.get('sector_line_version')!=1:
        controls=_detach_markers(controls,track_map,gates,geometry,stations,curvature,length,closed)
    updated={k:v for k,v in controls.items() if not k.startswith(('turn_','curve_'))}
    groups={}
    for _,station,_ in geometry:
        key=f'curve_{station:.3f}'
        if key not in controls:continue
        _,offset=signed_anchor(stations,length,closed,{'s_m':station,**controls[key]},curvature)
        if offset:
            mini=min(len(gates)-1,max(1,bisect_right(gates,station)))
            groups.setdefault(mini,[]).append((station,offset,False))
    # Keep each original station and interpolation layer, including sectors
    # with an existing offset in addition to the retired turn adjustment.
    _,existing=sector_line_settings(gates,controls)
    for anchor in existing:
        mini=int(anchor['id'][5:])
        if mini in groups:
            signed=anchor['margin_m']*(1 if anchor['direction']=='left' else -1)
            groups[mini].append((anchor['s_m'],signed,anchor['additive']))
    _store_profiles(updated,groups)
    updated['sector_line_version']=2
    atomic_json(path,updated)
    return remap_sector_layout(path,updated,track_map,target_gates,gates) if previous_gates is not None else updated


def remap_sector_layout(path,controls,track_map,gates,previous_gates):
    """Change sector ownership without moving any existing line anchor."""
    old=controls.get('layout_gates_m',previous_gates)
    if old is None:return controls
    if len(old)==len(gates) and np.allclose(old,gates,atol=1e-6):
        if 'layout_gates_m' in controls:return controls
        updated={**controls,'layout_gates_m':list(gates)}
        if path is not None:atomic_json(path,updated)
        return updated
    _,anchors=sector_line_settings(old,controls)
    updated={k:deepcopy(v) for k,v in controls.items() if not k.startswith('mini_')}
    groups={}
    def owner(station):return min(len(gates)-1,max(1,bisect_right(gates,station)))
    for anchor in anchors:
        offset=(anchor['offset_m'] if anchor.get('kind')=='sector_join' else
                anchor['margin_m']*(1 if anchor['direction']=='left' else -1))
        groups.setdefault(owner(anchor['s_m']),[]).append((anchor,offset))
    for mini,points in groups.items():
        peak=max(points,key=lambda pair:abs(pair[1]))[1]
        if not peak:continue
        profile=[]
        for anchor,offset in points:
            point=dict(s_m=anchor['s_m'],ratio=offset/peak,additive=anchor.get('additive',False))
            if anchor.get('kind')=='sector_join':
                point.update(kind='sector_join',before_m=anchor['before_m'],after_m=anchor['after_m'])
            profile.append(point)
        updated[f'mini_{mini}']=dict(margin_m=abs(peak),direction='left' if peak>0 else 'right',profile=profile)
    mapped={}
    for key,record in current_auto_margins(track_map,controls).items():
        for point in record.get('points',[record]):
            point=deepcopy(point);mini=owner(point['s_m']);new_key=f'mini_{mini}'
            if key in controls.get('cleared_auto_margins',[]):point['layout_disabled']=True
            if 'boundary' in point:
                boundary=point['boundary'];neighbor=boundary%(len(old)-1)+1
                point.update(boundary=mini,before_m=(old[boundary]-old[boundary-1])/2,
                             after_m=(old[neighbor]-old[neighbor-1])/2,preserve_footprint=True)
            point['affected_minis']=[new_key]
            mapped.setdefault(new_key,[]).append(point)
    updated['restored_auto_margins']={key:{**points[-1],'points':points} for key,points in mapped.items()}
    if mapped:updated['auto_margin_generation']=controls.get('auto_margin_generation',0)+1
    updated.pop('cleared_auto_margins',None)
    updated['layout_gates_m']=list(gates)
    if path is not None:atomic_json(path,updated)
    return updated


def current_auto_margins(track_map,controls):
    if track_map.get('auto_margin_generation',0)!=controls.get('auto_margin_generation',0):
        return controls.get('restored_auto_margins',{})
    return track_map.get('auto_margins',{})


def margin_signature(reference_key,offsets):
    # Only the effective displacements shape the line. Lock state, marker IDs
    # and the generation used to clear old corrections do not affect timing.
    values=np.where(offsets==0.,0.,offsets).astype('<f8',copy=False)
    return reference_key+':'+hashlib.sha256(values.tobytes()).hexdigest()


def margin_checkpoint_ids(track_map,controls):
    attached=set()
    for key,auto in current_auto_margins(track_map,controls).items():
        if key in controls.get('cleared_auto_margins',[]):continue
        for point in auto.get('points',[auto]):
            if point.get('layout_disabled'):continue
            attached.update(point.get('checkpoint_steps',{}))
            if not point['margin_m']:continue
            attached.update(point.get('checkpoint_ids',()))
            if point.get('cause','checkpoint')=='checkpoint':
                attached.add(point['waypoint_id'])
    return attached


def sector_line_settings(gates,controls,auto_margins=None):
    minis={}
    anchors=[]
    for mini,(start,end) in enumerate(zip(gates,gates[1:]),1):
        key=f'mini_{mini}'
        sector={'id':key,'s_m':(start+end)/2,'margin_m':0.,'direction':'left',**controls.get(key,{})}
        sector['margin_m']=min(sector['margin_m'],MAX_CHECKPOINT_MARGIN_M)
        minis[mini]=sector
        auto=(auto_margins or {}).get(key)
        if auto:
            reverted=(*controls.get('reverted_collisions',()),*controls.get('reverted_checkpoints',()))
            if reverted:
                points=[effective_point(p,reverted) for p in auto.get('points',[auto])]
                auto={**points[-1],'points':points} if len(points)>1 else points[0]
            sector['auto_margin']=auto
            sector['auto_active']=(key not in controls.get('cleared_auto_margins',[])
                                   and any(not point.get('layout_disabled') for point in auto.get('points',[auto])))
            if sector['auto_active']:
                for point in auto.get('points',[auto]):
                    if point.get('layout_disabled'):continue
                    anchor=dict(point,id=key,kind='checkpoint_auto')
                    if point.get('boundary')==mini and not point.get('preserve_footprint'):
                        neighbor=mini%(len(gates)-1)+1
                        anchor.update(before_m=(end-start)/2,after_m=(gates[neighbor]-gates[neighbor-1])/2)
                    anchors.append(anchor)
        signed=sector['margin_m']*(1 if sector['direction']=='left' else -1)
        if 'exit_join_m' in sector:
            anchors.append({'id':key,'kind':'sector_join','s_m':end,'offset_m':sector['exit_join_m'],
                            'before_m':(end-start)/2,'after_m':(gates[mini+1]-end)/2 if mini<len(gates)-1
                            else (gates[1]-gates[0])/2})
        for point in sector.get('profile',[{'s_m':sector['s_m'],'ratio':1.,'additive':True}]):
            offset=signed*point['ratio']
            if offset:
                if point.get('kind')=='sector_join':
                    anchors.append(dict(id=key,s_m=point['s_m'],kind='sector_join',offset_m=offset,
                                        before_m=point['before_m'],after_m=point['after_m']))
                else:
                    anchors.append({'id':key,'s_m':point['s_m'],'margin_m':abs(offset),
                        'direction':'left' if offset>0 else 'right','additive':point.get('additive',False)})
    return minis,anchors


def collision_impulse(frame,history,now,last_respawn_at=-math.inf):
    """Confirm a brief horizontal force pulse, rather than a high steady load.

    Both sides of a pulse must be observed. This deliberately reports contact
    after recovery starts; no input or speed-planner decision depends on it.
    """
    if now-last_respawn_at<1.:return None
    current_g=math.hypot(frame.ax,frame.az)/9.80665
    possible=False
    for stamp,sample,_ in reversed(history):
        age=now-stamp
        if age<=0.:continue
        if age>.08:break
        peak_g=math.hypot(sample.ax,sample.az)/9.80665
        if sample.az<0. and peak_g>=2.5 and peak_g-current_g>=1.5:
            possible=True;break
    if not possible:return None
    samples=[]
    for stamp,sample,_ in reversed(history):
        age=now-stamp
        if age<=0.:continue  # Worker callers may already have appended this frame.
        if age>.26:break
        samples.append((stamp,sample))
    samples.reverse();samples.append((now,frame))
    if len(samples)<4:return None
    # Try recent peaks after at least one recovery sample. A packet gap is not
    # evidence that a force rose and recovered in a single short interval.
    for peak_index in range(len(samples)-2,0,-1):
        peak_time,peak=samples[peak_index]
        recovery=now-peak_time
        if recovery>.08:break
        if recovery<.008:continue
        peak_g=math.hypot(peak.ax,peak.az)/9.80665
        if peak.az>=0. or peak_g<2.5 or peak_g-current_g<1.5:continue
        for start_index in range(peak_index-1,-1,-1):
            start,before=samples[start_index];duration=now-start
            if duration>.08:break
            if peak_time-start<.008:continue
            segment=samples[start_index:]
            if any(not 0.<b[0]-a[0]<=.05 for a,b in zip(segment,segment[1:])):continue
            if peak_g-math.hypot(before.ax,before.az)/9.80665<1.5:continue
            fraction=(peak_time-start)/duration
            expected_x=before.ax+(frame.ax-before.ax)*fraction
            expected_z=before.az+(frame.az-before.az)*fraction
            pulse_x=peak.ax-expected_x;pulse_z=peak.az-expected_z
            if math.hypot(pulse_x,pulse_z)/9.80665<1.5:continue
            # Retain the established speed-loss/respawn requirements, measured
            # before the impulse rather than from its already-slowed peak.
            antecedents=[(stamp,sample) for stamp,sample in samples[:peak_index]
                         if .08<=peak_time-stamp<=.18]
            if not antecedents:continue
            old_time,old=antecedents[-1]
            loss=old.speed_mps-frame.speed_mps
            if old.speed_mps<4. or loss<.8:continue
            # The controller can itself request a short brake-pressure pulse.
            # A matching longitudinal force pulse is not sufficient contact
            # evidence; preserve lateral shocks, smashables and extra speed loss.
            # Force follows pedal changes with delay. Include the antecedent
            # input interval so a pressure change preceding the g pulse is not
            # mistaken for an uncommanded contact force.
            inputs=[getattr(sample,'brake',0) for stamp,sample in samples if stamp>=old_time]
            commanded_pulse=max(inputs)-min(inputs)>32
            longitudinal=abs(pulse_z)>1.5*abs(pulse_x)
            smash=max(abs(getattr(sample,'smashable_vel_diff',0.)) for _,sample in segment)
            normal_loss=max(0.,*(-sample.az for _,sample in segment))*(now-old_time)
            if commanded_pulse and longitudinal and smash<1. and loss<=1.25*normal_loss+.8:
                continue
            return old,peak_g
    return None


class TrackAwareness:
    """Incremental Rivals telemetry map with a durable session evidence trail."""
    def __init__(self, route, session_folder, persistent_dir):
        self.route = route
        # Geometry arrays are replaced, never mutated, when the active line changes.
        self.source_route = copy(route)
        self.geometry_turns=circuit_turns(route.s,route.source_curvature,route.length,route.closed)
        self.gates=reference_gates(route.file,route.length)
        self.run = Path(session_folder)
        self.run.mkdir(parents=True, exist_ok=True)
        # Map identity uses the reference source itself. Do not mistakenly
        # combine two different recorded racing lines under one generic name.
        key = hashlib.sha256(Path(route.file).read_bytes()).hexdigest()[:20]
        self.key = key
        self.persistent = Path(persistent_dir) / (key + '.json')
        self.session_map = self.run / 'track_awareness.json'
        self.events_file = self.run / 'track_events.jsonl'
        self.events_file.touch(exist_ok=True)
        self.controls_path=checkpoint_controls_path(persistent_dir,key)
        self.saved_margins=route.meta.get('saved_margins',{})
        self.controls=read_controls(self.controls_path,self.saved_margins.get('controls'))
        self.map = self._load()
        recover_marker_steps(self.map,self.run.parent,self.key)
        self.map.setdefault('collisions',[])
        self.controls=migrate_sector_controls(self.controls_path,self.controls,self.map,self.gates,
            self.geometry_turns,route.s,route.source_curvature,route.length,route.closed,
            previous_gates=reference_timing(route.file,route.length,legacy=True)[0])
        self.prev = None
        self.margin_lap=None
        self.adjusted_this_lap=set()
        self.prev_fix = None
        self.prev_time = None
        self.history = deque(maxlen=900)
        legacy=self.map.pop('checkpoint_strength',None)
        if legacy is not None:
            for record in self.map['checkpoint_recovery_waypoints']:record.setdefault('initial_margin',legacy)
        self._apply_line()
        self.last_respawn_at = -float('inf')
        self.last_impact_at = -float('inf')
        self._sequence = 0
        self._map_save_pending=False
        self._map_retry_at=0.
        self._write_map()  # Session includes an initial map, even if no incidents occur.

    def _empty(self):
        return {'schema':'APEX5_RIVALS_TRACK_MAP_V1', 'route_key':self.key,
                'auto_margins':dict(self.saved_margins.get('auto_margins',{})),
                'auto_margin_generation':self.saved_margins.get('controls',{}).get('auto_margin_generation',0),
                'reference_id':str(self.route.meta.get('id') or self.route.file.stem),
                'recording_mode':'RIVALS_NO_TRAFFIC', 'created_utc':utc_now(),
                'updated_utc':utc_now(), 'walls':[], 'checkpoint_recovery_waypoints':[],
                'assumptions':{'gate_geometry':'unknown'}}

    def _load(self):
        if self.persistent.is_file():
            try:
                data=json.loads(self.persistent.read_text(encoding='utf8'))
                if data.get('schema')=='APEX5_RIVALS_TRACK_MAP_V1' and data.get('route_key')==self.key:
                    return data
            except (OSError,ValueError,TypeError):pass
        return self._empty()

    def _write_map(self):
        self.map['updated_utc']=utc_now()
        # A session snapshot is immutable after the session ends and is
        # included in Export Selected Session. Persistent map remains shared.
        try:
            atomic_json(self.persistent,self.map)
            atomic_json(self.session_map,{**self.map,'checkpoint_recovery_waypoints':self.waypoints,
                                          'collisions':visible_waypoints(self.map['collisions'],self.controls),
                                          'racing_line_anchors':self.line_anchors})
        except PermissionError as exc:
            if not self._map_save_pending:
                print(f'[APEX5 MAP] Save temporarily denied; retrying while driving continues: {exc}',flush=True)
            self._map_save_pending=True
            self._map_retry_at=time.monotonic()+.5
            return
        self._map_save_pending=False

    def _emit(self, e):
        self._sequence += 1
        e={'event_id':f'{self.run.name}-{self._sequence:05d}',
           'utc':utc_now(),'schema':'APEX5_TRACK_EVENT_V1', **e}
        with self.events_file.open('a',encoding='utf8') as fh:
            fh.write(json.dumps(e,allow_nan=False,separators=(',',':'))+'\n')
        self._write_map()
        return e

    @property
    def waypoints(self):
        return visible_waypoints(self.map['checkpoint_recovery_waypoints'],self.controls)

    def refresh_controls(self):
        try:controls=read_controls(self.controls_path,self.saved_margins.get('controls'))
        except (OSError,ValueError):controls=self.controls
        if controls!=self.controls:
            self.controls=controls
            self._apply_line()
            self._write_map()
        elif self._map_save_pending and time.monotonic()>=self._map_retry_at:
            self._write_map()

    def _apply_line(self):
        generation=self.controls.get('auto_margin_generation',0)
        if self.map.get('auto_margin_generation',0)!=generation:
            self.map['auto_margins']=deepcopy(current_auto_margins(self.map,self.controls))
            self.map['auto_margin_generation']=generation
        _,self.line_anchors=sector_line_settings(self.gates,self.controls,self.map.get('auto_margins'))
        offsets=self.route.apply_checkpoint_offsets(self.line_anchors)
        self.route.margin_signature=margin_signature(self.key,offsets)
        for record in self.map['checkpoint_recovery_waypoints']:record.pop('active_local_path',None)

    def _respawn(self,old,new,fix,now,displacement):
        fix=self.source_route.locate(new.pos_x,new.pos_y,new.pos_z,fix.s)
        station=float(fix.s)
        location={'x':float(new.pos_x),'y':float(new.pos_y),'z':float(new.pos_z)}
        # Each confirmed respawn is accepted as an authoritative recovery
        # waypoint immediately, WITHOUT waiting for repeated observations.
        existing=None
        for candidate in self.map['checkpoint_recovery_waypoints']:
            pos=candidate.get('position',{})
            try:
                separation=math.hypot(float(pos['x'])-location['x'],float(pos['z'])-location['z'])
                station_gap=abs(float(candidate['s_m'])-station)
                if self.route.closed:station_gap=min(station_gap,self.route.length-station_gap)
                if separation<=2.5 and station_gap<=5.:
                    existing=candidate;break
            except (KeyError,TypeError,ValueError):continue
        if existing is None:
            waypoint={'id':f'checkpoint_recovery_{len(self.map["checkpoint_recovery_waypoints"])+1:04d}',
                      'kind':'checkpoint_recovery_waypoint', 'status':'game_supplied_ideal_restart_position',
                      's_m':round(station,3),'position':location,
                      'direction_yaw_rad':round(float(new.yaw),5),'reference_offset_m':round(float(fix.lateral_m),3),
                      'created_utc':utc_now(),'checkpoint_gate_location':'unknown',
                      'observation_count':1}
            self.map['checkpoint_recovery_waypoints'].append(waypoint)
        else:
            # One respawn already established this waypoint. Further resets
            # update evidence counts without adding overlapping map markers.
            waypoint=existing
            waypoint['observation_count']=int(waypoint.get('observation_count',1))+1
            waypoint['last_seen_utc']=utc_now()
            waypoint['latest_game_position']=location
        correction=self._checkpoint_auto_margin(waypoint)
        return self._emit({'type':'checkpoint_miss_respawn',
            'waypoint_id':waypoint['id'],'recovery_waypoint':waypoint,
            'previous_position':{'x':float(old.pos_x),'y':float(old.pos_y),'z':float(old.pos_z)},
            'previous_progress_m':round(float(self.prev_fix.s),3) if self.prev_fix else None,
            'teleport_distance_m':round(displacement,3),
            'line_correction':correction,'respawn_is_reference_adjustment':False,
            'checkpoint_gate_position':'unknown',
            'confidence':'game_supplied_recovery_waypoint_single_event_sufficient'})

    def _checkpoint_auto_margin(self,waypoint):
        # A reset can arrive between the driver's periodic settings refresh and this miss.
        self.refresh_controls()
        station=waypoint['s_m']
        mini=min(len(self.gates)-1,max(1,bisect_right(self.gates,station)))
        key=f'mini_{mini}'
        # Compare the previous pass and the original recovery point in the same
        # reference coordinates. The pre-teleport frame can be far past the gate.
        def gap(entry):
            delta=abs(entry[2].s-station)
            return min(delta,self.route.length-delta) if self.route.closed else delta
        closest=min((entry for entry in self.history if entry[1].speed_mps>0.),key=gap,default=None)
        missed_offset=0.
        if closest and gap(closest)<=5.:
            frame=closest[1]
            missed_offset=self.source_route.locate(frame.pos_x,frame.pos_y,frame.pos_z,station).lateral_m
        elif key in self.map.get('auto_margins',{}):
            return None  # Repeated adjustments need fresh evidence of the missed side.
        delta=waypoint['reference_offset_m']-missed_offset
        if abs(delta)<.005:return None
        return self._step_auto_margin(station,waypoint['id'],delta,'checkpoint')

    def _step_auto_margin(self,station,marker_id,delta,cause):
        self.refresh_controls()
        if self.controls.get('margins_locked') or not self.controls.get('auto_margins_enabled',True):return None
        if marker_id in self.controls.get(f'reverted_{cause}s',()):return None
        mini=min(len(self.gates)-1,max(1,bisect_right(self.gates,station)))
        affected={f'mini_{mini}'}
        boundary=None
        if cause=='collision':
            count=len(self.gates)-1
            gate=min((mini-1,mini),key=lambda i:abs(self.gates[i]-station))
            if 0<gate<count or self.route.closed:
                owner=gate or count
                neighbor=owner%count+1
                before=self.gates[owner]-self.gates[owner-1]
                after=self.gates[neighbor]-self.gates[neighbor-1]
                if abs(self.gates[gate]-station)<=min(15.,.2*before,.2*after):
                    mini=owner
                    station=self.gates[owner]
                    boundary=owner
                    affected={f'mini_{owner}',f'mini_{neighbor}'}
        key=f'mini_{mini}'
        if affected.intersection(self.adjusted_this_lap):return None
        if affected.intersection(self.controls.get('cleared_auto_margins',[])) or self.controls.get(marker_id,{}).get('deleted'):return None
        used=self.map.setdefault('auto_margins',{})
        previous=used.get(key,{})
        for owner_key,last in used.items():
            if (self.margin_lap is not None and last.get('lap_no')==self.margin_lap
                    and affected.intersection(last.get('affected_minis',[owner_key]))
                    and self.margin_lap_start is not None and last.get('lap_start_ms') is not None
                    and abs(last['lap_start_ms']-self.margin_lap_start)<1500):
                return None
        # A mini can contain separate obstacles. Share the lap budget, but
        # apply the offset where the incident actually occurred.
        points=list(previous.get('points',[previous] if previous else []))
        nearby=[p for p in points if p.get('boundary')==boundary and abs(p['s_m']-station)<=15.]
        previous=min(nearby,key=lambda p:abs(p['s_m']-station),default={})
        old=previous.get('margin_m',0.)*(1 if previous.get('direction')=='left' else -1)
        active=effective_point(previous,(*self.controls.get('reverted_collisions',()),
                                         *self.controls.get('reverted_checkpoints',())))
        active_old=active.get('margin_m',0.)*(1 if active.get('direction')=='left' else -1)
        anchor_station=previous.get('s_m',station)
        manual=[w for w in self.line_anchors if w.get('kind')!='checkpoint_auto']
        route=self.source_route
        offsets=checkpoint_offsets(route.s,route.length,route.closed,manual,route.source_curvature)
        base=float(np.interp(anchor_station,route.s,offsets))
        limit=MAX_CHECKPOINT_MARGIN_M
        sign=math.copysign(1.,delta)
        room=max(0.,min(limit-sign*old,limit-sign*active_old,limit-sign*(base+active_old)))
        next_offset=round(old+sign*min(1.,room),2)
        if next_offset==old:return None
        # Older persisted adjustments were all triggered by checkpoint misses.
        sources=set(previous.get('sources',['checkpoint'] if previous else []))
        sources.add(cause)
        checkpoints=set(previous.get('checkpoint_ids',()))
        if previous and previous.get('cause','checkpoint')=='checkpoint':
            checkpoints.add(previous['waypoint_id'])
        if cause=='checkpoint':checkpoints.add(marker_id)
        correction={'mini':mini,'s_m':anchor_station,'margin_m':abs(next_offset),
                    'direction':'left' if next_offset>0 else 'right','waypoint_id':marker_id,
                    'change_m':round(next_offset-old,2),'cause':cause,'sources':sorted(sources),
                    'checkpoint_ids':sorted(checkpoints)}
        for kind in ('checkpoint','collision'):
            field=kind+'_steps'
            steps=dict(previous.get(field,{}))
            if kind==cause:steps[marker_id]=[*steps.get(marker_id,()),correction['change_m']]
            if steps:correction[field]=steps
        if previous.get('partial_history'):correction['partial_history']=True
        if boundary is not None:
            correction.update(boundary=boundary,affected_minis=sorted(affected))
        if self.margin_lap is not None:
            self.adjusted_this_lap.update(affected)
            correction.update(lap_no=self.margin_lap,lap_start_ms=self.margin_lap_start)
        points=[p for p in points if p is not previous]+[correction]
        used[key]={**correction,'points':points} if len(points)>1 else correction
        self._apply_line()
        return correction

    def _collision(self,frame,fix,now):
        impulse=collision_impulse(frame,self.history,now,self.last_respawn_at)
        if impulse is None:return None
        old,impact=impulse
        previous=self.last_impact_at
        self.last_impact_at=now
        if now-previous<.65:return None
        src=self.source_route.locate(frame.pos_x,frame.pos_y,frame.pos_z,fix.s)
        # Lateral impulse points away from a glancing wall. In the game body
        # frame positive X is right; the path normal is positive to the left.
        side=frame.ax if abs(frame.ax)>abs(frame.az) else src.lateral_m
        sign=-math.copysign(1.,side)
        location={'x':frame.pos_x,'y':frame.pos_y,'z':frame.pos_z}
        self.refresh_controls()
        records=self.map['collisions']
        for record in records:
            if (record['id'] in self.controls.get('retired_collision_ids',())
                    or self.controls.get(record['id'],{}).get('deleted')):continue
            gap=abs(src.s-record['s_m'])
            if self.route.closed:gap=min(gap,self.route.length-gap)
            if (gap<=15. and record.get('impact_side',record.get('line_correction',{}).get('offset_m'))==sign and
                    math.hypot(record['position']['x']-frame.pos_x,record['position']['z']-frame.pos_z)<=15.):
                break
        else:
            record={'id':f'collision_{len(records)+1:04d}','kind':'collision',
                    's_m':round(src.s,3),'position':location,'impact_side':sign,
                    'observation_count':0}
            records.append(record)
        record['observation_count']+=1
        correction=self._step_auto_margin(src.s,record['id'],sign,'collision') if abs(side)>.001 else None
        return self._emit({'type':'collision','marker_id':record['id'],'position':location,
                           'line_correction':correction,
                           'progress_m':round(src.s,3),'impact_g':round(impact,3),
                           'speed_loss_mps':round(old.speed_mps-frame.speed_mps,3)})

    def update(self,frame,fix,now):
        lap=getattr(frame,'lap_no',None)
        if lap!=self.margin_lap:self.adjusted_this_lap.clear()
        self.margin_lap=lap
        self.margin_lap_start=(round(frame.timestamp_ms-frame.cur_lap_time*1000)
                               if hasattr(frame,'timestamp_ms') and hasattr(frame,'cur_lap_time') else None)
        events=[]
        if self.prev is None:
            self.history.clear()
            self.prev=frame;self.prev_fix=fix;self.prev_time=now
            self.history.append((now,frame,fix))
            return events
        dt=float(now-self.prev_time)
        jump=planar_distance(frame,self.prev)
        # Distinguish real teleports from packet gaps and ordinary motion.
        teleport=position_teleport(self.prev,frame,dt)
        if teleport:
            if float(frame.speed_mps)<4. and float(self.prev.speed_mps)>4. and now-self.last_respawn_at>2.:
                events.append(self._respawn(self.prev,frame,fix,now,jump))
                self.last_respawn_at=now
            self.history.clear()
        elif not .004<=dt<.35:
            self.history.clear()
        else:
            hit=self._collision(frame,fix,now)
            if hit:events.append(hit)
        self.prev=frame;self.prev_fix=fix;self.prev_time=now
        self.history.append((now,frame,fix))
        return events
