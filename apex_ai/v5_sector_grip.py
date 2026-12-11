"""Two-phase grip learning: fixed car curve, then timed local targets."""
from bisect import bisect_right
from collections import deque
from copy import deepcopy
import math
import uuid
from datetime import datetime,timezone

from .v5_control_types import clip
from .v5_grip import grip_g, MAX_GRIP_G
from .v5_sequence_trials import ConnectedGripTrials,connected_groups,SLOWER_TOLERANCE_MS
from .v5_collision_evidence import CollisionEvidence

CLOSE_MEAN_M=.50
CLOSE_MAX_M=3.50
CONFIRM_MS=250
UNATTRIBUTED_IMPACT='<unattributed>'
GRIP_FIELDS=('Grp','Dwf','grip_curve','grip_limit_observations','grip_limit_curve',
             'grip_limit_fit','outside_grip_ceilings','online_grip_ceilings','grip_curve_raise_g')


def curve_ready(values):
    points=values.get('grip_limit_observations',{})
    return len({float(v) for v,p in points.items()
                if p.get('windows',0)>=4 or p.get('front_confirmed')})>=3


def local_grip_offset(station,values):
    local=values.get('mini_sector_grip') or {}
    gates=local.get('gates',())
    if not gates:return 0.
    i=min(len(gates)-2,max(0,bisect_right(gates,station)-1))
    return local['offsets_g'][i]


class SectorGripLearning:
    def __init__(self,gates,*,locked=False,route=None):
        self.gates=tuple(gates)
        self.horizons=self.connected_horizons(route)
        self.pass_history=deque(maxlen=len(gates)-1)
        self.sequence_trials=ConnectedGripTrials(connected_groups(route,gates)) if route is not None else None
        self.rows=[dict(best_ms=None,best_grip_g=None,best_speed_mps=None,
                       target_g=None,anchor_speed_mps=None,offset_g=0.,held=False,hold_reason=None,impact_markers=[],passes=0)
                   for _ in range(len(gates)-1)]
        self.active=False
        self.vehicle_locked=locked
        self.revision=0
        self.events=deque(maxlen=128)
        self.pending=deque()
        self.best_lap_ms=None
        self.previous=None
        self.part=None
        self.lap_valid=False
        self.lap_error=0.
        self.lap_duration=0.
        self.lap_max=0.
        self.ready_at_start=False
        self.activation_candidate=None
        self.base_grip=None
        self.deleted_collisions=set()
        self.collision_evidence=CollisionEvidence(gates[-1],closed=getattr(route,'closed',True))
        self._collision_run=uuid.uuid4().hex
        self._collision_visit=None
        self._collision_lap=None
        self._collision_epoch=0
        self._collision_lap_valid=False
        self._control_clean_ms=0

    def connected_horizons(self,route):
        """Follow bends until a sustained straight separates their outcomes."""
        n=len(self.gates)-1
        if route is None:return [1]*n
        import numpy as np
        step=2.
        stations=np.arange(0.,self.gates[-1],step)
        curvature=np.abs(np.interp(stations,route.s[:-1],route.curv))
        # Forty metres with less than ~2.3 degrees of heading change
        # separates connected bends, regardless of their direction.
        straight=curvature<.001
        result=[]
        for i in range(n):
            start=self.gates[i+1]
            run=0.;end=None
            for delta in np.arange(0.,self.gates[-1],step):
                station=(start+delta)%self.gates[-1]
                if straight[min(len(straight)-1,int(station/step))]:run+=step
                else:run=0.
                if run>=40.:
                    end=start+delta;break
            # Include at least the following mini: its entry/exit can expose
            # a locally quicker sector that compromised the next corner.
            count=2
            if end is not None:
                while count<n and self.gates[(i+count)%n]+(self.gates[-1] if i+count>=n else 0.)<end:
                    count+=1
            else:count=n
            result.append(min(n,count))
        return result

    def _commit(self,part):
        offsets=[row['offset_g'] for row in self.rows]
        self.collision_evidence.clean_pass(self,part)
        if offsets!=[row['offset_g'] for row in self.rows]:part=dict(part,mixed_offsets=True)
        if self.sequence_trials is None:
            self._commit_local(part)
            return
        self._commit_local(part,learn=False)
        self.sequence_trials.commit(self,part)

    def _event(self,kind,mini,**data):
        self.revision+=1
        event=dict(sequence=self.revision,utc=datetime.now(timezone.utc).isoformat(timespec='milliseconds'),kind=kind,mini=mini,**data)
        self.events.append(event)
        return event

    def planner_data(self,values):
        offsets=[]
        for row in self.rows:
            offset=(row['offset_g']+grip_g(row['anchor_speed_mps'],self.base_grip)-grip_g(row['anchor_speed_mps'],values)
                    if self.active else 0.)
            offset=round(offset,5)
            offsets.append(offset)
        return dict(gates=self.gates,offsets_g=offsets)

    def sync_deleted_collisions(self,deleted):
        """Deleting a marker releases only holds attributable to that marker."""
        deleted=set(deleted)
        if deleted==self.deleted_collisions:return False
        self.deleted_collisions=deleted
        before=self.revision
        self.collision_evidence.deleted(self,deleted)
        changed=self.revision!=before
        for mini,row in enumerate(self.rows,1):
            markers=set(row['impact_markers'])
            remaining=markers-deleted
            if markers==remaining:continue
            row['impact_markers']=sorted(remaining)
            if row['hold_reason']=='impact' and not remaining:
                row.update(held=False,hold_reason=None)
                self._event('released',mini,reason='collision marker deleted',
                            target_g=row['target_g'],offset_g=row['offset_g'])
            else:
                self._event('impact_hold_updated',mini,reason='another collision still holds this sector',
                            target_g=row['target_g'],offset_g=row['offset_g'])
            changed=True
        return changed

    def inherit_impact_holds(self,previous):
        # A reference-margin edit invalidates timing comparisons, but other
        # undeleted collision markers still explain their existing holds.
        for row,old in zip(self.rows,previous.rows):
            if old['hold_reason']!='impact':continue
            for name in ('held','hold_reason','impact_markers','offset_g','anchor_speed_mps','target_g','impact_penalty_g'):
                if name in old:row[name]=deepcopy(old[name])

        self.collision_evidence.spots=deepcopy([s for s in previous.collision_evidence.spots if s['confirmed']])

    def _adjust(self,row,delta,speed=None):
        if speed is not None:row['anchor_speed_mps']=speed
        base=grip_g(row['anchor_speed_mps'],self.base_grip)
        row['offset_g']=round(clip(round(row['offset_g']+delta,2),.35-base,MAX_GRIP_G-base),5)
        row['target_g']=round(clip(base+row['offset_g'],.35,MAX_GRIP_G),5)

    def activate(self,values,reason='vehicle grip already locked',**details):
        if self.active:return False
        self.active=True;self.vehicle_locked=True
        self.base_grip={k:deepcopy(values[k]) for k in GRIP_FIELDS if k in values}
        for row in self.rows:
            row['anchor_speed_mps']=row['best_speed_mps'] if row['best_speed_mps'] is not None else 0.
            self._adjust(row,.01)
        if self.part:self.part['complete']=False
        self._event('activated',None,reason=reason,**details)
        return True

    def _start(self,mini,elapsed,grip,speed,*,complete=True,error=0.):
        self.part=dict(mini=mini,start=elapsed,grip=grip,speed=speed,
                       complete=complete,impact=False,impact_markers=[],trial_active=self.active,
                       max_error_m=abs(error),offsets_g=[r['offset_g'] for r in self.rows],visit=self._collision_visit,collision_clean=self._collision_lap_valid)

    def _queue(self,elapsed,tick):
        part=self.part
        if part and part['complete'] and elapsed>part['start']:
            self.pending.append(dict(part,ms=round((elapsed-part['start'])*1000),tick=tick))

    def _hold(self,mini,grip,speed,reason,*,marker_ids=(),split_ms=None,max_error_m=None):
        row=self.rows[mini-1]
        added=set()
        if self.active and reason=='impact':
            added=(set(marker_ids or (UNATTRIBUTED_IMPACT,))-self.deleted_collisions)-set(row['impact_markers'])
            row['impact_markers']=sorted(set(row['impact_markers'])|added)
            if not row['impact_markers']:return
        if row['hold_reason']=='impact' and added:
            self._event('impact_hold_updated',mini,reason='additional collision',
                        target_g=row['target_g'],offset_g=row['offset_g'])
        if not self.active or row['hold_reason']=='impact' or (row['held'] and reason!='impact'):return
        old=row['target_g']
        if not row['held']:
            before=row['offset_g']
            self._adjust(row,-.02,speed)
            if reason=='impact':row['impact_penalty_g']=round(before-row['offset_g'],5)
        row.update(held=True,hold_reason=reason)
        details={}
        if split_ms is not None:details['ms']=split_ms
        if max_error_m is not None:details['max_error_m']=max_error_m
        self._event('held',mini,reason=reason,old_g=old,target_g=row['target_g'],offset_g=row['offset_g'],**details)

    def _commit_local(self,part,*,learn=True):
        mini=part['mini'];row=self.rows[mini-1]
        if part['impact']:return  # Holds are applied only after repeat-impact confirmation.
        row['passes']+=1
        previous_best=row['best_ms']
        successful=previous_best is None or part['ms']<previous_best+SLOWER_TOLERANCE_MS
        faster=previous_best is not None and part['ms']<previous_best
        if successful:
            if previous_best is None or part['ms']<=previous_best:
                row.update(best_ms=part['ms'],best_grip_g=part['grip'],best_speed_mps=part['speed'])
            if learn and self.active and part['trial_active'] and row['hold_reason']!='impact':
                retry=row['held']
                self._adjust(row,.04 if faster else .01,part['speed'])
                row.update(held=False,hold_reason=None)
                self._event('increased',mini,reason=('faster clean split' if faster else 'unchanged/first clean split')+(' · retry after slowdown' if retry else ''),
                            ms=part['ms'],target_g=row['target_g'],offset_g=row['offset_g'])
        elif learn and self.active and part['trial_active'] and part.get('max_error_m',0.)>=1.:
            self._hold(mini,part['grip'],part['speed'],'slower split',
                       split_ms=part['ms'],max_error_m=part['max_error_m'])

    def _finish_lap(self,elapsed,tick):
        if not (self.lap_valid and self.ready_at_start and self.lap_duration>0.):return
        mean=self.lap_error/self.lap_duration
        if mean>CLOSE_MEAN_M or self.lap_max>CLOSE_MAX_M:return
        ms=round(elapsed*1000)
        if self.best_lap_ms is not None and ms>self.best_lap_ms and not self.active:
            self.activation_candidate=dict(tick=tick,lap_ms=ms,best_lap_ms=self.best_lap_ms,
                                           mean_error_m=mean,max_error_m=self.lap_max)
        self.best_lap_ms=min(self.best_lap_ms or ms,ms)

    def observe(self,frame,station,grip,values,*,error,enabled,impacts=(),clean=True,collision_eligible=True,prediction_ready=False,paused=False):
        """Interpolate actual timing gates; discard incomplete/reset/paused passes."""
        if paused:
            self.previous=None;self.part=None;self.pending.clear();self.pass_history.clear()
            self.lap_valid=False;self.activation_candidate=None
            self._collision_lap_valid=False;self._control_clean_ms=0
            if self.sequence_trials:self.sequence_trials.buffers.clear()
            return False
        before=self.revision
        tick=int(frame.timestamp_ms);lap=int(frame.lap_no);elapsed=float(frame.cur_lap_time)
        speed=float(frame.speed_mps);old=self.previous;length=self.gates[-1]
        live=enabled and frame.is_race_on and frame.race_position>0
        if not live:
            self._collision_lap_valid=False;self._control_clean_ms=0
            self.previous=None;self.part=None;self.pending.clear();self.pass_history.clear();self.lap_valid=False
            self.activation_candidate=None
            if self.sequence_trials:self.sequence_trials.interrupt(self)
            return self.revision!=before
        if old and tick==old[3]:return False
        dt=((tick-old[3])&0xffffffff)/1000. if old else 0.
        continuous=old is not None and 0.<dt<=.5 and live
        if lap!=self._collision_lap:
            if self._collision_lap is not None and lap<self._collision_lap:self._collision_epoch+=1
            self._collision_lap=lap
            self._collision_visit=f'{self._collision_run}:{self._collision_epoch}:{lap}'
            self._collision_lap_valid=bool(live and collision_eligible and elapsed<=.5 and station<=min(25.,self.gates[1]))
        if not collision_eligible or (old is not None and not continuous):
            self._collision_lap_valid=False;self._control_clean_ms=0
        elif continuous:self._control_clean_ms+=round(dt*1000)
        # A late collision report can invalidate a split waiting at its exit.
        for impact in impacts:
            self.activation_candidate=None
            position=impact['progress_m'] if isinstance(impact,dict) else impact
            marker=impact.get('marker_id') or UNATTRIBUTED_IMPACT if isinstance(impact,dict) else UNATTRIBUTED_IMPACT
            mini=min(len(self.rows),max(1,bisect_right(self.gates,position)))
            sample=None
            if self.part and self.part['mini']==mini:
                self.part['impact']=True;sample=self.part
                self.part['impact_markers']=sorted(set(self.part['impact_markers'])|{marker})
            for pending in self.pending:
                if pending['mini']==mini:
                    pending['impact']=True;sample=pending
                    pending['impact_markers']=sorted(set(pending['impact_markers'])|{marker})
            self.lap_valid=False
            row=self.rows[mini-1]
            used=sample['grip'] if sample else (row['target_g'] if row['target_g'] is not None else grip)
            at_speed=sample['speed'] if sample else (row['anchor_speed_mps'] or speed)
            if self._collision_lap_valid and self._control_clean_ms>=1000:
                confirmed=self.collision_evidence.hit(self,position,mini,marker,self._collision_visit,at_speed)
                if confirmed and self.sequence_trials:self.sequence_trials.impact(self,confirmed)
        while self.pending and ((tick-self.pending[0]['tick'])&0xffffffff)>=CONFIRM_MS:
            self._commit(self.pending.popleft())
        if self.activation_candidate and ((tick-self.activation_candidate['tick'])&0xffffffff)>=CONFIRM_MS:
            candidate=self.activation_candidate;self.activation_candidate=None
            if prediction_ready:
                self.activate(values,'validated grip, close tracking, slower lap',**{k:v for k,v in candidate.items() if k!='tick'})
        if continuous and lap==old[0] and old[2]>=length-8. and station<min(self.gates[1],old[2]) and elapsed>=old[1]:
            if self.part:self.part['max_error_m']=max(self.part['max_error_m'],abs(error))
            self._queue(elapsed,tick)
            self._finish_lap(elapsed,tick)
            self.part=None;self.lap_valid=False
            self.previous=(lap,elapsed,length,tick,error)
            return self.revision!=before
        crossing_lap=(continuous and lap==old[0]+1 and old[2]>=length-8. and station<self.gates[1])
        if crossing_lap:
            finish=old[1]+dt-elapsed
            if old[1]<=finish<=old[1]+.5:
                fraction=(length-old[2])/max(1e-9,length-old[2]+station)
                gate_error=old[4]+fraction*(error-old[4])
                if self.part:self.part['max_error_m']=max(self.part['max_error_m'],abs(gate_error))
                self._queue(finish,tick)
                self._finish_lap(finish,tick)
            self.part=None
        if old is None or lap!=old[0]:
            at_start=live and elapsed<=.5 and station<=min(25.,self.gates[1])
            self.lap_valid=bool(at_start and clean)
            self.lap_error=self.lap_duration=self.lap_max=0.
            self.ready_at_start=curve_ready(values)
            self._start(1,0.,grip,speed,complete=at_start,error=error)
            old=(lap,0.,0.,tick,error)
            continuous=live and at_start
        elif (not continuous or not clean or station<old[2]-2.
              or station-old[2]>3.+speed*max(dt,.001)*1.5 or elapsed<old[1]):
            self.lap_valid=False
            if not continuous or not collision_eligible:
                self._collision_lap_valid=False;self._control_clean_ms=0
            self.pending.clear()
            self.pass_history.clear()
            if self.sequence_trials:self.sequence_trials.interrupt(self)
            self.part=None
        if live and continuous and station>=old[2] and elapsed>=old[1]:
            self.lap_error+=abs(error)*max(0.,elapsed-old[1])
            self.lap_duration+=max(0.,elapsed-old[1])
            self.lap_max=max(self.lap_max,abs(error))
            mini=min(len(self.rows),max(1,bisect_right(self.gates,old[2])))
            if self.part is None:self._start(mini,old[1],grip,speed,complete=False,error=old[4])
            for gate in range(mini,len(self.gates)):
                if self.gates[gate]>station:break
                fraction=(self.gates[gate]-old[2])/max(1e-9,station-old[2])
                crossing=old[1]+fraction*(elapsed-old[1])
                gate_error=old[4]+fraction*(error-old[4])
                if self.part:self.part['max_error_m']=max(self.part['max_error_m'],abs(gate_error))
                self._queue(crossing,tick)
                if gate<len(self.rows):self._start(gate+1,crossing,grip,speed,error=gate_error)
            if self.part:
                if self.sequence_trials:
                    members=self.sequence_trials.members_by_mini[self.part['mini']]
                    if any(self.part['offsets_g'][i]!=self.rows[i]['offset_g'] for i in members):
                        self.part['mixed_offsets']=True
                self.part.update(grip=grip,speed=speed,max_error_m=max(self.part['max_error_m'],abs(error)))
        self.previous=(lap,elapsed,station,tick,error)
        return self.revision!=before

    def restore(self,state,values,*,foreign=False):
        if not state.get('active') or list(state.get('gates',()))!=list(self.gates):return False
        rows=state.get('rows',[])
        if len(rows)!=len(self.rows):return False
        self.active=True;self.vehicle_locked=True
        self.base_grip=deepcopy(state.get('base_grip') or {k:values[k] for k in GRIP_FIELDS if k in values})
        self.rows=deepcopy(rows)
        if state.get('horizons')!=self.horizons:
            for row in self.rows:row.pop('linked_best_ms',None)
        self.revision=int(state.get('revision',0))
        self.best_lap_ms=state.get('best_close_lap_ms')
        self.events.extend(state.get('events',()))
        if foreign:
            self.base_grip={k:deepcopy(values[k]) for k in GRIP_FIELDS if k in values}
            self.best_lap_ms=None;self.events.clear()
            for row in self.rows:
                row.pop('linked_best_ms',None)
                row.update(best_ms=None,best_grip_g=None,best_speed_mps=None,passes=0,
                           held=False,hold_reason=None,impact_markers=[])
                self._adjust(row,0)
        if not foreign:
            self.collision_evidence.restore(state.get('collision_evidence'))
            if 'collision_evidence' not in state:
                for mini,row in enumerate(self.rows,1):
                    if row['hold_reason']=='impact':
                        self._adjust(row,row.get('impact_penalty_g',.02))
                        row.update(held=False,hold_reason=None,impact_markers=[],impact_penalty_g=0.)
                        self._event('released',mini,reason='legacy hold lacked repeat-impact evidence',
                                    target_g=row['target_g'],offset_g=row['offset_g'])
        if self.sequence_trials:
            for row in self.rows:
                if row['hold_reason']!='impact':row.update(held=False,hold_reason=None)
            if not foreign:self.sequence_trials.restore(self,state.get('sequence_trials') or {})
        return True

    def snapshot(self):
        return dict(collision_evidence=self.collision_evidence.snapshot(),sequence_trials=self.sequence_trials.snapshot() if self.sequence_trials else None,horizons=self.horizons,gates=list(self.gates),base_grip=deepcopy(self.base_grip),active=self.active,vehicle_grip_locked=self.vehicle_locked,revision=self.revision,
                    best_close_lap_ms=self.best_lap_ms,rows=deepcopy(self.rows),events=list(self.events))
