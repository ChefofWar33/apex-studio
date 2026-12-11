"""Ordered background event processing and storage for an active drive."""
from copy import copy, deepcopy
from bisect import bisect_right
from .v5_sector_layout import sector_number
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from queue import SimpleQueue
from threading import Event, Thread
import csv
import json
import time
import math

from .v5_track_awareness import TrackAwareness, atomic_json, utc_now
from .v5_laps import LapRecorder
from .v5_session_evidence import capture_vehicle
from .v5_vehicle import vehicle_key, vehicle_dir, load_profile, driving_profile
from .v5_online_limits import OnlineLimits
from .v5_grip_observation import LOG_FIELDS  # Historical CSV columns; no grip observer runs.
from .v5_wheel_slip import VehicleWheelSlip, SESSION_FILE as WHEEL_SLIP_SESSION, LOG_FIELDS as WHEEL_SLIP_FIELDS
from .v5_corner_limit_log import CornerLimitLog, LOG_FIELDS as CORNER_LIMIT_FIELDS
from .v5_brake_response import BrakingResponse, LOG_FIELDS as BRAKE_RESPONSE_FIELDS
from .v5_learning_history import observed_signals
from .paths import DATA
from . import settings
from .v5_control import SpeedPlanner, Tune
from .v5_sector_records import SectorRecords
from .v5_sectors import SectorTiming
from .v5_mini_speed_learning import load_trial,incident_minis,overspeed_excess,LINE_LIMIT_M
from .v5_speed_promotion import build_speed_profile,may_adopt_profile
from .v5_trial_memory import read_target_curves,read_record_configuration,milliseconds
from .live_update import LiveUpdates,migrate_runtime,restore_runtime,SKIP
from .v5_pedal_learning import PedalCorrectionLearning


class DriveWorker:
    @property
    def controls(self):return self._control_state[0]

    @controls.setter
    def controls(self,value):self._control_state=(value,getattr(self,'_control_state',(None,None))[1])

    @property
    def runtime_state(self):return self._control_state

    @property
    def wheel_slip(self):return self._wheel_slip

    @property
    def speed_profile_interim(self):return self._speed_profile_interim

    @property
    def initial_code_version(self):return self._updates.initial

    def activate_live_update(self):
        if self._updates.ready is not None:self._send('live_update')

    def rollback_live_update(self,error):self._send('live_rollback',str(error))

    def live_case(self,*case):self._updates.validation_case=case

    def __init__(self,route,folder,fields,session,port,publish_live,*,log_file=None,track_directory=None,tune=None):
        self.controls=(tune or Tune(),None)
        self._settings_stamp=None
        self._active_profile=None
        self._learner=None
        self._pedal_learner=None
        self._mini_trial=None
        self._mini_observed={}
        self._mini_observed_lap=None
        self._mini_observed_generation=None;self._mini_observed_record_id='';self._speed_profile_waiting=False
        self._speed_profile_interim=None
        self._mini_quality={};self._mini_quality_prev=None
        self._mini_candidates={};self._mini_finalized={};self._mini_record_ids={}
        self._corner_limits=CornerLimitLog()
        self._brake_response=None
        self._learning_sector=None
        self._learning_lap=None
        self._last_learning_publish=float('-inf')
        self._lap_learning_changed=False
        self.folder=Path(folder)
        self.log_file=Path(log_file) if log_file is not None else self.folder/'drive.csv'
        self.track_directory=Path(track_directory) if track_directory is not None else DATA/'tracks'
        self.session=deepcopy(session)
        self.publish_live=publish_live
        self.queue=SimpleQueue()
        self.ready=Event()
        self.error=None
        self.closed=False
        self.route=None
        self.waypoint_count=0
        self.last_event=''
        self.gates=()
        self._thread=Thread(target=self._run,args=(copy(route),fields,port),
                            name='APEX5-Event-Storage',daemon=False)
        self._thread.start()
        self.ready.wait()
        if self.error:
            self._thread.join()
            raise RuntimeError(self.error)

    def _send(self,kind,*args):
        if self.error:raise RuntimeError('Drive storage worker failed: '+self.error)
        if self.closed:raise RuntimeError('Drive storage worker is closed')
        self.queue.put((kind,args))

    def record(self,frame,packet,now,grip,row,issued,status=None):
        self._send('record',frame,packet,now,grip,row,issued,status)

    def finish(self,reason,completed=False):
        self._send('finish',reason,completed)

    def reset_events(self):
        self._send('reset')

    def vehicle(self,profile,car):
        self._send('vehicle',deepcopy(profile),car)

    def message(self,text):
        self._send('message',text)

    def close(self):
        if not self.closed:
            self.closed=True
            self.queue.put(None)
        self._thread.join()
        if self.error:raise RuntimeError(self.error)

    @property
    def tune(self):
        return self.controls[0]

    @property
    def learned_profile(self):
        return self.controls[1]

    def _save_session(self):
        atomic_json(self.folder/'session.json',self.session)

    def _invalidate_live_lap(self):
        self._live_invalidate_next_lap=True
        if self._recorder._current:
            self._recorder._current['incident']=True
            self._recorder._current.setdefault('incident_reasons',set()).add('code changed during lap')
        if self._record_book:self._record_clock=self._new_record_clock()
        self._clean_lap_ready=False
        if self._learner:self._learner.reset()

    def _apply_live_update(self):
        candidate=self._updates.ready
        if candidate is None:return
        before=self._control_state;baseline=self._updates.baseline
        stack_size=len(self._live_stack)
        history_size=len(self.session.get('live_code_updates',[]))
        undo=[]
        try:
            self._save_learning()
            before=self._control_state
            undo=migrate_runtime(self,candidate,skip=SKIP)
            self._invalidate_live_lap()
            prepared=self._prepare_profile(self._active_profile,self.tune,force=True) if self._active_profile else None
            candidate.previous_state=before
            self._updates.applied(candidate)
            self.session.setdefault('live_code_updates',[]).append(dict(version=candidate.version,utc=utc_now()))
            self._save_session()
            self._live_stack.append((undo,before,baseline))
            self._control_state=((self.tune,prepared),candidate)
            print('[APEX5 CODE] Activated '+candidate.version,flush=True)
        except Exception as exc:
            restore_runtime(undo);self._control_state=before
            del self._live_stack[stack_size:]
            del self.session.setdefault('live_code_updates',[])[history_size:]
            self._updates.active=before[1];self._updates.baseline=baseline;self._updates.ready=None
            self._updates.error=str(exc);self._updates.state='Rejected; current code retained'
            try:atomic_json(self.folder/'live_code'/'baseline.json',dict(version=before[1].version if before[1] else self._updates.initial,files=baseline))
            except OSError:pass
            print('[APEX5 CODE] Update rejected: '+str(exc),flush=True)

    def _rollback_live_update(self,error):
        if not self._live_stack:return
        undo,before,baseline=self._live_stack.pop()
        restore_runtime(undo)
        self._updates.active=before[1];self._updates.baseline=baseline
        self._updates.error=str(error);self._updates.state='Rolled back to previous code'
        self._invalidate_live_lap()
        prepared=self._prepare_profile(self._active_profile,self.tune,force=True) if self._active_profile else None
        self._control_state=((self.tune,prepared),before[1])
        atomic_json(self.folder/'live_code'/'baseline.json',dict(version=before[1].version if before[1] else self._updates.initial,files=baseline))
        self._updates.event('rolled_back',before[1].version if before[1] else self._updates.initial,str(error))
        print('[APEX5 CODE] Rolled back: '+str(error),flush=True)

    def _vehicle(self,profile,car):
        self._corner_limits.reset()
        if getattr(self,'_record_book',None):self._record_book.flush(force=True)
        self._record_book=None
        self._record_clock=None
        self._clean_lap_ready=False
        self._awareness.prev=None
        self._last_s=None
        self._save_learning()
        self._learner=None
        self._pedal_learner=None
        self._mini_trial=None;self._mini_observed={};self._mini_observed_lap=None
        self._mini_quality={};self._mini_quality_prev=None
        if self._brake_response:
            self._brake_response.save(time.monotonic(),force=True)
        self._brake_response=None
        anna=getattr(self.route,'meta',{}).get('anna_baseline') or {}
        if getattr(self.route,'anna_speeds',None) is not None and anna.get('vehicle')==profile['key']:
            from .v5_anna_baseline import ensure_reference_baseline
            profile=ensure_reference_baseline(self.route.file,car)
        self.controls=(self.tune,None)
        self._active_profile=profile
        self._learning_sector=None
        self._learning_lap=None
        self._last_learning_publish=float('-inf')
        self._lap_learning_changed=False
        if car[0]>0 and 0<car[1]<=999 and car[2] in (0,1,2):
            self._record_book=SectorRecords(car,self._awareness.key,self.gates,self.folder.name)
            self._record_clock=self._new_record_clock()
            loaded=load_profile(*car)
            self._reset_mini_speed(loaded)
            self._reset_pedal_learning(loaded)
            self._publish_learning(loaded)
        self.session['last_car']=vehicle_key(*car)
        self.session['last_vehicle_model']=profile['key']
        try:
            capture_vehicle(self.folder,profile)
            self.session['vehicle_snapshots'][profile['key']]=dict(generation=profile['generation'],
                path='vehicle_models/'+profile['key']+'/snapshot.json')
        except Exception as exc:
            self.session.setdefault('evidence_errors',[]).append(str(exc))
            print('[APEX5 EVIDENCE] Model snapshot failed: '+str(exc),flush=True)
        self._save_session()

    def _new_record_clock(self):
        return SectorTiming(self.gates,on_valid_lap=self._complete_record_lap,on_completed_lap=self._candidate_mini_lap)

    def _candidate_mini_lap(self,lap,car,splits,reasons):
        if self._mini_trial is None:return
        record=self._recorder._current
        ident=self._mini_record_ids.get((lap,car))
        if record and record['lap_no']==lap and vehicle_key(record['ordinal'],record['pi'],record['dt'])==car:
            ident=record['id']
        if ident is None:return
        self._mini_candidates[ident]=dict(lap=lap,car=car,context=self._mini_trial.key,splits=deepcopy(splits),
                                          observed=deepcopy(self._mini_observed),reasons=reasons,
                                          baseline_generation=self._mini_observed_generation,baseline_record_id=self._mini_observed_record_id,
                                          quality=deepcopy(self._mini_quality))
        self._admit_mini_laps()

    def _admit_mini_laps(self):
        ready=self._mini_candidates.keys() & self._mini_finalized.keys()
        for ident in list(ready):
            sample=self._mini_candidates.pop(ident);meta=self._mini_finalized.pop(ident)
            # SectorTiming supplies (milliseconds, colour). Canonicalize only
            # this learning copy; display/record-book callbacks retain theirs.
            sample['splits']={key:milliseconds(value) for key,value in sample['splits'].items()}
            if (self._mini_trial is None or self._active_profile is None
                    or sample['context']!=self._mini_trial.key or sample['car']!=self._active_profile['key']):continue
            reasons={str(r).lower() for r in meta.get('reasons',())}
            if (not meta.get('complete') or any('incomplete' in str(r).lower() for r in sample['reasons'])
                    or reasons-{'collision detected'}):continue
            locations=meta.get('incident_stations',[])
            if not meta.get('valid') and (not reasons or not locations):continue
            affected=incident_minis(self.gates,locations)
            if affected is None:continue
            # A wall-assisted approach/exit is not a clean timing reward.
            # Only cells containing contact receive a speed backoff; adjacent
            # cells merely wait for clean evidence before earning records.
            count=len(self.gates)-1;contaminated=set(affected)
            for mini in affected:
                for neighbor in (mini-1,mini+1):
                    if self.route.closed:contaminated.add((neighbor-1)%count+1)
                    elif 1<=neighbor<=count:contaminated.add(neighbor)
            eligible=set(range(1,len(self.gates)))-contaminated
            memory_updated=False
            clean_lap=bool(meta.get('valid') and not reasons and not affected and not sample['reasons'])
            ms=round(meta['elapsed']*1000)
            source_id=sample.get('baseline_record_id','');source_generation=sample.get('baseline_generation',0)
            if self.tune.mini_sector_learning_enabled and self._mini_trial.memory.needs_pass(
                    sample['splits'],sample['observed'],eligible,clean_lap,ms,source_id):
                try:
                    curves=read_target_curves(meta['csv_path'],self.gates,source_generation,source_id)
                    changed=self._mini_trial.memory.record(sample['splits'],sample['observed'],eligible,clean_lap=clean_lap,
                        lap_ms=ms,lap=sample['lap'],record_id=ident,generation=source_generation,baseline_id=source_id,curves=curves)
                    if changed:
                        memory_updated=True;self._mini_trial.revision+=1
                        self._mini_trial.events.append(dict(outcome='timing memory updated',lap=sample['lap'],record_id=ident,
                            mini_records=sum(kind=='minis' and level=='all_time' for level,kind,_ in changed),
                            sector_records=sum(kind=='sectors' and level=='all_time' for level,kind,_ in changed),
                            lap_record=any(kind=='lap' and level=='all_time' for level,kind,_ in changed)))
                except (OSError,KeyError,TypeError,ValueError) as exc:
                    self._mini_trial.events.append(dict(outcome='timing memory excluded',lap=sample['lap'],record_id=ident,reason=str(exc)))
            record_full=(meta.get('valid') and not reasons and not affected and not sample['reasons']
                  and all(len(sample['observed'].get(i+1,set()))==1
                          and isinstance(sample['quality'].get(i+1,{}).get('max_error_m'),(int,float))
                          and math.isfinite(sample['quality'][i+1]['max_error_m'])
                          and type(sample['splits'].get(i+1)) is int and sample['splits'][i+1]>0
                          for i in range(len(self._mini_trial.states))))
            # A delayed save can still establish a new actual fastest lap even
            # when its source baseline has since been replaced. Its trace must
            # prove one consistent source; never apply old timing scores to new
            # percentages, but don't discard a genuinely faster complete lap.
            if record_full and self.tune.mini_sector_learning_enabled:
                ms=round(meta['elapsed']*1000);fastest=self._mini_trial.fastest_lap_ms
                if fastest is None or ms<fastest:
                    try:
                        speed_profile=build_speed_profile(meta['csv_path'],meta,self.gates,self._active_profile['key'],
                                                          sample.get('baseline_generation',0),sample.get('baseline_record_id',''))
                        speed_profile['geometry_revision']=self.route.geometry_revision
                        speed_profile['context']=self._mini_trial.key
                        if self._mini_trial.promote_speed_profile(speed_profile,sample['splits'],sample['quality']):
                            self._speed_profile_waiting=True;self._save_mini_speed();continue
                    except (OSError,KeyError,TypeError,ValueError) as exc:
                        self._mini_trial.events.append(dict(outcome='speed promotion excluded',lap=sample['lap'],record_id=ident,reason=str(exc)))
            if (self._speed_profile_waiting or sample.get('baseline_generation',0)!=self._mini_trial.baseline_generation
                    or sample.get('baseline_record_id','')!=(self._mini_trial.speed_profile or {}).get('record_id','')):
                if memory_updated:self._save_mini_speed()
                continue
            if affected and self.tune.mini_sector_learning_enabled:
                changed=False
                for mini in affected:changed=self._mini_trial.collision_backoff(mini,sample['lap'],ident) or changed
                if changed:self._save_mini_speed()
            if affected and self.tune.mini_sector_learning_enabled and self._mini_trial.promotion_check_remaining:
                result=self._mini_trial.fail_promotion_check(sample['lap'],ident,'Collision during promoted baseline check')
                if result=='rollback':
                    self._speed_profile_waiting=True;self._save_mini_speed();continue
            full=record_full and all(sample['observed'].get(i+1)=={state['current']} for i,state in enumerate(self._mini_trial.states))
            if full and self.tune.mini_sector_learning_enabled:
                result=self._mini_trial.validate_promotion_lap(round(meta['elapsed']*1000),sample['lap'],ident)
                if result!='ready':
                    if result=='rollback':self._speed_profile_waiting=True
                    self._save_mini_speed();continue
            if self._mini_trial.completed_lap(sample['splits'],sample['observed'],enabled=self.tune.mini_sector_learning_enabled,
                                             lap=sample['lap'],eligible=eligible,incidents=affected,record_id=ident,quality=sample['quality']):
                self._save_mini_speed()
        for mapping in (self._mini_candidates,self._mini_finalized,self._mini_record_ids):
            while len(mapping)>8:mapping.pop(next(iter(mapping)))

    def _reset_mini_speed(self,profile,tune=None):
        tune=tune or self.tune
        car=(profile['ordinal'],profile['pi'],profile['drivetrain'])
        base=tune.speed_trial_start_percent if tune.speed_trial_start_percent is not None else tune.speed_adjustment*100.
        self._mini_trial=load_trial(self.route,self.gates,profile['key'],base,
                                   vehicle_dir(*car),tune.mini_sector_reset)
        self._mini_observed={};self._mini_observed_lap=None
        self._mini_observed_generation=None;self._mini_observed_record_id='';self._speed_profile_waiting=False
        self._speed_profile_interim=None
        if self._mini_trial.benchmark:
            source=DATA/'laps'/'apex'/(self._mini_trial.benchmark['record_id']+'.json')
            try:
                meta=json.loads(source.read_bytes())
                if meta.get('valid') and meta.get('complete') and not meta.get('reasons'):
                    self._mini_trial.fastest_lap_ms=min(self._mini_trial.fastest_lap_ms or float('inf'),round(meta['elapsed']*1000))
                    if (not self._mini_trial.memory.all_time['lap'] and meta.get('reference_id')==self.route.file.stem
                            and meta.get('margin_signature')==getattr(self.route,'margin_signature',None)
                            and vehicle_key(meta['car_ordinal'],meta['car_pi'],meta['drivetrain'])==profile['key']):
                        file=source.with_suffix('.csv');observed,identity=read_record_configuration(file,self.gates)
                        if identity:
                            curves=read_target_curves(file,self.gates,*identity)
                            benchmark=self._mini_trial.benchmark
                            changed=self._mini_trial.memory.record({i+1:ms for i,ms in enumerate(benchmark['times'])},observed,
                                set(range(1,len(self.gates))),clean_lap=True,lap_ms=round(meta['elapsed']*1000),lap=meta['lap_no'],
                                record_id=meta['id'],generation=identity[0],baseline_id=identity[1],curves=curves)
                            if changed:self._mini_trial.events.append(dict(outcome='known fastest lap seeded into timing memory',lap=meta['lap_no'],record_id=meta['id']))
            except (OSError,KeyError,TypeError,ValueError):pass
        self._mini_quality={};self._mini_quality_prev=None
        self._mini_candidates={};self._mini_finalized={};self._mini_record_ids={}
        if self._mini_trial.events:self._mini_trial.save(vehicle_dir(*car),self.folder)

    def _reset_pedal_learning(self,profile):
        car=(profile['ordinal'],profile['pi'],profile['drivetrain'])
        self._pedal_learner=PedalCorrectionLearning(self.route,self.gates,profile['key'],
            vehicle_dir(*car),self.folder,profile['values'].get('Lag',.09))

    def _observe_mini_quality(self,frame,row,mini):
        error=row.get('lateral_error_m')
        if not isinstance(error,(int,float)) or not math.isfinite(error):
            self._mini_quality_prev=None;return
        error=abs(error);stamp=frame.timestamp_ms
        previous=self._mini_quality_prev;run=0.;overspeed_run=0.;limit_run=0.
        excess=overspeed_excess(row.get('speed_kmh'),row.get('target_kmh'))
        # Preserve evidence of an over-fast entry as deviation first develops.
        # The learner acts on it only after this cell breaches its 2 m limit.
        bad_overspeed=error>1. and excess is not None
        if previous and previous[0]==mini and error>1. and previous[2]>1.:
            delta=stamp-previous[1]
            if 0.<delta<=100.:
                run=previous[3]+delta
                if bad_overspeed and len(previous)>5 and previous[4]:overspeed_run=previous[5]+delta
                if error>LINE_LIMIT_M and previous[2]>LINE_LIMIT_M:
                    limit_run=(previous[6] if len(previous)>6 else 0.)+delta
        self._mini_quality_prev=(mini,stamp,error,run,bad_overspeed,overspeed_run,limit_run)
        evidence=self._mini_quality.setdefault(mini,dict(max_error_m=0.,longest_outside_ms=0.,brake_peak=0.))
        evidence['max_error_m']=max(evidence['max_error_m'],error)
        evidence['longest_outside_ms']=max(evidence['longest_outside_ms'],run)
        evidence['longest_limit_excess_ms']=max(evidence.get('longest_limit_excess_ms',0.),limit_run)
        evidence['longest_bad_overspeed_ms']=max(evidence.get('longest_bad_overspeed_ms',0.),overspeed_run)
        if bad_overspeed:evidence['max_bad_overspeed_kmh']=max(evidence.get('max_bad_overspeed_kmh',0.),excess)
        brake=row.get('observed_game_brake',0.)
        if isinstance(brake,(int,float)) and math.isfinite(brake):evidence['brake_peak']=max(evidence['brake_peak'],float(brake))

    def _save_mini_speed(self):
        if self._mini_trial is None or self._active_profile is None:return
        p=self._active_profile;car=(p['ordinal'],p['pi'],p['drivetrain'])
        self._mini_trial.save(vehicle_dir(*car),self.folder)
        self._publish_learning(p)

    def _publish_learning(self,profile):
        profile=driving_profile(deepcopy(profile),getattr(self.route,'meta',{}).get('anna_baseline') or {})
        profile.setdefault('learning_revision',0)
        profile['values'].pop('grip_discovery',None)
        profile['values'].pop('mini_sector_grip',None)
        # Session evidence is temporary. Keep the latest complete profile,
        # rather than duplicating its entire power curve at every revision.
        dest=self.folder/'vehicle_models'/profile['key']/'limits_current.json'
        atomic_json(dest,profile,compact=True)
        # The profile and its prepared envelope cross threads as one object.
        self._active_profile=profile
        self.controls=(self.tune,self._prepare_profile(profile,self.tune))

    def _prepare_profile(self,profile,tune,*,force=False):
        reference=getattr(self.route,'meta',{}).get('anna_baseline') or {}
        profile=driving_profile(profile,reference)
        if self._mini_trial is not None:
            trial=self._mini_trial.snapshot(enabled=tune.mini_sector_learning_enabled)
            if not tune.mini_sector_learning_enabled:
                trial['percents']=[0.]*len(trial['percents'])
            profile['values']['_mini_sector_speed_percent']=trial
            if self._mini_trial.speed_profile and tune.mini_sector_learning_enabled:
                profile['values']['_promoted_speed_profile']=self._mini_trial.speed_profile
            else:profile['values'].pop('_promoted_speed_profile',None)
        profile['values']['_reference_speed_tracking']=not tune.mini_sector_learning_enabled
        if getattr(self,'_pedal_learner',None):
            profile['values']['_pedal_corrections']=self._pedal_learner.snapshot()
        planner=SpeedPlanner()
        previous=self.controls[1]
        def spatial_values(values):
            # Power and gear updates do not change the
            # spatial speed plan. Reuse its immutable arrays in that case.
            result={k:v for k,v in values.items() if k not in ('Pwr','_pedal_corrections')}
            mini=result.get('_mini_sector_speed_percent')
            if mini is not None:
                result['_mini_sector_speed_percent']={'gates':mini['gates'],'percents':mini['percents'],
                    'collision_limits_percent':mini.get('collision_limits_percent')}
            return result
        key=planner.envelope_key(self.route,profile['values'],tune)
        cached=previous[1]._route_cache_key if previous else None
        if (not force and cached and cached[:2]==key[:2] and cached[3:]==key[3:]
                and spatial_values(previous[0]['values'])==spatial_values(profile['values'])):
            planner.adopt_envelope(previous[1])
            planner._route_cache_key=key
        else:
            planner.prepare_envelope(self.route,profile['values'],tune)
        if tune.mini_sector_learning_enabled and self._speed_profile_waiting and previous and not may_adopt_profile(previous[0],profile,False,False):
            self._speed_profile_interim=self._prepare_interim_trial(previous,tune)
        return profile,planner

    def _prepare_interim_trial(self,previous,tune):
        """Fill a queued baseline boundary with a trial on the current baseline."""
        if any(s.get('collision_cap') is not None for s in self._mini_trial.states):return None
        profile=deepcopy(previous[0]);mini=profile['values'].get('_mini_sector_speed_percent')
        if not mini:return None
        values=[]
        for value,state in zip(mini['percents'],self._mini_trial.states):
            current=round(value*10);step=state['step']
            # While a rollback waits for start/finish, test less demand on the
            # unsuccessful baseline rather than pushing it harder once more.
            direction=state['direction'] if self._mini_trial.promotion_check_remaining else -1
            proposal=current+direction*step
            if not -200<=proposal<=400:proposal=current-direction*step
            values.append(max(-200,min(400,proposal))/10.)
        mini.update(percents=values,revision=mini['revision']+1,interim_trial=True)
        planner=SpeedPlanner();planner.prepare_envelope(self.route,profile['values'],tune)
        self._mini_trial.events.append(dict(outcome='interim speed trial prepared',
            baseline_record=mini.get('promoted_speed_record_id'),percents=values))
        return profile,planner

    def _save_learning(self):
        # Apex laps never train or write vehicle parameters.
        return

    def _complete_record_lap(self,lap,car,splits):
        self._record_book.record_lap(lap,car,splits)
        self._clean_lap_ready=True



    def _finish(self,reason,completed):
        if getattr(self,'_record_book',None):self._record_book.flush(force=True)
        if not completed and getattr(self,'_record_clock',None):
            self._record_clock=self._new_record_clock()
            self._clean_lap_ready=False
        self._save_learning()
        if (completed and self._learner and not self.tune.grip_limit_margin and self.tune.vehicle_learning_enabled
                and self._learning_lap is not None and not self._lap_learning_changed):
            profile=self._learner.save(no_changes_lap=self._learning_lap)
            if profile:self._publish_learning(profile)
        if self._learner:self._learner.reset()
        if completed:self._lap_learning_changed=False
        self._learning_sector=None
        record=self._recorder._current
        if record:
            self._mini_record_ids[(record['lap_no'],vehicle_key(record['ordinal'],record['pi'],record['dt']))]=record['id']
        future=self._recorder.finish_async(self._executor,completed,reason)
        if future:self._saving.append(future)
        self._last_s=None

        if self._brake_response:
            self._brake_response.save(time.monotonic(),force=True)
            self._brake_response.reset()

    def _collect(self):
        changed=False
        for future in list(self._saving):
            if not future.done():continue
            self._saving.remove(future)
            try:
                item=future.result()
                if item:
                    self.session['laps'].append(dict(id=item['id'],created=item.get('started'),
                        complete=item.get('complete'),file=item['csv_path']))
                    if self._pedal_learner and self._pedal_learner.complete(item):
                        self._publish_learning(self._active_profile)
                    self._mini_finalized[item['id']]=item
                    self._admit_mini_laps()
                    print('[APEX5] Lap saved: '+item['id'],flush=True)
                    changed=True
            except Exception as exc:
                self.session.setdefault('evidence_errors',[]).append(str(exc))
                print('[APEX5] Lap finalisation error: '+str(exc),flush=True)
                changed=True
        if changed:self._save_session()

    def _refresh_drive_settings(self):
        try:
            stamp=settings.CONFIG.stat().st_mtime_ns
            if stamp!=self._settings_stamp:
                updated=Tune.from_settings(settings.load())
                if (bool(updated.grip_limit_margin)!=bool(self.tune.grip_limit_margin)
                        or updated.vehicle_learning_enabled!=self.tune.vehicle_learning_enabled):
                    # Commit only already accepted full-grip evidence, then
                    # discard the unfinished and unconfirmed observation.
                    if not self.tune.grip_limit_margin:self._save_learning()
                    if self._learner:self._learner.reset()
                    self._learning_sector=None
                if (updated.speed_trial_start_percent!=self.tune.speed_trial_start_percent
                        or updated.mini_sector_reset!=self.tune.mini_sector_reset) and self._active_profile:
                    self._reset_mini_speed(self._active_profile,updated)
                    self._record_clock=self._new_record_clock()
                prepared=self.learned_profile
                if prepared:
                    prepared=self._prepare_profile(self._active_profile,updated)
                self.controls=(updated,prepared)
                self._settings_stamp=stamp
        except (OSError,ValueError):
            pass  # Keep the last valid tune during a failed settings read.



    def _record(self,frame,packet,now,grip,row,issued,status):
        start=time.perf_counter_ns()
        if self._learner:
            self._learner.last_log_timing={}
        if self._learning_lap!=frame.lap_no:
            self._learning_lap=int(frame.lap_no)
            self._lap_learning_changed=False
        aw=self._awareness
        if now-self._last_controls>=1.:
            self._updates.poll()
            self._refresh_drive_settings()
            aw.refresh_controls()
            self._last_controls=now
        fix=aw.route.locate(frame.pos_x,frame.pos_y,frame.pos_z,self._last_s,
                           window_m=max(24.,frame.speed_mps*.75))
        self._last_s=fix.s
        events=aw.update(frame,fix,now)
        if self._live_invalidate_next_lap:
            self._live_invalid_lap=int(frame.lap_no);self._live_invalidate_next_lap=False
        mixed_code=int(frame.lap_no)==self._live_invalid_lap
        geometry_changed=aw.route.geometry_revision!=self.route.geometry_revision
        if geometry_changed:
            self.route=copy(aw.route)
            if self._active_profile:
                self._reset_mini_speed(self._active_profile)
                self._reset_pedal_learning(self._active_profile)
                self._record_clock=self._new_record_clock()
                self._publish_learning(self._active_profile)
        if (self._mini_trial and int(row.get('speed_baseline_generation',0))==self._mini_trial.baseline_generation
                and row.get('speed_baseline_record_id','')==(self._mini_trial.speed_profile or {}).get('record_id','')):
            self._speed_profile_waiting=False;self._speed_profile_interim=None
        if getattr(self,'_record_clock',None):
            if row.get('controller_state')=='TRACK' and not row.get('manual_override'):
                from .v5_track_awareness import collision_impulse
                incident=mixed_code or bool(events) or collision_impulse(frame,aw.history,now,aw.last_respawn_at) is not None
                self._record_clock.sample(int(frame.lap_no),frame.cur_lap_time,fix.s,frame.timestamp_ms,
                                          self._active_profile['key'],incident)
                self._record_book.flush()
            else:
                self._record_clock=self._new_record_clock()
                self._clean_lap_ready=False
        if self._mini_observed_lap!=frame.lap_no:
            self._mini_observed={};self._mini_observed_lap=int(frame.lap_no)
            self._mini_observed_generation=int(row.get('speed_baseline_generation',0))
            self._mini_observed_record_id=row.get('speed_baseline_record_id','')
            self._mini_quality={};self._mini_quality_prev=None
        value=row.get('mini_sector_speed_percent')
        if (row.get('controller_state')=='TRACK' and not row.get('manual_override')
                and isinstance(value,(float,int)) and math.isfinite(value)):
            station=float(row.get('progress_m',fix.s))
            mini=min(len(self.gates)-1,max(1,bisect_right(self.gates,station)))
            self._mini_observed.setdefault(mini,set()).add(round(value*10))
            self._observe_mini_quality(frame,row,mini)
        else:self._mini_quality_prev=None
        changed=False
        if self._mini_trial and not geometry_changed and not mixed_code and not row.get('manual_override'):
            for event in events:
                if event['type'] not in ('collision','checkpoint_miss_respawn'):continue
                if row.get('controller_state')!='TRACK' and not (event['type']=='checkpoint_miss_respawn' and row.get('controller_state')=='RESPAWN_LAUNCH'):continue
                station=event.get('previous_progress_m') if event['type']=='checkpoint_miss_respawn' else event.get('progress_m')
                station=fix.s if station is None else station
                mini=min(len(self.gates)-1,max(1,bisect_right(self.gates,station)))
                changed=self._mini_trial.incident(mini,int(frame.lap_no),enabled=self.tune.mini_sector_learning_enabled) or changed
            if changed:self._save_mini_speed()
        if any(e['type']=='checkpoint_miss_respawn' for e in events):self._last_s=None
        learning_enabled=False
        # Keep lap telemetry, incidents and timing. No grip, gearing, limiter,
        # power or brake-response training/observation buffers are updated.
        if aw.route.geometry_revision!=self.route.geometry_revision:
            self.route=copy(aw.route)
        self.waypoint_count=len(aw.waypoints)
        if events:
            self.session['track_event_count']+=len(events)
            self.last_event=events[-1]['type']
            self._save_session()
            for event in events:
                print('[APEX5 MAP] '+event['type']+' '+event['event_id'],flush=True)
        row.update(track_event_type=';'.join(e['type'] for e in events),
                   track_event_id=';'.join(e['event_id'] for e in events),
                   track_event_details=json.dumps(events,separators=(',',':')) if events else '',
                   teleport_or_respawn=int(any(e['type']=='checkpoint_miss_respawn' for e in events)),
                   mapped_checkpoint_count=self.waypoint_count,
                   event_worker_ms=round((time.perf_counter_ns()-start)/1e6,4))
        row.update(pitch_rad=frame.pitch,roll_rad=frame.roll,
                   vertical_acceleration_g=frame.ay/9.80665,
                   suspension_mean=(frame.susp_fl+frame.susp_fr+frame.susp_rl+frame.susp_rr)/4.,
                   suspension_left_minus_right=(frame.susp_fl+frame.susp_rl-frame.susp_fr-frame.susp_rr)/2.)
        if 'logic_version' in self._writer.fieldnames:row.setdefault('logic_version',self._updates.status()['version'])
        row['code_update_mixed_lap']=int(mixed_code)
        if self._recorder._current is None:self._recorder.begin(frame,crossed_start=bool(issued.get('crossed_start')))
        if mixed_code:
            self._recorder._current['incident']=True
            self._recorder._current.setdefault('incident_reasons',set()).add('code changed during lap')
        if events:
            self._recorder._current['incident']=True
            reasons=self._recorder._current.setdefault('incident_reasons',set())
            reasons.update('collision detected' if e['type']=='collision' else 'checkpoint missed' for e in events)
        for event in events:
            if event['type']=='collision':
                station=event.get('progress_m')
                self._recorder._current.setdefault('incident_stations',[]).append(
                    dict(reason='collision',start_m=station,end_m=station,time_s=frame.cur_lap_time))
        self._recorder.append(frame,packet,decision=issued)
        if self._learner:
            row.update({key:round(value,4) for key,value in self._learner.last_log_timing.items()
                        if key in self._writer.fieldnames})
        self._wheel_slip.observe(frame)
        # Preserve the actual sample used for this command even if radius
        # calibration completed on this worker after that command was sent.
        row.update(getattr(frame,'derived_wheel_slip',None) or self._wheel_slip.log(frame))
        if self._pedal_learner:self._pedal_learner.observe(row)
        self._writer.writerow(row)
        if status is not None:
            status['code_update']=self._updates.status()
            status['learning_enabled']=learning_enabled
            if self._pedal_learner:
                status['pedal_correction_learning']=self._pedal_learner.status(
                    self.tune.pedal_correction_learning_enabled and not self.tune.mini_sector_learning_enabled)
            status['mini_sector_speed_learning']=self._mini_trial.snapshot(enabled=self.tune.mini_sector_learning_enabled) if self._mini_trial else None
            status['speed_profile_activation_pending']=self._speed_profile_waiting
            prepared=self.learned_profile
            status['anna_baseline']=prepared[0]['values'].get('anna_baseline') if prepared else None
            if self._learner:
                status['learning_pending_windows']=self._learner.windows
                status['learning_observations']=observed_signals(self._learner.current_observations)
                status['learning_frame_observations']=self._learner.current_frame_observations
            status.update(last_track_event=events[-1]['type'] if events else '',
                          mapped_checkpoint_count=self.waypoint_count)
            print('[APEX5 LIVE] '+json.dumps(status,separators=(',',':')),flush=True)
            self._live_available=self.publish_live(self.folder/'live.json',status,self._live_available)
            self._file.flush()

    def _run(self,route,fields,port):
        self._file=None
        self._executor=ThreadPoolExecutor(max_workers=1,thread_name_prefix='APEX5-Lap-Save')
        self._saving=[]
        self._recorder=LapRecorder(port,lambda *_:None,mode='apex')
        self._recorder.session_id='apex5_'+self.folder.name
        self._recorder.reference_id=self.session['reference_id']
        self._live_available=True
        self._last_s=None
        self._last_controls=0.
        try:
            self._awareness=TrackAwareness(route,self.folder,self.track_directory)
            self.route=copy(self._awareness.route)
            self.gates=tuple(self._awareness.gates)
            self.waypoint_count=len(self._awareness.waypoints)
            self.session['track_map_key']=self._awareness.key
            self._updates=LiveUpdates(self.folder)
            self._live_stack=[]
            self._live_invalidate_next_lap=False;self._live_invalid_lap=None
            self._wheel_slip=VehicleWheelSlip(self.folder)
            atomic_json(self.folder/WHEEL_SLIP_SESSION,{})
            self.session['wheel_slip_calibrations']=WHEEL_SLIP_SESSION
            self._file=self.log_file.open('w',newline='',encoding='utf8')
            self._writer=csv.DictWriter(self._file,fieldnames=(*fields, *LOG_FIELDS, *WHEEL_SLIP_FIELDS, *CORNER_LIMIT_FIELDS, *BRAKE_RESPONSE_FIELDS))
            self._writer.writeheader()
            self._save_session()
            self.ready.set()
            while True:
                message=self.queue.get()
                if message is None:break
                kind,args=message
                try:
                    if kind=='record':self._record(*args)
                    elif kind=='vehicle':self._vehicle(*args)
                    elif kind=='finish':
                        self._corner_limits.reset()
                        self._finish(*args)
                    elif kind=='live_update':self._apply_live_update()
                    elif kind=='live_rollback':self._rollback_live_update(*args)
                    elif kind=='reset':
                        if self._brake_response:self._brake_response.reset()
                        self._corner_limits.reset()
                        self._awareness.prev=None
                        self._last_s=None
                    elif kind=='message':print(args[0],flush=True)
                except Exception as exc:
                    if not self._live_stack:raise
                    self._rollback_live_update(exc)
                self._collect()
        except Exception as exc:
            self.error=str(exc)
            print('[APEX5 STORAGE] '+str(exc),flush=True)
        finally:
            self.ready.set()
            # Attempt every cleanup step even if an earlier save fails.
            steps=[lambda:self._finish('driver disengaged',False),
                   lambda:self._executor.shutdown(wait=True),self._collect]
            if hasattr(self,'_awareness'):steps.append(self._awareness._write_map)
            if hasattr(self,'_wheel_slip'):steps.append(self._wheel_slip.save)
            if self._file:steps.append(self._file.close)
            for step in steps:
                try:step()
                except Exception as exc:self._save_error(exc)
            self.session['ended_utc']=utc_now()
            try:self._save_session()
            except Exception as exc:self._save_error(exc)

    def _save_error(self,exc):
        self.error=self.error or str(exc)
        print('[APEX5 STORAGE] Final save failed: '+str(exc),flush=True)
