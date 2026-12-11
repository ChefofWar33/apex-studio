"""Timing-first parallel mini-sector speed trials with complete rollback."""
from copy import deepcopy
from pathlib import Path
import hashlib,json,math
import numpy as np
from .v5_trial_memory import TrialMemory

FILE='mini_sector_speed_learning.json'
SCHEMA=9
LOW=-200;HIGH=400
LINE_LIMIT_M=2.
LINE_LIMIT_MS=50.
RETRY_CLEAN_PASSES=0
TIME_TOLERANCE_MS=25
INITIAL_TRIAL_STEP=20
COLLISION_CLEAN_PASSES=3

def overspeed_excess(speed_kmh,target_kmh):
    """Return meaningful overspeed; reject absent or invalid target data."""
    if not all(isinstance(v,(int,float)) and math.isfinite(v) for v in (speed_kmh,target_kmh)):return None
    if target_kmh<=0.:return None
    excess=speed_kmh-target_kmh
    return excess if excess>max(5.,target_kmh*.03) else None

def context_key(route,gates,vehicle,base_percent):
    identity=(vehicle,str(Path(route.file).resolve()),getattr(route,'meta',{}).get('anna_baseline',{}).get('sha256'),
              tuple(round(float(s),5) for s in gates),round(base_percent,1))
    digest=hashlib.sha256(json.dumps(identity,sort_keys=True).encode());digest.update(route.xyz.tobytes())
    return digest.hexdigest()

def incident_minis(gates,locations):
    """Localize impacts to crossed timing cells; unknown locations are unsafe."""
    from bisect import bisect_right
    count=len(gates)-1;length=gates[-1];result=set()
    for event in locations:
        try:
            start=float(event['start_m']);end=float(event['end_m'])
            if not math.isfinite(start) or not math.isfinite(end):return None
        except (KeyError,TypeError,ValueError):return None
        start=max(0.,min(length,start));end=max(0.,min(length,end))
        first=min(count,max(1,bisect_right(gates,start)))
        last=min(count,max(1,bisect_right(gates,end)))
        if end>=start:result.update(range(first,last+1))
        elif start>length*.9 and end<length*.1:result.update(range(first,count+1));result.update(range(1,last+1))
        else:result.update((first,last))
    return result

class MiniSectorSpeedLearning:
    """Time wins over line accuracy; never lose the fastest clean configuration."""
    def __init__(self,key,gates,base_percent,saved=None,*,groups=None,closed=True):
        self.reference_file=None;self.vehicle=None;self.geometry_key=None;self.reference_speeds=None
        self.key=key;self.gates=tuple(float(s) for s in gates);self.closed=bool(closed)
        self.base_percent=round(float(base_percent),1);self.revision=0;self.events=[]
        self.benchmark=None;self.phase='baseline'
        self.memory=TrialMemory(gates)
        self.speed_profile=None;self.previous_baseline=None;self.baseline_generation=0
        self.fastest_lap_ms=None;self.promotion_failures=0;self.promotion_check_remaining=0
        base=max(LOW,min(HIGH,round(self.base_percent*10)))
        self.states=[self._state(base) for _ in range(len(gates)-1)]
        if saved:
            try:
                if saved['key']!=key or len(saved['states'])!=len(self.states):raise ValueError()
                if type(saved['revision']) is not int or saved['revision']<0:raise ValueError()
                if saved['schema'] in (7,8,SCHEMA):
                    states=deepcopy(saved['states'])
                    for state in states:
                        if any(type(state[k]) is not int or not LOW<=state[k]<=HIGH for k in ('current','best')):raise ValueError()
                        if state['step'] not in (1,2,5,10,20) or state['direction'] not in (-1,1):raise ValueError()
                        if state['cooldown'] not in (0,1) or type(state['failures']) is not int or state['failures']<0:raise ValueError()
                        if state['best_ms'] is not None and (type(state['best_ms']) is not int or state['best_ms']<=0):raise ValueError()
                        if state['phase'] not in ('baseline','trial','holding','validation','awaiting evidence','upper limit','lower limit','collision recovery'):raise ValueError()
                        state.setdefault('collision_cap',None);state.setdefault('collision_clean_passes',0)
                        state.setdefault('collision_strikes',0);state.setdefault('collision_record',None)
                        if state['collision_cap'] is not None and (type(state['collision_cap']) is not int or not LOW<=state['collision_cap']<=HIGH):raise ValueError()
                        if any(type(state[k]) is not int or state[k]<0 for k in ('collision_clean_passes','collision_strikes')):raise ValueError()
                    if saved.get('initial_trial_step',10)!=INITIAL_TRIAL_STEP:
                        for state in states:
                            if state['step']==10:state['step']=INITIAL_TRIAL_STEP
                    benchmark=deepcopy(saved.get('benchmark'))
                    if benchmark is not None:self._validate_benchmark(benchmark)
                    if saved['phase'] not in ('baseline','trial','validation','holding'):raise ValueError()
                    self.states=states;self.benchmark=benchmark;self.phase=saved['phase']
                    self.revision=saved['revision']
                    self.fastest_lap_ms=(saved['fastest_lap_ms'] if 'fastest_lap_ms' in saved else (benchmark['total_ms'] if benchmark else None))
                    self.geometry_key=saved.get('geometry_key')
                    if saved['schema'] in (8,SCHEMA):
                        from .v5_speed_promotion import validate_speed_profile
                        validate_speed_profile(saved.get('speed_profile'),self.gates,saved.get('vehicle'))
                        self.speed_profile=deepcopy(saved.get('speed_profile'))
                        self.previous_baseline=deepcopy(saved.get('previous_baseline'))
                        if self.previous_baseline:
                            if saved.get('initial_trial_step',10)!=INITIAL_TRIAL_STEP:
                                for state in self.previous_baseline.get('states',[]):
                                    if state['step']==10:state['step']=INITIAL_TRIAL_STEP
                            validate_speed_profile(self.previous_baseline.get('profile'),self.gates,saved.get('vehicle'))
                            if self.previous_baseline.get('benchmark'):self._validate_benchmark(self.previous_baseline['benchmark'])
                        self.baseline_generation=int(saved.get('baseline_generation',0))
                        if saved.get('trial_memory'):self.memory=TrialMemory(self.gates,saved['trial_memory'])
                        self.promotion_failures=int(saved.get('promotion_failures',0))
                        self.promotion_check_remaining=int(saved.get('promotion_check_remaining',0))
                        if self.baseline_generation<0 or not 0<=self.promotion_failures<=2 or not 0<=self.promotion_check_remaining<=2:raise ValueError()
                elif 1<=saved['schema']<SCHEMA:
                    values=[s['current'] if saved['schema']==6 else s['best'] for s in saved['states']]
                    if any(type(v) is not int or not LOW<=v<=HIGH for v in values):raise ValueError()
                    self.states=[self._state(v) for v in values];self.revision=saved['revision']+1
                    self.events.append(dict(outcome='migrated',detail='Timing takes priority; removed automatic line-error backoffs'))
                else:raise ValueError()
            except (KeyError,TypeError,ValueError,OverflowError):pass
        for state in self.states:
            state['cooldown']=0
            if state.get('collision_cap') is not None:state['current']=min(state['current'],state['collision_cap'])
        if self.previous_baseline:
            for state in self.previous_baseline.get('states',[]):state['cooldown']=0
        active_id=(self.speed_profile or {}).get('record_id','')
        if self.memory.current['baseline_id']!=active_id:self.memory.switch_baseline(active_id)
        if saved and saved.get('hold_laps',1) and self.benchmark:
            ready={i+1 for i,state in enumerate(self.states) if state['phase'] in ('holding','validation')}
            if ready:self._propose(ready,{},None,None)

    @staticmethod
    def _state(value):
        return dict(current=value,best=value,safe=None,best_ms=None,step=INITIAL_TRIAL_STEP,direction=1,cooldown=0,
                    failures=0,phase='baseline',last_error_m=None,last_delta_ms=None,decision='Awaiting comparable timings',
                    collision_cap=None,collision_clean_passes=0,collision_strikes=0,collision_record=None)

    def _validate_benchmark(self,benchmark):
        n=len(self.states)
        if any(len(benchmark[k])!=n for k in ('values','times','errors')):raise ValueError()
        if any(type(v) is not int or not LOW<=v<=HIGH for v in benchmark['values']):raise ValueError()
        if any(type(t) is not int or t<=0 for t in benchmark['times']):raise ValueError()
        if any(not isinstance(e,(float,int)) or not math.isfinite(e) or e<0 for e in benchmark['errors']):raise ValueError()
        if benchmark['total_ms']!=sum(benchmark['times']):raise ValueError()

    @property
    def trials(self):
        minis=[i for i,state in enumerate(self.states) if state['phase']=='trial']
        return [dict(minis=minis,members=list(minis),warmup=False)] if minis else []

    @property
    def active(self):
        trials=self.trials
        return dict(trials[0],mini=trials[0]['minis'][0]) if trials else None

    @staticmethod
    def _bad_line(quality,i):
        evidence=quality.get(i+1,{})
        return (evidence.get('max_error_m',0.)>LINE_LIMIT_M
                and evidence.get('longest_limit_excess_ms',0.)>=LINE_LIMIT_MS)

    def _window(self,i):
        # A local approach/corner/exit comparison, never a whole connected group.
        # Include at most the adjacent approach cell to account for preview braking.
        n=len(self.states);window=[i]
        if i>0 or self.closed:window.insert(0,(i-1)%n)
        if i+1<n or self.closed:window.append((i+1)%n)
        return list(dict.fromkeys(window))

    def _remember(self,values,times,quality,lap,record_id):
        self.benchmark=dict(values=list(values),times=list(times),errors=[quality[i+1]['max_error_m'] for i in range(len(values))],
                            total_ms=sum(times),lap=lap,record_id=record_id)
        for i,state in enumerate(self.states):
            state.update(best=values[i],safe=values[i],best_ms=times[i])
        self.events.append(dict(lap=lap,record_id=record_id,outcome='fastest configuration saved',lap_ms=sum(times),
                                percents=[v/10. for v in values]))

    def _reject(self,i,reason,lap,record_id,delta=None):
        state=self.states[i];previous=state['current'];best=state['best']
        if state.get('collision_cap') is not None:best=min(best,state['collision_cap'])
        # Reverse the unsuccessful trial, rather than subtracting forever.
        if previous!=best:state['direction']=-1 if previous>best else 1
        else:state['direction']=-state['direction']
        state.update(current=best,step={20:10,10:5,5:2,2:1,1:1}[state['step']],cooldown=RETRY_CLEAN_PASSES,
                     failures=state['failures']+1,phase='trial',last_delta_ms=delta,decision=reason)
        self.events.append(dict(lap=lap,record_id=record_id,mini=i+1,outcome='trial rolled back',reason=reason,
                                previous_percent=previous/10.,percent=best/10.,delta_ms=delta))

    def collision_backoff(self,mini,lap,record_id):
        """One local reduction per collision lap; never reverse back into a wall."""
        state=self.states[mini-1]
        if record_id and state.get('collision_record')==record_id:return False
        previous=state['current'];cap=state.get('collision_cap')
        strikes=state.get('collision_strikes',0)+1
        step=INITIAL_TRIAL_STEP*min(4,2**min(2,strikes-1))
        target=max(LOW,min(previous,state['best'],cap if cap is not None else HIGH)-step)
        state.update(current=target,collision_cap=target,collision_clean_passes=0,
            collision_strikes=strikes,collision_record=record_id,direction=-1,step=1,cooldown=0,
            failures=state['failures']+1,phase='collision recovery',decision='Collision: reduced locally; require 3 clean passes before retry')
        self.events.append(dict(outcome='collision recovery backoff',mini=mini,lap=lap,record_id=record_id,
            previous_percent=previous/10.,percent=target/10.,strikes=strikes,clean_passes_required=COLLISION_CLEAN_PASSES))
        self.revision+=1
        return True

    def _carry_collision_caps(self,source,old_profile,new_profile,destination):
        """Preserve actual capped speed when a promoted baseline changes units."""
        def curve(profile):
            return (profile['stations'],profile['speed_mps']) if profile else self.reference_speeds
        if not any(s.get('collision_cap') is not None for s in source):return True
        old,new=curve(old_profile),curve(new_profile)
        if old is None or new is None:return False
        for i,state in enumerate(source):
            cap=state.get('collision_cap')
            if cap is None:continue
            start,end=self.gates[i:i+2]
            axis=np.linspace(start,end,max(3,math.ceil((end-start)/2.5)+1))
            allowed=np.interp(axis,*old)*(1.+cap/1000.)
            base=np.interp(axis,*new)
            limit=math.floor(float(np.min(allowed/np.maximum(.01,base)-1.))*1000.+1e-8)
            if limit<LOW:return False  # Cannot undo recovery to satisfy a new baseline.
            target=destination[i];existing=target.get('collision_cap')
            limit=min(HIGH,limit,existing if existing is not None else HIGH)
            target.update(collision_cap=limit,collision_clean_passes=0,collision_strikes=state.get('collision_strikes',0),
                collision_record=state.get('collision_record'),current=min(target['current'],limit),phase='collision recovery')
        return True

    def _propose(self,usable,quality,lap,record_id):
        for i,state in enumerate(self.states):
            if i+1 not in usable:continue
            cap=state.get('collision_cap')
            if cap is not None:
                if state.get('collision_clean_passes',0)<COLLISION_CLEAN_PASSES:
                    state.update(current=min(state['current'],cap),phase='collision recovery',
                        decision=f"Collision recovery: {state.get('collision_clean_passes',0)}/3 clean passes")
                    continue
                proposal=min(HIGH,min(state['current'],cap)+min(5,state['step']))
                previous=state['current']
                state.update(current=proposal,collision_cap=proposal,collision_clean_passes=0,collision_strikes=0,
                    direction=1,phase='trial',decision='Small upward retry after 3 clean passes')
                self.events.append(dict(outcome='collision recovery retry',mini=i+1,lap=lap,record_id=record_id,
                    previous_percent=previous/10.,percent=proposal/10.))
                continue
            if state['cooldown']:
                state['cooldown']-=1
            # Continue tolerated trials, but compare every pass to the measured
            # fastest configuration so 25ms cannot accumulate lap after lap.
            proposal=state['current']+state['direction']*state['step']
            if not LOW<=proposal<=HIGH:
                state['direction']=-state['direction'];proposal=state['current']+state['direction']*state['step']
            proposal=max(LOW,min(HIGH,proposal));previous=state['current']
            state.update(current=proposal,phase='trial',decision='Testing speed for better time; line error is diagnostic')
            self.events.append(dict(lap=lap,record_id=record_id,mini=i+1,outcome='speed trial started',
                                    percent=proposal/10.,previous_percent=previous/10.,direction=state['direction']))
        self.phase='trial'

    def completed_lap(self,splits,observed,*,enabled=True,lap=None,eligible=None,incidents=(),record_id=None,quality=None):
        if not enabled:return False
        n=len(self.states);eligible=set(range(1,n+1)) if eligible is None else set(eligible)
        incidents=set(incidents);quality=quality or {};values=[s['current'] for s in self.states]
        times=[];usable=set()
        for i in range(n):
            record=splits.get(i+1);ms=record[0] if isinstance(record,(tuple,list)) else record;times.append(ms)
            error=quality.get(i+1,{}).get('max_error_m')
            if (i+1 in eligible and i+1 not in incidents and type(ms) is int and ms>0 and observed.get(i+1)=={values[i]}
                    and isinstance(error,(int,float)) and math.isfinite(error) and error>=0):
                usable.add(i+1);self.states[i]['last_error_m']=round(error,3)
        full=len(usable)==n
        for mini in incidents:self.collision_backoff(mini,lap,record_id)
        for i,state in enumerate(self.states):
            if (state.get('collision_cap') is not None and i+1 in usable
                    and all(j+1 in usable for j in self._window(i))):
                state['collision_clean_passes']=state.get('collision_clean_passes',0)+1
        if self.benchmark is None:
            if full:
                self._remember(values,times,quality,lap,record_id);self._propose(usable,quality,lap,record_id)
            else:
                for state in self.states:state.update(phase='awaiting evidence',decision='Waiting for a complete clean timing baseline')
                # A new context may not have any incident-free complete lap yet.
                # Real impacts can still lower their own cell so it can establish
                # one. Line deviation alone never invokes this fallback.
                # The collision backoff above already changed only its own cell.
            self.revision+=1;return True
        reference=self.benchmark;delta=sum(times)-reference['total_ms'] if full else None
        rejected=set();retained=set()
        for i,state in enumerate(self.states):
            if i+1 in incidents:
                rejected.add(i);continue
            window=self._window(i)
            if any(j+1 not in usable for j in window):
                state.update(phase='awaiting evidence',decision='Waiting for clean approach/corner/exit timings');continue
            local=sum(times[j]-reference['times'][j] for j in window)
            following=(i+1)%n if i+1<n or self.closed else None
            downstream=times[following]-reference['times'][following] if following is not None else 0
            state['last_delta_ms']=local
            changed=values[i]!=reference['values'][i]
            # Faster lines are retained even beyond 2m. Reject meaningful timing
            # losses and a faster mini that sacrifices its exit by >=25ms.
            if changed and (local>=TIME_TOLERANCE_MS or downstream>=TIME_TOLERANCE_MS):
                self._reject(i,'Approach/corner/exit time regressed' if local>=TIME_TOLERANCE_MS else 'Following mini lost at least 25 ms',lap,record_id,local)
                rejected.add(i)
            elif changed:retained.add(i)
        baseline_id=(self.speed_profile or {}).get('record_id','')
        winners=self.memory.sector_winners(baseline_id)
        for sector,members in enumerate(self.memory.groups,1):
            winner=winners.get(str(sector))
            if not winner or not set(members)<=usable:continue
            current_ms=sum(times[i-1] for i in members)
            if current_ms-winner['ms']<TIME_TOLERANCE_MS:continue
            reference_ms=sum(reference['times'][i-1] for i in members)
            if winner['ms']>reference_ms+TIME_TOLERANCE_MS:continue
            restored={}
            for entry in winner['mini_combo']:
                i=entry['mini']-1;target=round(entry['percent']*10)
                cap=self.states[i].get('collision_cap')
                if cap is not None:target=min(target,cap)
                if self.states[i]['current']!=target:
                    if i not in rejected:self._reject(i,'Full sector slower than its recorded winning combination',lap,record_id,current_ms-winner['ms'])
                    self.states[i]['current']=target;rejected.add(i);retained.discard(i)
                    restored[i+1]=target/10.
            if restored:self.events.append(dict(outcome='sector winning combination restored before next trial',lap=lap,record_id=record_id,
                sector=sector,source_record=winner['record_id'],percents=restored,delta_ms=current_ms-winner['ms']))
        if full and delta<0:
            # Store the actually driven vector, not a synthetic mix of winners.
            # It remains available even when downstream guards request validation.
            self._remember(values,times,quality,lap,record_id)
            for i in rejected:
                # A faster whole lap outranks extra deviation; downstream timing
                # guards still test the rollback before accepting its mixture.
                cap=self.states[i].get('collision_cap')
                self.states[i]['current']=min(reference['values'][i],cap if cap is not None else HIGH)
        if full and delta>=TIME_TOLERANCE_MS and not rejected:
            # The complete lap is the final guard against locally attractive
            # changes that lose time in combination. Start the next test now.
            for i,state in enumerate(self.states):
                if values[i]!=reference['values'][i]:self._reject(i,'Complete lap slower than fastest clean configuration',lap,record_id,delta)
        if usable or incidents:self._propose(usable-incidents,quality,lap,record_id)
        else:self.phase='baseline'
        self.events.append(dict(lap=lap,record_id=record_id,outcome='timing decision',lap_delta_ms=delta,
                                rejected_minis=[i+1 for i in sorted(rejected)],phase=self.phase))
        self.revision+=1;return True

    def promote_speed_profile(self,profile,splits,quality):
        from .v5_speed_promotion import validate_speed_profile
        validate_speed_profile(profile,self.gates,self.vehicle)
        if self.fastest_lap_ms is not None and profile['lap_ms']>=self.fastest_lap_ms:return False
        next_states=[self._state(0) for _ in self.states]
        if not self._carry_collision_caps(self.states,self.speed_profile,profile,next_states):
            self.events.append(dict(outcome='speed promotion deferred for collision recovery',record_id=profile['record_id']))
            return False
        previous_states=[self._state(s['best'] if s['best_ms'] is not None else s['current']) for s in self.states]
        for new,old in zip(previous_states,self.states):
            new.update(best_ms=old['best_ms'],safe=old['safe'],step=old['step'])
            for key in ('collision_cap','collision_clean_passes','collision_strikes','collision_record'):new[key]=old.get(key)
            if new.get('collision_cap') is not None:new['current']=min(new['current'],new['collision_cap'])
        previous_benchmark=deepcopy(self.benchmark)
        winner=self.memory.current.get('lap')
        if winner and winner['baseline_id']==(self.speed_profile or {}).get('record_id',''):
            previous_benchmark=dict(values=[round(v*10) for v in winner['configuration']],times=winner['mini_times'],
                                    errors=[quality[i+1]['max_error_m'] for i in range(len(self.states))],
                                    total_ms=sum(winner['mini_times']),lap=winner['lap'],record_id=winner['record_id'])
            for i,state in enumerate(previous_states):state.update(current=previous_benchmark['values'][i],best=previous_benchmark['values'][i],safe=previous_benchmark['values'][i],best_ms=previous_benchmark['times'][i])
        self.previous_baseline=dict(profile=self.speed_profile,benchmark=previous_benchmark,states=previous_states,
                                    trial_memory_current=deepcopy(self.memory.current))
        self.speed_profile=deepcopy(profile);self.baseline_generation+=1
        self.memory.switch_baseline(profile['record_id'])
        self.fastest_lap_ms=profile['lap_ms'];self.promotion_failures=0;self.promotion_check_remaining=2
        self.states=next_states
        times=[splits[i+1][0] if isinstance(splits[i+1],(tuple,list)) else splits[i+1] for i in range(len(self.states))]
        self._remember([0]*len(self.states),times,quality,profile['lap'],profile['record_id'])
        for state in self.states:
            if state.get('collision_cap') is not None:state['current']=min(state['current'],state['collision_cap'])
        for state in self.states:state.update(phase='trial',cooldown=0,decision='Winning speeds promoted; adjustments reset before the next trial')
        self._propose(set(range(1,len(self.states)+1)),{},profile['lap'],profile['record_id'])
        self.revision+=1
        self.events.append(dict(outcome='speed profile promoted',lap=profile['lap'],record_id=profile['record_id'],
                                lap_ms=profile['lap_ms'],generation=self.baseline_generation,reset_percent=0.))
        return True

    def validate_promotion_lap(self,lap_ms,lap,record_id):
        """Check promoted speed outcomes while trials continue without a hold lap."""
        if not self.speed_profile or not self.promotion_check_remaining:return 'ready'
        delta=lap_ms-self.speed_profile['lap_ms']
        if delta<TIME_TOLERANCE_MS:
            self.promotion_check_remaining=0;self.promotion_failures=0
            self.events.append(dict(outcome='promoted baseline verified',lap=lap,record_id=record_id,delta_ms=delta))
            return 'ready'
        return self.fail_promotion_check(lap,record_id,'Clean lap slower than promoted baseline',delta)

    def fail_promotion_check(self,lap,record_id,reason,delta=None):
        if not self.speed_profile or not self.promotion_check_remaining:return 'ready'
        self.promotion_failures+=1;self.promotion_check_remaining-=1;self.revision+=1
        if self.promotion_failures<2:
            self.events.append(dict(outcome='promoted baseline regression observed; trials continue',lap=lap,record_id=record_id,delta_ms=delta,reason=reason))
            return 'ready'
        previous=self.previous_baseline
        if not previous:return 'ready'
        restored=deepcopy(previous['states'])
        if not self._carry_collision_caps(self.states,self.speed_profile,previous['profile'],restored):
            self.events.append(dict(outcome='baseline rollback deferred for collision recovery',lap=lap,record_id=record_id))
            return 'ready'
        failed=self.speed_profile['record_id']
        self.speed_profile=previous['profile'];self.benchmark=previous['benchmark'];self.states=restored
        self.memory.switch_baseline((self.speed_profile or {}).get('record_id',''),previous.get('trial_memory_current'))
        self.previous_baseline=None;self.baseline_generation+=1;self.promotion_check_remaining=0;self.promotion_failures=0
        for state in self.states:state.update(phase='trial',cooldown=0)
        self._propose(set(range(1,len(self.states)+1)),{},lap,record_id)
        self.revision+=1
        self.events.append(dict(outcome='speed profile rolled back',lap=lap,record_id=record_id,
                                failed_profile=failed,delta_ms=delta,reason=reason,generation=self.baseline_generation))
        return 'rollback'

    def incident(self,mini,lap,*,enabled=True):
        return False

    def snapshot(self,*,enabled=True,persist=False):
        states=deepcopy(self.states)
        result=dict(schema=SCHEMA,key=self.key,reference_file=self.reference_file,vehicle=self.vehicle,gates=list(self.gates),
                    base_percent=self.base_percent if persist or not self.speed_profile else 0.,revision=self.revision,enabled=enabled,states=states,
                    phase=self.phase,active=deepcopy(self.active),trials=deepcopy(self.trials),benchmark=deepcopy(self.benchmark),
                    collision_limits_percent=[s.get('collision_cap')/10. if s.get('collision_cap') is not None and (enabled or persist) else None for s in self.states],
                    collision_clean_passes_required=COLLISION_CLEAN_PASSES,
                    line_limit_m=LINE_LIMIT_M,line_limit_ms=LINE_LIMIT_MS,retry_clean_passes=RETRY_CLEAN_PASSES,
                    hold_laps=0,initial_trial_step=INITIAL_TRIAL_STEP,timing_tolerance_ms=TIME_TOLERANCE_MS,scoring='timing_first',percents=[s['current']/10. for s in states],
                    best_percents=[s['best']/10. if s['best_ms'] is not None else None for s in states],
                    best_ms=[s['best_ms'] for s in states],baseline_generation=self.baseline_generation,
                    fastest_lap_ms=self.fastest_lap_ms,promotion_failures=self.promotion_failures,
                    promotion_check_remaining=self.promotion_check_remaining,
                    promoted_speed_record_id=self.speed_profile['record_id'] if self.speed_profile else None,
                    promoted_speed_lap_ms=self.speed_profile['lap_ms'] if self.speed_profile else None,
                    geometry_key=self.geometry_key,trial_memory=self.memory.snapshot(persist))
        if persist:result.update(speed_profile=deepcopy(self.speed_profile),previous_baseline=deepcopy(self.previous_baseline))
        return result

    def save(self,vehicle_folder,session_folder):
        from .v5_vehicle import atomic_json,utc_now
        path=Path(vehicle_folder)/FILE
        try:document=json.loads(path.read_bytes())
        except (OSError,ValueError):document={}
        if not isinstance(document,dict) or document.get('schema') not in (1,2) or not isinstance(document.get('contexts'),dict):document=dict(schema=1,contexts={})
        document['schema']=1;document['contexts'][self.key]=self.snapshot(persist=True)
        atomic_json(path,document,compact=True);atomic_json(Path(session_folder)/FILE,self.snapshot(persist=True),compact=True)
        if self.events:
            with (Path(session_folder)/'mini_sector_speed_events.jsonl').open('a',encoding='utf-8') as stream:
                for event in self.events:stream.write(json.dumps(dict(utc=utc_now(),vehicle=self.vehicle,context=self.key,revision=self.revision,**event))+'\n')
            self.events.clear()

def recover_fastest(trial,route,vehicle,base_percent,runs):
    """One-time migration from retained, matching clean recordings only.

    This runs at driver initialization, never on the control thread. Reconstruct
    an actually driven vector; never synthesize a 'best' from unrelated sectors.
    """
    import csv
    from bisect import bisect_right
    import numpy as np
    from .v5_vehicle import vehicle_key
    if context_key(route,trial.gates,vehicle,base_percent)!=trial.key.rsplit('_',1)[0]:return False
    candidates=[]
    for folder in sorted(Path(runs).glob('*'),reverse=True)[:6]:
        try:
            saved=json.loads((folder/FILE).read_bytes())
            session=json.loads((folder/'session.json').read_bytes())
            context=json.loads((folder/'reference_context.json').read_bytes())
            if (saved.get('key')!=trial.key or saved.get('gates')!=list(trial.gates)
                    or context.get('sector_gates_m')!=list(trial.gates)
                    or Path(session['reference_file']).resolve()!=Path(route.file).resolve()):continue
            records=[]
            for entry in session.get('laps',[]):
                file=Path(entry['file']);meta=json.loads(file.with_suffix('.json').read_bytes())
                if (meta.get('valid') and meta.get('complete') and not meta.get('reasons')
                        and not meta.get('incident_stations') and meta.get('reference_id')==Path(route.file).stem
                        and (not getattr(route,'margin_signature',None) or meta.get('margin_signature')==route.margin_signature)
                        and vehicle_key(meta['car_ordinal'],meta['car_pi'],meta['drivetrain'])==vehicle):records.append((file,meta))
            # A latest context cannot identify an older geometry after edits.
            # Be conservative when a session used multiple racing lines.
            if len({m.get('margin_signature') for _,m in records})!=1:continue
            candidates.extend((float(meta['elapsed']),file,meta) for file,meta in records)
        except (OSError,KeyError,TypeError,ValueError):continue
    for elapsed,file,meta in sorted(candidates,key=lambda item:item[0]):
        try:
            times=[];stations=[];values=[set() for _ in trial.states];errors=[0.]*len(values)
            with file.open(encoding='utf-8-sig',newline='') as stream:
                for row in csv.DictReader(stream):
                    t=float(row['lap_t']);station=float(row['reference_progress_m'])
                    value=float(row['mini_sector_speed_percent']);base=float(row['mini_sector_speed_base_percent'])
                    error=abs(float(row['reference_offset_m']))
                    if not all(map(math.isfinite,(t,station,value,base,error))) or round(base,1)!=round(base_percent,1):raise ValueError()
                    if row.get('command_state')!='APEX5':raise ValueError()
                    # Recorder may append the finish frame with wrapped station
                    # and next lap's settings. It is a timing endpoint, not a
                    # second observation of mini 1 in this completed lap.
                    if times and stations[-1]>trial.gates[-1]-10. and station<10. and abs(t-elapsed)<.02:
                        times.append(t);stations.append(trial.gates[-1]);continue
                    if times and (t<=times[-1] or t-times[-1]>.1 or station<stations[-1]-2.):raise ValueError()
                    i=min(len(values)-1,max(0,bisect_right(trial.gates,station)-1))
                    values[i].add(round(value*10));errors[i]=max(errors[i],error)
                    times.append(t);stations.append(station)
            if (len(times)<3 or times[0]>.1 or stations[0]>10. or trial.gates[-1]-stations[-1]>10.
                    or elapsed-times[-1]>.1 or any(len(v)!=1 for v in values)):continue
            vector=[next(iter(v)) for v in values]
            if any(not LOW<=v<=HIGH for v in vector):continue
            crossings=np.interp(trial.gates,[0.,*np.maximum.accumulate(stations),trial.gates[-1]],[0.,*times,elapsed])
            ticks=[round(1000*t) for t in crossings]
            splits=[b-a for a,b in zip(ticks,ticks[1:])]
            if any(t<=0 for t in splits):continue
            trial._remember(vector,splits,{i+1:dict(max_error_m=e) for i,e in enumerate(errors)},meta['lap_no'],meta['id'])
            for i,state in enumerate(trial.states):state.update(current=vector[i],phase='trial',cooldown=0,decision='Restored fastest matching clean configuration')
            trial._propose(set(range(1,len(trial.states)+1)),{},None,None);trial.revision+=1
            trial.events.append(dict(outcome='fastest retained lap restored',lap=meta['lap_no'],record_id=meta['id'],lap_ms=sum(splits)))
            return True
        except (OSError,KeyError,TypeError,ValueError,OverflowError):continue
    return False


def load_trial(route,gates,vehicle,base_percent,folder,reset=0):
    key=context_key(route,gates,vehicle,base_percent)+'_'+str(reset)
    geometry_key=context_key(route,gates,vehicle,0.)
    contexts={}
    try:
        document=json.loads((Path(folder)/FILE).read_bytes());contexts=document.get('contexts',{}) if isinstance(document,dict) else {}
        saved=contexts.get(key) if isinstance(contexts,dict) else None
    except (OSError,ValueError):saved=None
    # A new global speed setting adjusts the promoted speed baseline too.
    # Never inherit across vehicle/geometry changes or an explicit Reset.
    matching=[v for k,v in contexts.items() if isinstance(v,dict) and v.get('schema') in (8,SCHEMA)
              and v.get('geometry_key')==geometry_key and v.get('baseline_generation',0)>0
              and k.rsplit('_',1)[-1]==str(reset)] if isinstance(contexts,dict) else []
    if matching:
        latest=max(matching,key=lambda v:v.get('baseline_generation',0))
        if saved is None or latest.get('baseline_generation',0)>saved.get('baseline_generation',0):
            saved=deepcopy(latest)
            saved.update(key=key,base_percent=round(base_percent,1),phase='trial')
            for state in saved['states']:state.update(current=max(LOW,min(HIGH,round(base_percent*10))),phase='trial',step=INITIAL_TRIAL_STEP,direction=1,cooldown=0)
    trial=MiniSectorSpeedLearning(key,gates,base_percent,saved,closed=route.closed)
    reference=getattr(route,'meta',{}).get('anna_baseline') or {}
    trial.reference_speeds=getattr(route,'anna_speeds',None) if reference.get('vehicle')==vehicle else None
    trial.geometry_key=geometry_key
    trial.reference_file=str(Path(route.file).resolve());trial.vehicle=vehicle
    if saved and saved.get('schema',0)<7:
        from .paths import RUNS
        recover_fastest(trial,route,vehicle,base_percent,RUNS)
    return trial
