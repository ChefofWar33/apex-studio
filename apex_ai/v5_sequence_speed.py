"""One-coordinate speed trials judged by a complete connected corner sequence."""
from bisect import bisect_right
from copy import deepcopy

from .v5_sequence_trials import connected_groups

REJECT_MS=100.
CONFIRM_MS=250.
PHASES=('entry','minimum','exit')
TRIAL_FRACTION=.03


def record_point(parts,mini,point):
    # point = station, actual, requested before braking, final target, brake
    part=parts.get(mini)
    if part is None:
        parts[mini]=dict(entry=point,minimum=point,exit=point,brake_onset=None)
        return
    if part['brake_onset'] is None and part['exit'][4]<.05<=point[4]:
        part['brake_onset']=point[0]
    if point[1]<part['minimum'][1]:part['minimum']=point
    part['exit']=point


def readings(part):
    return {phase:dict(station_m=p[0],achieved_kmh=p[1],requested_kmh=p[2],target_kmh=p[3])
            for phase in PHASES for p in [part[phase]]}



def phase_responded(after,before,baselines):
    for key in PHASES:
        values=[part[key][1] for part in baselines]
        if after[key][1]-before[key][1]>max(.5,max(values)-min(values)):
            return True
    brake=[part['brake_onset'] for part in baselines if part['brake_onset'] is not None]
    return (len(brake)>=2 and before['brake_onset'] is not None and after['brake_onset'] is not None
            and abs(after['brake_onset']-before['brake_onset'])>max(2.5,max(brake)-min(brake)))


class ConnectedSpeedTrials:
    def __init__(self,gates,route):
        self.gates=tuple(gates)
        self.length=gates[-1]
        self.closed=route.closed
        self.groups=connected_groups(route,gates)
        if not self.closed:
            starts=sorted({0,*(g[0] for g in self.groups)})
            self.groups=[list(range(a,b)) for a,b in zip(starts,starts[1:]+[len(gates)-1])]
        self.offsets=[0.]*(len(gates)-1)
        self.states=[dict(best_ms=None,best_offsets=None,trial=None,cursor=0,failed=[],
                          locked=False,queued=False) for g in self.groups]
        self.owner={m:i for i,g in enumerate(self.groups) for m in g}
        self.context=None
        self.previous=None
        self.previous_point=None
        self.active=None
        self.pending=[]
        self.events=[]
        self.revision=0
        self.message='Collecting complete sequence baselines'
        self.last_mini=1
        self.rebase_stations=[]
        self.rebase_offsets=[]
        self.quiet_circuits=0
        self.settled=False
        self.cycle_groups=set()
        self.cycle_improved=False
        self.cycle_clean=True
        self.impact_spots=[]
        self.requests=[{} for _ in self.offsets]
        self.cuts=[0. for _ in self.offsets]
        self.plan_revision=0
        self.geometry_tokens=None

    def _undo_trial(self,state):
        mini=state['trial']
        if mini is None:return
        phase=state['phase']
        previous=state.get('previous_request')
        if previous is None:self.requests[mini].pop(phase,None)
        else:self.requests[mini][phase]=previous
        self.plan_revision+=1

    def _impact(self,mini,station,lap):
        """Confirm repeat contacts by position/lap; reduce only their mini."""
        state=self.states[self.owner[mini]]
        def distance(other):
            delta=abs(other-station)
            return min(delta,self.length-delta) if self.closed else delta
        spot=next((s for s in self.impact_spots if s['mini']==mini and distance(s['station'])<=25.),None)
        if spot is None:
            spot=dict(mini=mini,station=station,laps=set())
            self.impact_spots.append(spot)
        if lap in spot['laps']:return
        spot['laps'].add(lap)
        if len(spot['laps'])<2:
            if state['trial']==mini:
                self._undo_trial(state)
                state.update(trial=None,queued=True)
                state['failed'].append((mini,state['phase']))
                self._event(self.owner[mini],'rejected','Collision: restored this mini-sector target',changed_mini=mini+1)
            return
        caps=state.setdefault('impact_caps',{})
        if state['trial']==mini:self._undo_trial(state)
        self.cuts[mini]-=10.
        target=self.offsets[mini]+self.cuts[mini]
        caps[mini]=target
        self.plan_revision+=1
        # The previous time belongs to a different target. Measure the new
        # configuration without changing any other mini-sector's offset.
        state.update(best_ms=None,best_offsets=None,trial=None,failed=[],locked=False,queued=False,history=[],held=[],unconfirmed={})
        self.settled=False;self.quiet_circuits=0
        self._event(self.owner[mini],'collision_slowdown',
                    f'Repeated impact: Mini {mini+1} target reduced by 10 km/h',
                    changed_mini=mini+1,impact_count=len(spot['laps']),target_offset_kmh=target)

    def interrupt(self):
        # A partial/interrupted pass is retried with the same trial.
        self.previous=None
        self.previous_point=None
        self.active=None
        self.pending=[]
        self.quiet_circuits=0
        self.cycle_groups=set()
        self.cycle_improved=False
        self.cycle_clean=True

    def vehicle_changed(self):
        """Keep accepted settings; do not compare trials across calibrations."""
        for group,state in zip(self.groups,self.states):
            self._undo_trial(state)
            if state['best_offsets'] is not None:
                for member,value in zip(group,state['best_offsets']):self.offsets[member]=value
            state.update(best_ms=None,best_offsets=None,trial=None,failed=[],locked=False,queued=False,history=[],held=[],unconfirmed={})
        self.interrupt()
        self.settled=False
        self.message='Vehicle parameters changed: measuring fresh sequence baselines'

    def complete_clean_circuit(self):
        if self.settled:return
        ready=(self.cycle_clean and not self.cycle_improved and len(self.cycle_groups)==len(self.groups))
        self.quiet_circuits=self.quiet_circuits+1 if ready else 0
        self.cycle_groups=set();self.cycle_improved=False;self.cycle_clean=True
        if self.quiet_circuits<3 or not all(state['locked'] for state in self.states):return
        for group,state in zip(self.groups,self.states):
            self._undo_trial(state)
            if state['best_offsets'] is not None:
                for m,value in zip(group,state['best_offsets']):self.offsets[m]=value
            state.update(trial=None,queued=False,locked=True)
        self.settled=True
        self._event(0,'settled','Speed plan settled: ready to publish measured grip',
                    minis=list(range(1,len(self.offsets)+1)),offsets_kmh=list(self.offsets),
                    best_offsets_kmh=list(self.offsets),best_ms=None)

    def rebase(self,offsets,stations,residual):
        old=list(self.offsets)
        caps={m:cap+offsets[m]-old[m]-self.cuts[m] for state in self.states for m,cap in state.get('impact_caps',{}).items()}
        self.requests=[{} for _ in offsets]
        self.cuts=[0. for _ in offsets]
        self.plan_revision+=1
        self.offsets=list(offsets)
        self.rebase_stations=list(stations);self.rebase_offsets=list(residual)
        self.states=[dict(best_ms=None,best_offsets=None,trial=None,cursor=0,failed=[],locked=False,queued=False) for g in self.groups]
        for m,cap in caps.items():self.states[self.owner[m]].setdefault('impact_caps',{})[m]=cap
        self.interrupt();self.settled=False
        self._event(0,'grip_rebased','Measured grip published; speed offsets rebased; measuring fresh baselines',
                    minis=list(range(1,len(self.offsets)+1)),offsets_kmh=list(self.offsets),
                    best_offsets_kmh=list(self.offsets),best_ms=None)

    def _event(self,index,kind,message,**details):
        self.revision+=1
        self.message=message
        state=self.states[index]
        event=dict(sequence=self.revision,kind=kind,minis=[m+1 for m in self.groups[index]],
                   message=message,offsets_kmh=[self.offsets[m] for m in self.groups[index]],
                   best_offsets_kmh=deepcopy(state['best_offsets']),best_ms=state['best_ms'],
                   changed_mini=state['trial']+1 if state['trial'] is not None else None)
        event.update(details)
        self.events.append(event)

    def _reject(self,index,reason,**details):
        state=self.states[index]
        trial=state['trial']
        if trial is None:return
        for m,value in zip(self.groups[index],state['best_offsets']):self.offsets[m]=value
        self._undo_trial(state)
        state['failed'].append((trial,state['phase']))
        state.update(trial=None,queued=True)
        self._event(index,'rejected',reason,changed_mini=trial+1,**details)

    def _score(self,index,elapsed,parts):
        group=self.groups[index]
        if any(m not in parts for m in group):return
        self.cycle_groups.add(index)
        state=self.states[index]
        if state['locked']:return
        history=state.setdefault('history',[])
        trial=state['trial']
        previous=state['best_ms']
        if trial is None:
            if previous is None or elapsed<previous:
                state.update(best_ms=elapsed,best_parts=parts,best_offsets=[self.offsets[m] for m in group])
            for coord,(reference,noise) in list(state.get('unconfirmed',{}).items()):
                mini,phase=coord
                approach=parts[group[0]]['entry'][1]
                matches=[h for h in noise if abs(h[group[0]]['entry'][1]-approach)<=max(3.,.05*approach)]
                if len(matches)<2:continue
                if phase_responded(parts[mini],reference,[h[mini] for h in matches]):
                    state['held'].remove(coord)
                del state['unconfirmed'][coord]
            history.append(parts)
            del history[:-8]
            state['queued']=len(history)>=2
            if previous is None:self._event(index,'baseline','Sequence baseline recorded',sequence_ms=elapsed,
                    phase_speeds={m+1:readings(parts[m]) for m in group})
            return
        phase=state['phase']
        before=state['best_parts'][trial]
        after=parts[trial]
        requested=self.requests[trial][phase][-1]
        details=dict(phase=phase,trial_request_kmh=requested,baseline=readings(before),observed=readings(after),
                     brake_onset_m=after['brake_onset'],baseline_brake_onset_m=before['brake_onset'],
                     sequence_ms=elapsed,delta_ms=elapsed-previous)
        if elapsed<previous-1e-6:
            comparable=[h for h in history if abs(h[group[0]]['entry'][1]-parts[group[0]]['entry'][1])
                        <=max(3.,.05*parts[group[0]]['entry'][1])]
            responded=len(comparable)>=2 and phase_responded(after,before,[h[trial] for h in comparable])
            if len(comparable)<2:
                state.setdefault('unconfirmed',{})[(trial,phase)]=(before,list(history))
            self.cycle_improved=True
            if not responded:state.setdefault('held',[]).append((trial,phase))
            state.update(best_ms=elapsed,best_parts=parts,best_offsets=[self.offsets[m] for m in group],
                         trial=None,failed=[],locked=False,queued=False,history=[parts])
            for other in self.states:
                if other is not state and other['failed']:
                    other.update(failed=[],locked=False,queued=other['trial'] is None)
            result='response measured' if responded else 'phase held; response unconfirmed'
            self._event(index,'accepted',f'Mini {trial+1} {phase}: faster sequence, {result}',
                        changed_mini=trial+1,response_confirmed=responded,**details)
        elif elapsed-previous>=REJECT_MS-1e-7:
            self._reject(index,'Sequence at least 100 ms slower: restored best plan',**details)
        else:
            state['repeats']+=1
            if state['repeats']<3:
                self._event(index,'repeat','Within 100 ms: repeat the same trial',**details)
            else:
                self._undo_trial(state)
                state.setdefault('held',[]).append((trial,phase))
                state.update(trial=None,queued=True)
                self._event(index,'deferred','Three inconclusive passes: holding best and testing another phase',
                            changed_mini=trial+1,**details)

    def _install(self,index):
        state=self.states[index]
        group=self.groups[index]
        if state['trial'] is not None or not state.get('best_parts'):return
        entry=state['best_parts'][group[0]]['entry'][1]
        comparable=sum(abs(h[group[0]]['entry'][1]-entry)<=max(3.,.05*entry) for h in state['history'])
        if comparable<2:
            state['queued']=False
            return
        coords=[(m,phase) for phase in PHASES for m in group]
        for j in range(len(coords)):
            cursor=(state['cursor']+j)%len(coords)
            mini,phase=coords[cursor]
            if ((mini,phase) in state['failed'] or (mini,phase) in state.get('held',())
                    or mini in state.get('impact_caps',{})):continue
            part=state['best_parts'][mini]
            start,end=self.gates[mini:mini+2]
            width=end-start
            minimum=part['minimum'][0]
            if phase=='minimum' and min(minimum-start,end-minimum)<max(2.5,.05*width):continue
            point=part[phase]
            goal=point[1]*(1.+TRIAL_FRACTION)
            previous=self.requests[mini].get(phase)
            if previous and goal<=previous[-1]+.01:continue
            # At a shared gate a short taper extends into the neighbour. The
            # interior taper reaches zero before the other testable phase.
            peak=point[0]
            interior_min=minimum if start+.05*width<minimum<end-.05*width else (start+end)*.5
            left=(.15*width if phase=='entry' else peak-(interior_min if phase=='exit' else start))
            right=(.15*width if phase=='exit' else (interior_min if phase=='entry' else end)-peak)
            self.requests[mini][phase]=(peak,max(2.5,left),max(2.5,right),goal)
            self.plan_revision+=1
            state.update(trial=mini,phase=phase,previous_request=previous,repeats=0,cursor=(cursor+1)%len(coords),queued=False)
            self._event(index,'started',f'Mini {mini+1} {phase}: {point[1]:.1f} → {goal:.1f} km/h',
                        phase=phase,trial_request_kmh=goal,baseline=readings(part))
            break
        else:
            state.update(locked=True,queued=False)
            self._event(index,'held','All eligible phase trials held or exhausted')
            return
        if self.active and self.active['index']==index:self.active['valid']=False

    def _change_geometry(self,context,tokens):
        affected=(range(len(self.groups)) if tokens is None or self.geometry_tokens is None else
                  {self.owner[m] for m,(old,new) in enumerate(zip(self.geometry_tokens,tokens)) if old!=new})
        for index in affected:
            state=self.states[index]
            self._undo_trial(state)
            state.update(best_ms=None,best_offsets=None,trial=None,failed=[],locked=False,
                         queued=False,history=[],held=[],unconfirmed={})
            if self.active and self.active['index']==index:self.active['valid']=False
            self.pending=[part for part in self.pending if part['index']!=index]
            self._event(index,'geometry_changed','Line changed: refreshing this sequence baseline')
        self.context=context
        self.geometry_tokens=tokens
        self.settled=False;self.quiet_circuits=0
        self.cycle_groups=set();self.cycle_improved=False;self.cycle_clean=True

    def observe(self,frame,station,*,clean,enabled,context,impact=False,requested_kmh=None,target_kmh=None,brake=0.,geometry_tokens=None):
        if (context!=self.context and isinstance(context,tuple) and isinstance(self.context,tuple)
                and context[:-1]==self.context[:-1]):
            self._change_geometry(context,geometry_tokens)
        if context!=self.context:
            self.geometry_tokens=geometry_tokens
            self.impact_spots=[]
            # Keep the already derived geometry groups; reset only trial state.
            groups=self.groups
            self.offsets=[0.]*len(self.offsets)
            self.states=[dict(best_ms=None,best_offsets=None,trial=None,cursor=0,failed=[],locked=False,queued=False) for g in groups]
            self.requests=[{} for _ in self.offsets]
            self.cuts=[0. for _ in self.offsets]
            self.plan_revision+=1
            self.context=context
            self.interrupt()
            self.settled=False;self.rebase_stations=[];self.rebase_offsets=[]
        first_event=len(self.events)
        if not enabled:
            self.interrupt()
            return []
        tick=frame.timestamp_ms
        lap=int(frame.lap_no)
        mini=min(len(self.offsets)-1,max(0,bisect_right(self.gates,station)-1))
        self.last_mini=mini+1
        point=(station,float(frame.speed_mps)*3.6,requested_kmh,target_kmh,brake)
        old=self.previous
        if not self.closed and old is None and station<=1. and clean:
            self.active=dict(index=self.owner[0],start=tick,valid=True,parts={})
        if old:
            old_lap,old_station,old_tick=old
            dt=(tick-old_tick)&0xffffffff
            wrapped=self.closed and old_station>self.length-15. and station<15.
            end=station+(self.length if wrapped else 0.)
            advance=end-old_station
            continuous=(0<dt<=120 and (lap==old_lap or lap==old_lap+1 and self.closed)
                        and 0<=advance<=max(15.,frame.speed_mps*dt*.002))
            if dt==0:return []
            if not continuous:
                self.interrupt()
            else:
                for gate_index,gate in enumerate(self.gates[1:]):
                    if not old_station<gate<=end:continue
                    member=(gate_index+1)%len(self.offsets)
                    if not self.closed and gate_index+1==len(self.offsets):
                        index=None
                    else:index=self.owner[member]
                    boundary=(index is None or member==self.groups[index][0])
                    fraction=(gate-old_station)/max(advance,1e-9)
                    crossing=(old_tick+dt*fraction)%(2**32)
                    prev=self.previous_point or point
                    interp=tuple(a+(b-a)*fraction if a is not None and b is not None else None
                                 for a,b in zip(prev[1:],point[1:]))
                    if self.active and self.active['valid']:
                        parts=self.active.setdefault('parts',{})
                        record_point(parts,gate_index,(gate,*interp))
                        if boundary:
                            self.pending.append(dict(index=self.active['index'],ms=(crossing-self.active['start'])%(2**32),
                                at=tick,parts=parts))
                    if boundary:self.active=(dict(index=index,start=crossing,valid=clean,parts={}) if index is not None else None)
                    if self.active and self.active['valid']:
                        record_point(self.active['parts'],member,(self.gates[member],*interp))
                # A wrapping step can also cross gates just after start/finish.
                if end>=self.length and station>0:
                    for index,group in enumerate(self.groups):
                        gate=self.gates[group[0]]
                        if 0<gate<=station:self.active=None # skip unusually large, mixed boundary steps
        if clean and self.active and self.active['valid']:
            record_point(self.active.setdefault('parts',{}),mini,point)
        self.previous_point=point
        self.previous=(lap,station,tick)
        if not clean:
            self.cycle_clean=False;self.quiet_circuits=0
            if self.active:self.active['valid']=False
            self.pending=[]
            if impact and self.active:
                self._impact(mini,station,lap)
        for part in list(self.pending):
            if ((tick-part['at'])&0xffffffff)<CONFIRM_MS:continue
            self.pending.remove(part)
            self._score(part['index'],part['ms'],part['parts'])
        for index,state in enumerate(self.states):
            if not state['queued'] or not clean or any(p['index']==index for p in self.pending):continue
            start=self.gates[self.groups[index][0]]
            distance=(start-station)%self.length if self.closed else start-station
            inside=self.active is not None and self.active['index']==index
            outside_length=self.length-sum(self.gates[m+1]-self.gates[m] for m in self.groups[index])
            # Install well before the 330 m forecast can see the sequence.
            # Very short loops have no such gap: discard the mixed pass, then
            # score only a later full pass with a stable approach and settings.
            if (not inside and distance>330.) or outside_length<=330.:
                self._install(index)
        return self.events[first_event:]

    def planner_data(self):
        return dict(gates=self.gates,offsets_kmh=list(self.offsets),collision_cuts=list(self.cuts),
                    phase_requests=[v for phases in self.requests for v in phases.values()],
                    rebase_stations=list(self.rebase_stations),rebase_offsets_kmh=list(self.rebase_offsets))

    def snapshot(self):
        return dict(mode='connected_sequences',offset_kmh=self.offsets[self.last_mini-1],
                    offsets_kmh=list(self.offsets),mini=self.last_mini,step_percent=3.,phase_targets=[{p:v[-1] for p,v in row.items()} for row in self.requests],collision_cuts=list(self.cuts),best_average_kmh=None,
                    confirming_laps=0,message=self.message,revision=self.revision,
                    settled=self.settled,quiet_circuits=self.quiet_circuits,settle_circuits_required=3,
                    groups=[[m+1 for m in g] for g in self.groups],states=[{k:v for k,v in state.items() if k in ('trial','phase','locked','best_ms','failed')} for state in self.states])
