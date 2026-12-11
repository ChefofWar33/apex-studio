"""Connected-corner coordinate trials with complete configuration rollback."""
from copy import deepcopy
import numpy as np

SLOWER_TOLERANCE_MS=17


def connected_groups(route,gates):
    """Partition at mini-sector gates inside sustained reference straights."""
    n=len(gates)-1
    stations=np.arange(0.,gates[-1],2.)
    straight=np.abs(np.interp(stations,route.s[:-1],route.curv))<.001
    # Scan circularly so a straight crossing start/finish remains one separator.
    turns=np.flatnonzero(~straight)
    cut=int(turns[0])+1 if len(turns) else 0
    run=None;boundaries=set()
    scan=np.r_[straight,straight][cut:cut+len(straight)]
    for j,flag in enumerate(np.r_[scan,False]):
        if flag and run is None:run=j
        if not flag and run is not None:
            start=(cut+run)*2.;end=(cut+j)*2.
            if end-start>=40.:
                candidates=[(abs(x+wrap*gates[-1]-(start+end)/2.),i)
                            for i,x in enumerate(gates[:-1]) for wrap in (0,1,2)
                            if start<=x+wrap*gates[-1]<=end]
                if candidates:boundaries.add(min(candidates)[1])
            run=None
    if not boundaries:return [list(range(n))]
    ordered=sorted(boundaries)
    return [[(start+j)%n for j in range((ordered[(i+1)%len(ordered)]-start)%n or n)]
            for i,start in enumerate(ordered)]


class ConnectedGripTrials:
    def __init__(self,groups):
        self.groups=[list(g) for g in groups]
        self.members_by_mini={i+1:g for g in self.groups for i in g}
        self.states=[self._new_state() for _ in groups]
        self.buffers={}

    @staticmethod
    def _new_state():
        return dict(best_ms=None,best_offsets=None,cursor=0,direction=1,
                    step_g=.04,trial=None,failures=0,fine_failures=[],locked=False)

    def _advance(self,state,members):
        if state['direction']>0:state['direction']=-1
        else:state['cursor']=(state['cursor']+1)%len(members);state['direction']=1

    def _lock(self,owner,members,state):
        self._apply(owner,members,state['best_offsets'])
        state.update(locked=True,trial=None)
        self._event(owner,'sequence_locked',members,state,'0.01 g trials exhausted; saved best locked',
                    best_offsets_g=state['best_offsets'],failures=state['failures'],step_g=.01)

    def _offsets(self,owner,members):
        return [owner.rows[i]['offset_g'] for i in members]

    def _apply(self,owner,members,offsets):
        for i,offset in zip(members,offsets):
            row=owner.rows[i]
            if row['hold_reason']=='impact':continue
            owner._adjust(row,offset-row['offset_g'])
            row.update(held=False,hold_reason=None)

    def _event(self,owner,kind,members,state,reason,**details):
        first=members[0]
        owner._event(kind,first+1,reason=reason,through_mini=members[-1]+1,
                     connected_best_ms=state['best_ms'],
                     target_g=owner.rows[first]['target_g'],
                     offset_g=owner.rows[first]['offset_g'],
                     minis=[i+1 for i in members],**details)

    def _rollback(self,owner,members,state,reason,**details):
        if state['best_offsets'] is not None:
            self._apply(owner,members,state['best_offsets'])
        self._event(owner,'rolled_back',members,state,reason,
                    restored_offsets_g=self._offsets(owner,members),**details)
        state['trial']=None

    def _start_trial(self,owner,members,state):
        if state['locked']:return
        available=[j for j,i in enumerate(members) if owner.rows[i]['hold_reason']!='impact']
        if not available:return
        for _ in range(2*len(members)):
            j=state['cursor']%len(members)
            if j not in available:j=available[0]
            state['cursor']=j
            key=f"{j}:{state['direction']}"
            if key in state['fine_failures']:
                self._advance(state,members)
                continue
            before=self._offsets(owner,members)
            delta=state['direction']*state['step_g']
            owner._adjust(owner.rows[members[j]],delta)
            after=self._offsets(owner,members)
            if before==after:
                state['fine_failures'].append(key)
                self._advance(state,members)
                continue
            state['trial']=dict(member=j,offsets=after,direction=state['direction'],delta_g=round(after[j]-before[j],5))
            self._event(owner,'trial_started',members,state,'testing connected offset',
                        changed_mini=members[j]+1,trial_offsets_g=after,delta_g=round(after[j]-before[j],5))
            return
        self._lock(owner,members,state)

    def commit(self,owner,part):
        if not owner.active or not part['trial_active']:return
        mini=part['mini']-1
        index=next(i for i,g in enumerate(self.groups) if mini in g)
        members=self.groups[index];state=self.states[index]
        if mini==members[0]:self.buffers[index]=[]
        buffer=self.buffers.get(index)
        if buffer is None or mini!=members[len(buffer)]:
            self.buffers.pop(index,None);return
        buffer.append(deepcopy(part))
        if len(buffer)!=len(members):return
        self.buffers.pop(index,None)
        if any(owner.rows[i]['hold_reason']=='impact' for i in members):
            self.impact(owner,members[0]+1)
            return
        if any(p['impact'] for p in buffer):
            if state['trial']:self._rollback(owner,members,state,'collision interrupted trial; awaiting repeat evidence')
            return
        if state['locked']:return
        vectors=[[p['offsets_g'][i] for i in members] for p in buffer]
        if any(p.get('mixed_offsets') for p in buffer) or any(v!=vectors[0] for v in vectors[1:]):
            # A delayed finish confirmation can install a trial just after
            # the next pass begins (notably on a circuit without a straight).
            # Skip that mixed pass and wait for a complete unchanged trial.
            if state['trial'] and self._offsets(owner,members)!=state['trial']['offsets']:
                self._rollback(owner,members,state,'offsets changed during connected sequence')
            return
        offsets=vectors[0]
        # Do not score telemetry recorded before the currently installed trial.
        expected=state['trial']['offsets'] if state['trial'] else state['best_offsets']
        if expected is not None and offsets!=expected:return
        elapsed=sum(p['ms'] for p in buffer)
        previous=state['best_ms']
        if previous is None:
            state.update(best_ms=elapsed,best_offsets=offsets)
            self._apply(owner,members,offsets)
            self._event(owner,'sequence_best',members,state,'connected baseline recorded',
                        connected_ms=elapsed,best_offsets_g=offsets)
        elif elapsed<previous+SLOWER_TOLERANCE_MS:
            improved=elapsed<=previous
            if improved:state.update(best_ms=elapsed,best_offsets=offsets)
            trial=state['trial']
            if trial:state['cursor']=(trial['member']+1)%len(members)
            state.update(trial=None,direction=1)
            if trial:state['fine_failures']=[]
            self._apply(owner,members,offsets)
            self._event(owner,'sequence_best' if improved else 'sequence_equivalent',members,state,
                        'connected configuration accepted' if improved else 'within 17 ms tolerance',
                        connected_ms=elapsed,previous_best_ms=previous,
                        **({'best_offsets_g':offsets} if improved else {'trial_offsets_g':offsets}))
        else:
            trial=state['trial']
            self._rollback(owner,members,state,'connected trial lost time',
                           connected_ms=elapsed)
            if trial:
                state['failures']+=1
                size=abs(trial.get('delta_g',trial['offsets'][trial['member']]-state['best_offsets'][trial['member']]))
                state['cursor']=trial['member']
                state['direction']=trial['direction']
                if size>.010001:
                    state['step_g']=.02 if size>.020001 else .01
                    self._event(owner,'trial_step_reduced',members,state,'failed trial; smaller step',
                                step_g=state['step_g'],failures=state['failures'])
                else:
                    state['step_g']=.01
                    key=f"{trial['member']}:{trial['direction']}"
                    if key not in state['fine_failures']:state['fine_failures'].append(key)
                    self._advance(state,members)
        self._start_trial(owner,members,state)

    def impact(self,owner,mini):
        index=next(i for i,g in enumerate(self.groups) if mini-1 in g)
        members=self.groups[index];state=self.states[index]
        self.buffers.pop(index,None)
        if state['trial']:self._rollback(owner,members,state,'impact invalidated connected trial')
        # Safety holds change the configuration even when timing was interrupted.
        # Never compare that safer configuration with the old unsafe benchmark.
        state.update(best_ms=None,best_offsets=None,trial=None,locked=False,fine_failures=[])

    def interrupt(self,owner,reason='incomplete connected trial'):
        self.buffers.clear()
        for members,state in zip(self.groups,self.states):
            if state['trial']:self._rollback(owner,members,state,reason)

    def invalidate(self,owner):
        self.interrupt(owner,'reference or learning settings changed')
        self.states=[self._new_state() for _ in self.groups]

    def snapshot(self):
        return dict(schema=2,groups=deepcopy(self.groups),states=deepcopy(self.states))

    def restore(self,owner,snapshot):
        if snapshot.get('schema') not in (1,2) or snapshot.get('groups')!=self.groups:return
        states=snapshot.get('states',[])
        if len(states)!=len(self.groups):return
        self.states=[{**self._new_state(),**deepcopy(state)} for state in states]
        self.interrupt(owner,'resuming saved best connected configuration')
        for members in self.groups:
            if any(owner.rows[i]['hold_reason']=='impact' for i in members):
                self.impact(owner,members[0]+1)
