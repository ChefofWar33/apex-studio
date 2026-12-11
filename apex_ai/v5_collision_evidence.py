"""Repeat-impact confirmation and clean-pass decay for phase-two holds."""
from copy import deepcopy

RADIUS_M=25.
CLEAN_PASSES=3


class CollisionEvidence:
    def __init__(self,length,*,closed=True):
        self.length=length
        self.closed=closed
        self.spots=[]

    def _event(self,owner,kind,mini,**details):
        details.setdefault('target_g',owner.rows[mini-1]['target_g'])
        details.setdefault('offset_g',owner.rows[mini-1]['offset_g'])
        owner._event(kind,mini,**details)

    def hit(self,owner,position,mini,marker,visit,speed):
        if not owner.active or marker in owner.deleted_collisions:return False
        def distance(spot):
            gap=abs(position-spot['station'])
            return min(gap,self.length-gap) if self.closed else gap
        candidates=[s for s in self.spots if distance(s)<=RADIUS_M]
        if candidates:spot=min(candidates,key=distance)
        else:
            spot=dict(station=position%self.length,mini=mini,markers=[],visits=[],
                      clean=0,last_clean=None,confirmed=False,remaining_g=0.)
            self.spots.append(spot)
        if marker not in spot['markers']:spot['markers'].append(marker)
        if visit in spot['visits']:return False
        spot['visits']=(spot['visits']+[visit])[-2:]
        spot['clean']=0;spot['last_clean']=None
        if len(spot['visits'])<2:
            self._event(owner,'collision_watch',mini,reason='first qualifying impact; repeat required',
                         marker_id=marker,progress_m=spot['station'],count=1)
            return False
        newly_confirmed=not spot['confirmed']
        spot.update(confirmed=True,remaining_g=.02)
        owner._hold(spot['mini'],0.,speed,'impact',marker_ids=spot['markers'])
        self._sync(owner,{spot['mini']},'repeat impact confirmed' if newly_confirmed else 'repeat impact refreshed hold')
        self._event(owner,'collision_confirmed',spot['mini'],reason='two impacts on separate laps near same spot',
                     progress_m=spot['station'],count=2,target_g=owner.rows[spot['mini']-1]['target_g'])
        return spot['mini']

    def clean_pass(self,owner,part):
        visit=part.get('visit')
        if not visit or part['impact'] or not part.get('collision_clean',False) or part.get('mixed_offsets'):return
        changed=set()
        for spot in self.spots[:]:
            if spot['mini']!=part['mini'] or visit in spot['visits'] or visit==spot['last_clean']:continue
            spot['last_clean']=visit;spot['clean']+=1
            self._event(owner,'collision_clean_pass',spot['mini'],reason='clean lap past collision spot',
                         clean_laps=spot['clean'],decay_after=CLEAN_PASSES,progress_m=spot['station'])
            if spot['clean']<CLEAN_PASSES:continue
            if not spot['confirmed']:
                self.spots.remove(spot)
                self._event(owner,'collision_watch_expired',part['mini'],reason='isolated impact expired after 3 clean laps',
                             progress_m=spot['station'])
                continue
            spot['remaining_g']=round(max(0.,spot['remaining_g']-.01),2)
            changed.add(spot['mini'])
            if spot['remaining_g']==0.:self.spots.remove(spot)
        if changed:self._sync(owner,changed,'collision hold decayed after clean laps')

    def deleted(self,owner,deleted):
        changed=set()
        for spot in self.spots[:]:
            spot['markers']=[m for m in spot['markers'] if m not in deleted]
            if not spot['markers']:
                if spot['confirmed']:changed.add(spot['mini'])
                else:self._event(owner,'collision_watch_expired',spot['mini'],reason='collision marker deleted',
                                  progress_m=spot['station'])
                self.spots.remove(spot)
        if changed:self._sync(owner,changed,'collision marker deleted')

    def _sync(self,owner,minis,reason):
        for mini in minis:
            row=owner.rows[mini-1]
            causes=[s for s in self.spots if s['mini']==mini and s['confirmed']]
            desired=max((s['remaining_g'] for s in causes),default=0.)
            old=row.get('impact_penalty_g',0.)
            if not causes and old<=0. and row['hold_reason']!='impact':continue
            before=row['offset_g']
            owner._adjust(row,old-desired)
            row['impact_penalty_g']=round(max(0.,old-(row['offset_g']-before)),5)
            row['impact_markers']=sorted({m for s in causes for m in s['markers']})
            row.update(held=desired>0.,hold_reason='impact' if desired>0. else None)
            if before!=row['offset_g'] or not desired:
                if owner.sequence_trials:owner.sequence_trials.impact(owner,mini)
                self._event(owner,'collision_decayed' if desired else 'released',mini,reason=reason,
                             remaining_g=desired,target_g=row['target_g'],offset_g=row['offset_g'])

    def snapshot(self):
        return dict(schema=1,spots=deepcopy(self.spots))

    def restore(self,state):
        if state and state.get('schema')==1:self.spots=deepcopy(state.get('spots',[]))
