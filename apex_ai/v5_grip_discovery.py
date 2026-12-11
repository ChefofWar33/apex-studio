"""Distance-based first discovery, then turning-time exploration by speed."""
from copy import deepcopy
from collections import deque
import math

from .v5_control_types import G, clip
from .v5_grip import MAX_OBSERVATION_SPEED, grip_g, grip_speed_bucket, normalize_grip_values
from .v5_grip_observation import WINDOW_MS, axle_saturated

MIN_SPEED = 10.
TURN_STEP_MS = 100


class GripDiscovery:
    def __init__(self,profile):
        values=deepcopy(profile['values'])
        normalize_grip_values(values)
        self.values=values
        saved=values.get('grip_discovery') or {}
        self.state=deepcopy(saved) if saved.get('schema')==2 else dict(
            schema=2,enabled=saved.get('enabled',True),ranges={})
        ranges=self.state['ranges']
        for kmh in range(40,int(MAX_OBSERVATION_SPEED*3.6)+1,10):
            speed=kmh/3.6
            key=str(grip_speed_bucket(speed))
            if key in ranges:continue
            point=values.get('grip_limit_observations',{}).get(key,{})
            known=(point.get('windows',0)>=4 or point.get('front_confirmed',False)
                   or key in values.get('outside_grip_ceilings',{}))
            ranges[key]=dict(phase='complete' if known else 'ramping',
                             target_g=grip_g(speed,values),advance_m=0.)
        # A previous global discovery establishes only the speed it measured.
        if saved and saved.get('schema')!=2 and saved.get('speed_mps') is not None:
            key=str(grip_speed_bucket(saved['speed_mps']))
            if key in ranges and saved.get('phase')=='complete':
                ranges[key].update({k:deepcopy(v) for k,v in saved.items() if k!='enabled'})
        elif saved and saved.get('schema')!=2 and saved.get('phase')=='holding':
            key=str(grip_speed_bucket(saved.get('limit_speed_mps',MIN_SPEED)))
            if key in ranges:
                ranges[key].update({k:deepcopy(v) for k,v in saved.items() if k!='enabled'})
        current=saved.get('current_bucket') or str(grip_speed_bucket(saved.get('speed_mps',MIN_SPEED)))
        for key,point in ranges.items():
            point.setdefault('base_g',grip_g(float(key),values))
            if point['phase']=='holding':
                point['target_g']=min(point['target_g'],point['base_g'])
                point['trial_withdrawn']=True
        self.state.setdefault('stage','advanced' if any(p['phase']=='complete' for p in ranges.values()) else 'initial')
        self.state.setdefault('initial_advance_m',0.)
        for point in ranges.values():point.setdefault('turning_ms',0.)
        self._select(current)
        self.previous=None
        self.lock_start=None
        self.position=0.
        self.furthest=0.
        self.approach=deque(maxlen=1024)
        self.lock_frames=[]

    def _withdraw_trial(self,frame,key):
        stopping=frame.speed_mps**2/(2.*max(.3,self.values.get('Brk',.9))*G)
        distance=min(330.,max(3.*frame.speed_mps,stopping))
        recent={k for position,k in self.approach if self.position-position<=distance and float(k)>=float(key)}
        recent.add(key)
        withdrawn=[]
        for k in recent:
            point=self.state['ranges'].get(k)
            if not point or point['phase']=='complete':continue
            target=min(point['target_g'],point['base_g'])
            if point.get('trial_withdrawn') and point['target_g']==target:continue
            point.update(phase='holding',trial_withdrawn=True,target_g=target,
                         lock_start_ms=self.lock_start[0])
            withdrawn.append(round(float(k)*3.6))
        if withdrawn:
            self.state['last_failure']=dict(approach_kmh=sorted(withdrawn),
                progress_m=self.previous[1],reason='Full lock, outward drift and sustained front slip')
        return bool(withdrawn)

    def _select(self,key):
        for field in ('lock_start_ms','mini','limit_speed_mps','observed_g','speed_mps','trial_withdrawn','base_g','turning_ms'):
            self.state.pop(field,None)
        point=self.state['ranges'].get(key)
        self.state['current_bucket']=key
        if point:
            self.state.update(deepcopy(point))
        else:
            self.state.update(phase='inactive',target_g=0.,advance_m=0.)

    def update(self,frame,fix,route,*,clean,enabled):
        """Explore a fresh car by progress; advanced ranges by turning time."""
        key=str(grip_speed_bucket(frame.speed_mps))
        point=self.state['ranges'].get(key)
        before=deepcopy(point)
        previous=self.previous
        dt=((frame.timestamp_ms-previous[0])&0xffffffff) if previous else 0
        if previous and dt==0:return False
        self.previous=(frame.timestamp_ms,fix.s,fix.lateral_m,key)
        continuous=previous is not None and 0<dt<=120
        valid=(clean and enabled and frame.is_race_on and frame.race_position>0
               and frame.speed_mps>=MIN_SPEED)
        delta=0.
        if continuous:
            delta=fix.s-previous[1]
            if route.closed and delta < -route.length/2:delta+=route.length
            continuous=abs(delta)<=3.+frame.speed_mps*dt*.0015
        if not (valid and continuous):
            self.lock_start=None
            self.lock_frames=[]
            self.approach.clear()
            self._select(key)
            return False
        self.position+=delta
        gained=max(0.,self.position-self.furthest)
        self.furthest=max(self.furthest,self.position)
        self.approach.append((self.position,key))
        while self.approach and self.position-self.approach[0][0]>330.:self.approach.popleft()
        changed=False
        outside=(abs(frame.steer)>=126 and fix.curvature*fix.lateral_m<0.
                 and fix.curvature*frame.steer<0.)
        if outside:
            turn=1 if fix.curvature>0. else -1
            if self.lock_start is None or self.lock_start[2]!=turn:
                self.lock_start=(frame.timestamp_ms,fix.lateral_m,turn)
                self.lock_frames=[]
            self.lock_frames.append(frame)
            while len(self.lock_frames)>4 and ((frame.timestamp_ms-self.lock_frames[1].timestamp_ms)&0xffffffff)>=WINDOW_MS:
                self.lock_frames.pop(0)
            elapsed=(frame.timestamp_ms-self.lock_start[0])&0xffffffff
            widening=fix.curvature*(fix.lateral_m-self.lock_start[1])<0.
            if elapsed>=WINDOW_MS and widening:
                if point and point['phase']=='ramping':
                    point.update(phase='holding',lock_start_ms=self.lock_start[0],
                                 mini=None,limit_speed_mps=frame.speed_mps)
                if axle_saturated(self.lock_frames,('fl','fr')):
                    changed=self._withdraw_trial(frame,key)
        else:
            self.lock_start=None
            self.lock_frames=[]
        if self.state['stage']=='initial':
            # Bootstrap the whole unverified envelope, including on straights.
            # Pauses, resets and retracing never earn extra progress.
            advance=self.state['initial_advance_m']+gained
            steps=math.floor(advance/10.)-math.floor(self.state['initial_advance_m']/10.)
            self.state['initial_advance_m']=advance
            for trial in self.state['ranges'].values():
                if trial['phase']!='ramping':continue
                trial['advance_m']+=gained
                trial['target_g']=clip(trial['target_g']+.01*steps,.35,7.)
            changed=changed or bool(steps)
        elif (point and point['phase']=='ramping' and gained>0. and previous[3]==key
              and .02<abs(frame.steer)/127.<126/127. and fix.curvature*frame.steer<0.
              and abs(fix.curvature)*frame.speed_mps>.02):
            # No lateral-G gate: a low-grip car must be able to discover grip.
            # Only credit the occupied range while actually turning below lock.
            turning=point['turning_ms']+dt
            steps=int(turning//TURN_STEP_MS)-int(point['turning_ms']//TURN_STEP_MS)
            point['turning_ms']=turning
            point['advance_m']+=gained
            point['target_g']=clip(point['target_g']+.01*steps,.35,7.)
        self._select(key)
        return changed or (point is not None and
            (before['phase']!=point['phase'] or before['target_g']!=point['target_g']))

    def confirmed_front_limit(self,learner):
        for signal,samples in learner.pending.items():
            if not signal.startswith(('limit_grip/','outside_grip/')):continue
            key=str(grip_speed_bucket(float(signal.split('/')[1])))
            point=self.state['ranges'].get(key)
            if not point or point['phase']!='holding':continue
            for measured,origin in zip(samples,learner.origins[signal]):
                elapsed=(origin[1]-point['lock_start_ms'])&0xffffffff
                if elapsed<0x80000000:
                    point.pop('trial_withdrawn',None)
                    point.update(phase='complete',observed_g=measured,
                                 speed_mps=float(key),mini=list(origin[3]))
                    self.state['stage']='advanced'
                    self._select(self.state['current_bucket'])
                    return dict(bucket=key,observed_g=measured)
        return None
