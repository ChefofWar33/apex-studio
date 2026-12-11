"""Learn local front-grip corrections; shifting uses reference-only speed ranges."""
from collections import defaultdict, deque
from copy import deepcopy
from contextlib import contextmanager
import json
import math
import os
import time
from statistics import median

from .v5_control_types import G, braking_lateral_share
from .v5_learning_history import history_file, revision_entry, explain_revision, HistoryRetention, begin_history_session
from .v5_live_response import clean_response_data, retired_signal
from .v5_grip import canonical_signal, MAX_OBSERVATION_SPEED
from .v5_grip_observation import WINDOW_MS, IMPACT_CONFIRM_MS
from .v5_powertrain_discovery import PowertrainDiscovery

# Time-dependent evidence uses distinct 100 ms windows; direct telemetry
# and rolling-window assessments are inspected on each fresh frame.
GEAR_RATIO_WINDOWS = 32
HISTORY = 128
MIN_WINDOWS = 4


def percentile(samples, fraction):
    ordered = sorted(samples)
    at = fraction * (len(ordered) - 1)
    i = int(at)
    return ordered[i] + (at - i) * (ordered[min(i + 1, len(ordered) - 1)] - ordered[i])


def read_limits(folder, key):
    try:
        document = json.loads((folder / 'online_limits.json').read_bytes())
    except FileNotFoundError:
        return {}
    document=clean_response_data(document)
    if document.get('schema') != 1 or document.get('vehicle') != key:
        raise ValueError('Online measurements have a different vehicle identity or format')
    observations={}
    for name,samples in document['observations'].items():
        signal=canonical_signal(name)
        observations[signal]=(observations.get(signal,[])+samples)[-HISTORY:]
    document['observations']=observations
    estimates={}
    for name,value in document.get('capacity_estimates',{}).items():
        signal=canonical_signal(name)
        estimates[signal]=min(estimates.get(signal,value),value)
    document['capacity_estimates']=estimates
    return document


def capacity_signal(name):
    return name.partition('/')[0] in ('Trc', 'Brk', 'grip', 'limit_grip', 'tested_grip', 'outside_grip', 'rear_grip', 'saturated', 'brake_straight', 'brake_loaded')


def signal_fraction(name):
    kind=name.partition('/')[0]
    return .9 if kind in ('Trc', 'Brk', 'grip', 'limit_grip', 'tested_grip') else .85 if kind == 'saturated' else .8 if kind == 'power' else .5


def admit_evidence(prior, waiting, pending, origins, established=None):
    """Require repeated evidence before moving an established operating range."""
    evidence = {k:v for k,v in prior.items() if not retired_signal(k)}
    candidates = {k:v for k,v in waiting.items() if not retired_signal(k)}
    accepted = {}
    locations = {}
    for name, samples in pending.items():
        if retired_signal(name):continue
        old = prior.get(name, [])
        queued = [] if capacity_signal(name) else candidates.get(name, [])
        sources = list(origins.get(name, ()))
        queued = (queued + [[value, sources[i] if i < len(sources) else None]
                            for i, value in enumerate(samples)])[-HISTORY:]
        fraction = signal_fraction(name)
        capacity = capacity_signal(name)
        # Capacity observations are admitted equally in either direction.
        # Steering and power retain their established-evidence checks.
        if len(old)>=32 and not capacity and not name.startswith(('corner_limit/','corner_limit_1kmh/')):
            required = min(32, max(8, len(old)//4))
            if len(queued) < required:
                candidates[name] = queued
                continue
            values = [item[0] for item in queued]
            centre = median(old)
            fresh = median(values)
            spread = 1.4826 * median(abs(v-centre) for v in old)
            fresh_spread = 1.4826 * median(abs(v-fresh) for v in values)
            uncertainty = 2. * math.sqrt(spread**2/len(old) + fresh_spread**2/len(values))
            # Keep measurement noise from moving a mature estimate indefinitely.
            threshold = max(abs(centre)*.002, uncertainty)
            change = percentile(values, fraction) - percentile(old, fraction)
            if abs(change) <= threshold:
                candidates[name] = queued
                continue
        accepted[name] = [item[0] for item in queued]
        locations[name] = [(origin[0], origin[1], origin[2], tuple(origin[3]))
                           if origin is not None else None for _, origin in queued]
        evidence[name] = (old + accepted[name])[-HISTORY:]
        candidates.pop(name, None)
    return evidence, candidates, accepted, locations


def capacity_estimates(previous, prior, evidence, admitted):
    estimates={k:v for k,v in previous.items() if not retired_signal(k)}
    for name,samples in admitted.items():
        if name.startswith('ratio/') and len(evidence[name])>=MIN_WINDOWS:
            estimates[name]=median(evidence[name][-GEAR_RATIO_WINDOWS:])
    return estimates


def stable_profile(previous,current):
    return _stable_clean_profile(clean_response_data(previous),clean_response_data(current))


def _stable_clean_profile(previous,current):
    """Hold sub-cent changes between two already migrated working profiles."""
    def hold(old,new,path=()):
        if old is new:return deepcopy(new)
        if isinstance(new,dict):
            return {key:hold(old.get(key),value,(*path,str(key)))
                    for key,value in new.items()} if isinstance(old,dict) else deepcopy(new)
        if isinstance(new,(int,float)) and isinstance(old,(int,float)):
            threshold=10. if ('power_w_by_rpm' in path or path[-1:] == ('Pwr',)) else .01
            return old if abs(new-old)<threshold-1e-12 else new
        return deepcopy(new)
    result={key:deepcopy(value) for key,value in current.items() if key not in ('values','shift')}
    result.update(values=hold(previous['values'],current['values']),shift=hold(previous['shift'],current['shift']))
    return result


def apply_limits(profile, document):
    """Apply the working vehicle measurements to the baseline."""
    return _apply_clean_limits(clean_response_data(profile),clean_response_data(document))


def _limiter_samples(direct):
    if 'confirmed_limiter_samples' in direct:
        return direct['confirmed_limiter_samples']
    return [rpm for samples in direct.get('coupled_limiter_samples',{}).values() for rpm in samples]


def _shared_limiter(shift,direct):
    previous=shift.pop('rpm_limit_by_gear',{})
    samples=_limiter_samples(direct)
    if samples:
        shift['confirmed_limiter_rpm']=median(samples)
    elif previous and not shift.get('confirmed_limiter_rpm'):
        shift['confirmed_limiter_rpm']=median(previous.values())


def _apply_clean_limits(profile, document):
    """Build a working view from already migrated inputs, without mutating either."""
    if not document:
        shift=dict(profile.get('shift',{}))
        _shared_limiter(shift,{})
        return {**profile,'shift':shift}
    if 'learning_baseline' in document:
        profile={**profile,**document['learning_baseline']}
    values=dict(profile['values']);shift=dict(profile.get('shift',{}))
    published=document.get('published',{})
    # Current power and limiter evidence survives migration, while reference
    # identity always comes from the loaded car/reference rather than history.
    if 'Pwr' in published.get('values',{}):values['Pwr']=published['values']['Pwr']
    reductions={name.split('/')[1]:round(median(samples[-5:]),2)
                for name,samples in document.get('observations',{}).items()
                if name.startswith('corner_limit/') and samples}
    if reductions:values['corner_grip_reduction_pct']=reductions
    fine={name.split('/')[1]:round(median(samples[-5:]),2)
          for name,samples in document.get('observations',{}).items()
          if name.startswith('corner_limit_1kmh/') and samples}
    if fine:values['corner_grip_1kmh_pct']=fine
    ratios=dict(shift.get('rpm_per_mps_by_gear',{}))
    prior=48 if profile.get('generation') else 0
    required=MIN_WINDOWS if prior else 1
    for name,points in document.get('observations',{}).items():
        if name.startswith('ratio/') and len(points)>=required:
            gear=name.partition('/')[2]
            measurement=document.get('capacity_estimates',{}).get(name,median(points))
            baseline=ratios.get(gear,median(points))
            ratios[gear]=round(baseline+len(points)/(prior+len(points))*(measurement-baseline),5)
    if ratios:shift['rpm_per_mps_by_gear']=ratios
    powers=dict(shift.get('power_w_by_rpm',{}))
    for name,points in document.get('observations',{}).items():
        if name.startswith('power/') and points:
            rpm=name.partition('/')[2];powers[rpm]=max(powers.get(rpm,0.),max(points))
    if powers:shift['power_w_by_rpm']=powers
    shift.update(published.get('shift',{}))
    powers=dict(shift.get('power_w_by_rpm',{}))
    direct=document.get('powertrain_samples') or {}
    for rpm,watts in direct.get('power_w_by_rpm',{}).items():powers[rpm]=max(powers.get(rpm,0.),watts)
    if powers:
        shift.update(power_w_by_rpm=powers,power_sample_mode='max_rpm')
        values['Pwr']=max(powers.values())
    if direct.get('observed_upper_rpm'):shift['observed_upper_rpm']=direct['observed_upper_rpm']
    _shared_limiter(shift,direct)
    if not profile.get('generation') and ratios:shift['learning_gears']=True
    values['observed_max_speed_mps']=max(document.get('observed_max_speed_mps',0.),values.get('observed_max_speed_mps',0.))
    return {**profile,'values':values,'shift':shift,
            'learning_revision':document['revision'],'learning_windows':document['windows'],
            'learning_updated':document['updated']}


@contextmanager
def writer_lock(folder):
    # Vehicle exports only include the JSON. Lock a stable sibling while
    # merging increments so two processes cannot replace each other's data.
    folder.mkdir(exist_ok=True, parents=True)
    with (folder / '.limits.lock').open('a+b') as lock:
        lock.seek(0)
        if os.name == 'nt':
            import msvcrt
            msvcrt.locking(lock.fileno(), msvcrt.LK_LOCK, 1)
        else:
            import fcntl
            fcntl.flock(lock.fileno(), fcntl.LOCK_EX)
        try:
            yield
        finally:
            lock.seek(0)
            if os.name == 'nt':
                msvcrt.locking(lock.fileno(), msvcrt.LK_UNLCK, 1)
            else:
                fcntl.flock(lock.fileno(), fcntl.LOCK_UN)


class OnlineLimits:
    def __init__(self, base, folder, *, context=None):
        self.base = clean_response_data(base)
        self.folder = folder
        self.pending = defaultdict(lambda: deque(maxlen=HISTORY))
        self.origins = defaultdict(lambda: deque(maxlen=HISTORY))
        self.context = dict(context or {})
        if self.context.get('session'):
            with writer_lock(folder):
                begin_history_session(folder,self.context['session'])
        self.history_retention=HistoryRetention()
        self.windows = 0
        self.grip_windows = 0
        self.last_changes = []
        self.last_log_timing = {}
        self.observed_max_speed=0.
        learned=_apply_clean_limits(self.base,read_limits(folder,base['key']))
        self.powertrain=PowertrainDiscovery(learned.get('shift'))
        self.power_pending={}
        self.limiter_pending=[]
        self.power_minis={}
        self.saved_upper_rpm=self.powertrain.upper_rpm
        self.power_ceiling_mini=None
        self.reset()




    def reset(self):
        if hasattr(self,'powertrain'):self.powertrain.interrupt()
        self.frames=[];self.previous=None;self.awaiting_confirmation=deque()
        self.frame_minis=[];self.window_minis=[]
        self.current_observations={};self.current_frame_observations={}
        self.last_evidence_end=None;self.cooldown_ms=0

    def observe(self, frame, clean=True, *, curvature=0., lateral_m=None, mini=None,
                grip_target_g=None, tracking_error_m=None,shifting=False,requested_yaw_rate=None,corner_limit=None):
        vehicle = (frame.car_ordinal, frame.car_pi, frame.drivetrain)
        previous = self.previous
        dt = (frame.timestamp_ms - previous.timestamp_ms) & 0xffffffff if previous else 0
        active = (clean and frame.is_race_on and frame.race_position > 0
                  and vehicle == (self.base['ordinal'], self.base['pi'], self.base['drivetrain']))
        if active and (previous is None or 0 < dt < 0x80000000) and corner_limit:
            self._observe_corner_limit(frame,corner_limit,mini)
        valid = (active and frame.vel_z > 5 and 6 < frame.speed_mps < MAX_OBSERVATION_SPEED
                 and math.hypot(frame.ax, frame.az) < 4.5 * G and abs(frame.ay) < 1.5 * G
                 and abs(frame.pitch) < .18 and abs(frame.roll) < .33
                 and abs(frame.smashable_vel_diff) < 1.
                 and max(frame.susp_fl, frame.susp_fr, frame.susp_rl, frame.susp_rr) > .02)
        if previous and valid and dt == 0:
            return  # A repeated game tick carries no new evidence.
        if previous and (not 0 < dt <= 120 or abs(frame.speed_mps - previous.speed_mps) > 1. + dt*.045
                         or math.hypot(frame.pos_x-previous.pos_x, frame.pos_z-previous.pos_z)
                         > 3. + frame.speed_mps*dt*.0015):
            valid = False
        if not valid:
            self.reset()
            self.cooldown_ms = 500
        else:
            self.observed_max_speed=max(self.observed_max_speed,frame.speed_mps)
        self.previous = frame
        if not valid or self.cooldown_ms > 0:
            if valid:
                self.cooldown_ms -= dt
            return
        self.current_frame_observations={
            'speed_mps':frame.speed_mps,'lateral_g':abs(frame.ax)/G,
            'longitudinal_g':frame.az/G,'steering_fraction':frame.steer/127.,
            'front_slip':max(abs(frame.combined_slip_fl),abs(frame.combined_slip_fr)),
            'rear_slip':max(abs(frame.combined_slip_rl),abs(frame.combined_slip_rr))}
        if math.isfinite(frame.engine_power_w):
            self.current_frame_observations['power_w']=frame.engine_power_w
        # Power, RPM ceilings and gear ratios are reference-only; never
        # collect live shifting evidence from an Apex-driven lap.
        self.frames.append(frame)
        self.frame_minis.append(mini)
        buffers=(self.frames,self.frame_minis)
        # Retain the shortest rolling window covering a fixed 100 ms.
        while len(self.frames)>4 and ((frame.timestamp_ms-self.frames[1].timestamp_ms)&0xffffffff)>=WINDOW_MS:
            for samples in buffers:samples.pop(0)
        self.window_minis=list(dict.fromkeys(m for m in self.frame_minis if m is not None and m>0))
        # Assess the rolling telemetry on every fresh frame once it has enough
        # history. Overlapping assessments do not count as independent evidence.
        while self.awaiting_confirmation:
            origin, observations = self.awaiting_confirmation[0]
            if ((frame.timestamp_ms-origin[2])&0xffffffff)<IMPACT_CONFIRM_MS:break
            self.awaiting_confirmation.popleft()
            for name,value in observations.items():
                self.pending[name].append(round(value,5))
                self.origins[name].append(origin)
            self.windows += 1
        if len(self.frames)<4 or ((frame.timestamp_ms-self.frames[0].timestamp_ms)&0xffffffff)<WINDOW_MS:
            return
        self.current_observations=self.measure(self.frames)
        fresh=(self.last_evidence_end is None or
               0<((self.frames[0].timestamp_ms-self.last_evidence_end)&0xffffffff)<0x80000000)
        if fresh:
            if self.current_observations:
                origin=(int(frame.lap_no),self.frames[0].timestamp_ms,frame.timestamp_ms,tuple(self.window_minis))
                self.awaiting_confirmation.append((origin,self.current_observations))
            self.last_evidence_end=frame.timestamp_ms

    def _observe_corner_limit(self,frame,corner_limit,mini):
        """The live intervention already qualified this frame for grip learning."""
        if corner_limit.get('corner_limit_observation') != 1:
            return
        reduction=corner_limit.get('corner_limit_reduction_pct')
        if (not isinstance(reduction,(int,float)) or not math.isfinite(reduction)
                or not 0. < reduction <= 10. or not math.isfinite(frame.speed_mps)
                or frame.speed_mps < 0.):
            return
        signal='corner_limit_1kmh/'+str(int(frame.speed_mps*3.6+.5))
        tick=frame.timestamp_ms
        origin=(int(frame.lap_no),tick,tick,(mini,) if mini else ())
        self.pending[signal].append(round(reduction,5))
        self.origins[signal].append(origin)
        self.windows+=1
        self.grip_windows+=1

    def measure(self,frames):
        """No powertrain measurements are learned from Apex laps."""
        return {}

    def save(self,*,no_changes_lap=None):
        if (not self.windows and not self.power_pending and not self.limiter_pending
                and self.powertrain.upper_rpm==self.saved_upper_rpm
                and no_changes_lap is None):return None
        from .v5_vehicle import atomic_json,utc_now
        with writer_lock(self.folder):
            doc=read_limits(self.folder,self.base['key'])
            previous=_apply_clean_limits(self.base,doc)
            previous_estimates=dict(doc.get('capacity_estimates',{}))
            prior=doc.get('observations',{})
            pending={k:list(v) for k,v in self.pending.items() if k.startswith('corner_limit_1kmh/')}
            origins={k:list(self.origins.get(k,())) for k in pending}
            evidence,candidates,admitted,locations=admit_evidence(prior,doc.get('candidates',{}),pending,origins)
            direct=dict(doc.get('powertrain_samples') or {})
            powers=dict(direct.get('power_w_by_rpm',{}))
            direct['power_w_by_rpm']=powers
            fresh={}  # Historical powertrain data is retained, never extended.
            doc={'schema':1,'vehicle':self.base['key'],'updated':utc_now(),'observations':evidence,
                 'candidates':candidates,'powertrain_samples':direct,
                 'braking_response_observations':doc.get('braking_response_observations',[]),
                 'capacity_estimates':capacity_estimates(doc.get('capacity_estimates',{}),prior,evidence,admitted),
                 'revision':doc.get('revision',0)+1,'windows':doc.get('windows',0)+self.windows,
                 'observed_max_speed_mps':max(previous['values'].get('observed_max_speed_mps',0.),self.observed_max_speed),
                 'learning_baseline':doc.get('learning_baseline') or self.base}
            profile=_stable_clean_profile(previous,_apply_clean_limits(self.base,doc))
            entry=revision_entry(previous,profile,self.windows,admitted)
            if fresh or self.powertrain.upper_rpm!=self.saved_upper_rpm:
                entry['direct_power']=dict(count=len(fresh),
                    minis=sorted({self.power_minis[rpm] for rpm in fresh if self.power_minis.get(rpm)} |
                                 ({self.power_ceiling_mini} if self.power_ceiling_mini else set())),
                    rpm_range=[min(map(int,fresh)),max(map(int,fresh))] if fresh else [],upper_rpm=self.powertrain.upper_rpm)
                if 'shifting' not in entry['groups']:entry['groups'].append('shifting')
            if no_changes_lap is not None:entry.update(event='lap_no_changes',lap=no_changes_lap)
            entry['context']=self.context
            if any(k.startswith('ratio/') for k in admitted):entry['gear_ratio_window_limit']=GEAR_RATIO_WINDOWS
            start=time.perf_counter_ns()
            def explain_profile(trial):
                estimates=capacity_estimates(previous_estimates,prior,trial['observations'],trial['_admitted'])
                return _apply_clean_limits(self.base,{**trial,'capacity_estimates':estimates})
            explain_revision(entry,prior,doc,admitted,locations,HISTORY,explain_profile)
            explain_ms=(time.perf_counter_ns()-start)/1e6
            doc['published']={'values':profile['values'],'shift':profile['shift']}
            start=time.perf_counter_ns()
            atomic_json(history_file(self.folder,doc['revision']),entry)
            atomic_json(self.folder/'online_limits.json',doc,compact=True)
            self.history_retention.retain(self.folder,entry)
            self.last_log_timing=dict(learning_explain_ms=explain_ms,learning_history_write_ms=(time.perf_counter_ns()-start)/1e6)
            self.last_changes=entry['changes']
        self.pending.clear();self.origins.clear();self.windows=0;self.grip_windows=0
        self.power_pending.clear();self.power_minis.clear()
        self.limiter_pending.clear()
        self.saved_upper_rpm=self.powertrain.upper_rpm;self.power_ceiling_mini=None
        return profile
