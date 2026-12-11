"""Lap-to-lap pedal feedforward corrections; reference speeds never change.

All observation, fitting and persistence runs on the ordered storage worker.
The control thread only interpolates two immutable, bounded correction arrays.
"""
from bisect import bisect_right
from collections import deque
from pathlib import Path
import json
import math

from .v5_mini_speed_learning import context_key
from .v5_track_awareness import atomic_json, utc_now

FILE = 'pedal_speed_corrections.json'
LOG_FIELDS = ('pedal_learning_context', 'pedal_correction_revision',
              'pedal_learning_active', 'learned_throttle_correction', 'learned_brake_correction')
MAX_CORRECTION = .30
MAX_LAP_STEP = .04


def speed_error_stats(rows, lap):
    """Measured actual minus requested speed; average cannot cancel opposite errors."""
    errors=[]
    for row in rows:
        if row.get('controller_state')!='TRACK' or row.get('manual_override'):
            continue
        try:
            target=float(row['target_kmh']);actual=float(row['speed_kmh'])
        except (KeyError,TypeError,ValueError):
            continue
        if math.isfinite(target) and math.isfinite(actual) and target>0.:
            errors.append(actual-target)
    if not errors:return {}
    absolute=sorted(map(abs,errors));n=len(errors)
    return dict(lap=lap,frames=n,mean_abs_kmh=round(sum(absolute)/n,2),
                bias_kmh=round(sum(errors)/n,2),max_abs_kmh=round(absolute[-1],2),
                p95_abs_kmh=round(absolute[round((n-1)*.95)],2),
                within_2_kmh_pct=round(sum(e<=2. for e in absolute)*100./n,1))


def finish_samples(rows, elapsed, length):
    """Drop only an authenticated terminal position-wrap packet.

    Forza can wrap the station one packet before its lap number. The command
    in that packet belongs to the new start, not the old lap's final corner.
    Interior wraps, early resets, large gaps and incomplete coverage still fail
    the ordinary admission checks below.
    """
    end=len(rows)
    try:
        while (end>1 and float(rows[end-1]['progress_m'])<10.
               and abs(float(rows[end-1]['lap_t'])-elapsed)<=.05):
            end-=1
        if (end<len(rows) and float(rows[end-1]['progress_m'])>=length-10.
                and 0.<float(rows[-1]['lap_t'])-float(rows[end-1]['lap_t'])<=.05
                and 0<((int(rows[-1]['game_timestamp_ms'])-int(rows[end-1]['game_timestamp_ms']))&0xffffffff)<=100):
            return rows[:end]
    except (KeyError,TypeError,ValueError):
        pass
    return rows


def clip(value, low, high):
    return max(low, min(high, value))


def correction_at(data, station):
    """Two scalars, O(log n), no file access or array construction per frame."""
    if not data or not data.get('stations'):
        return 0., 0.
    axis = data['stations']; length = data['length_m']
    station = station % length if data['closed'] else clip(station, 0., length)
    i = bisect_right(axis, station)-1; j = i+1
    if data['closed']:
        a = axis[i] if i >= 0 else axis[-1]-length
        b = axis[j] if j < len(axis) else axis[0]+length
        i %= len(axis); j %= len(axis)
    else:
        i = max(0, i); j = min(len(axis)-1, j)
        a, b = axis[i], axis[j]
    fraction = clip((station-a)/max(1e-6, b-a), 0., 1.)
    return tuple(data[name][i]+fraction*(data[name][j]-data[name][i])
                 for name in ('throttle', 'brake'))


class PedalCorrectionLearning:
    def __init__(self, route, gates, vehicle, folder, session, response_s=.10):
        self.key = context_key(route, gates, vehicle, 0.)
        self.vehicle = vehicle; self.folder = Path(folder); self.session = Path(session)
        self.response_s = clip(response_s, .05, .25)
        self.length = float(route.length); self.closed = bool(route.closed)
        count = max(2, math.ceil(self.length/5.))
        self.axis = [(i+.5)*self.length/count for i in range(count)]
        self.throttle = [0.]*count; self.brake = [0.]*count
        self.revision = 0; self.passes = 0; self.mean_error_kmh = None; self.speed_error={}
        self.last_update = 'Waiting for a complete clean reference-speed lap'
        self.pending = {}; self.last_record = None
        try:
            saved = json.loads((self.folder/FILE).read_bytes()).get('contexts', {}).get(self.key, {})
            values = [*saved['throttle'], *saved['brake']]
            if (saved['stations'] == self.axis and saved['length_m'] == self.length
                    and saved['closed'] == self.closed and len(values) == 2*count
                    and all(type(x) in (int, float) and math.isfinite(x) and abs(x) <= MAX_CORRECTION for x in values)):
                self.throttle = list(saved['throttle']); self.brake = list(saved['brake'])
                self.revision = int(saved['revision']); self.passes = int(saved['passes'])
                self.mean_error_kmh = saved.get('mean_error_kmh')
                self.speed_error = saved.get('speed_error',{})
                self.last_record = saved.get('last_record')
                self.last_update = saved.get('last_update', self.last_update)
        except (OSError, ValueError, KeyError, TypeError):
            pass
        self._sources = {self.revision:self.snapshot()}

    def snapshot(self):
        return dict(key=self.key, revision=self.revision, stations=list(self.axis),
                    length_m=self.length, closed=self.closed, throttle=list(self.throttle),
                    brake=list(self.brake), passes=self.passes, mean_error_kmh=self.mean_error_kmh,
                    speed_error=dict(self.speed_error),
                    last_update=self.last_update, last_record=self.last_record)

    def status(self, enabled):
        return dict(enabled=enabled, revision=self.revision, passes=self.passes,
                    mean_error_kmh=self.mean_error_kmh, last_update=self.last_update,
                    speed_error=dict(self.speed_error),
                    max_throttle_correction=max(map(abs, self.throttle)),
                    max_brake_correction=max(map(abs, self.brake)))

    def observe(self, row):
        lap = int(row['lap_no'])
        sample = {k:row.get(k) for k in (
            'lap_t', 'game_timestamp_ms', 'progress_m', 'speed_kmh', 'target_kmh',
            'target_rate_mps2', 'actual_speed_rate_mps2', 'observed_game_throttle',
            'observed_game_brake', 'throttle', 'brake', 'traction_cut', 'understeer_lift',
            'understeer_throttle_cut', 'lateral_error_m', 'manual_override', 'controller_state',
            'pedal_learning_context', 'pedal_correction_revision', 'pedal_learning_active',
            'shift', 'teleport_or_respawn', 'code_update_mixed_lap')}
        self.pending.setdefault(lap, []).append(sample)
        # Bound partial, paused and interrupted laps as well as completed ones.
        if len(self.pending[lap]) > 36000:
            self.pending[lap] = []  # Cannot admit a truncated lap below.
        while len(self.pending) > 4:
            self.pending.pop(next(iter(self.pending)))

    @staticmethod
    def _number(row, key):
        value = float(row[key])
        if not math.isfinite(value):
            raise ValueError('Nonfinite '+key)
        return value

    def complete(self, meta):
        rows = self.pending.pop(int(meta['lap_no']), [])
        if (not meta.get('valid') or not meta.get('complete') or meta.get('reasons')
                or meta.get('incident_stations') or len(rows) < 20):
            return False
        if f"car_{meta['car_ordinal']}_pi_{meta['car_pi']}_dt_{meta['drivetrain']}" != self.vehicle:
            return False
        if self.last_record == meta['id']:
            return False
        previous_stats=self.speed_error
        try:
            rows=finish_samples(rows,float(meta['elapsed']),self.length)
            self.speed_error=speed_error_stats(rows,int(meta['lap_no']))
            result=self._fit(rows, meta)
            if not result:self.speed_error=previous_stats
            return result
        except (ValueError, KeyError, TypeError, OverflowError):
            self.speed_error=previous_stats
            return False  # Invalid evidence never changes the working correction.

    def _fit(self, rows, meta):
        times = []; stations = []
        source_revision = rows[0]['pedal_correction_revision']
        source = self._sources.get(source_revision)
        if source is None:
            return False
        for row in rows:
            if (row['pedal_learning_context'] != self.key or not row['pedal_learning_active']
                    or row['pedal_correction_revision'] != source_revision
                    or row['controller_state'] != 'TRACK' or row['manual_override']
                    or row['teleport_or_respawn'] or row['code_update_mixed_lap']):
                return False
            times.append(self._number(row, 'lap_t')); stations.append(self._number(row, 'progress_m'))
        if (times[0] > .1 or stations[0] > 10. or self.length-stations[-1] > 10.
                or abs(float(meta['elapsed'])-times[-1]) > .1
                or any(not 0. < b-a <= .100 for a,b in zip(times,times[1:]))
                or any(b < a-2. for a,b in zip(stations,stations[1:]))):
            return False
        # Scale pedal changes with demonstrated response, not a car/track constant.
        accel = sorted(self._number(r, 'actual_speed_rate_mps2') for r in rows)
        positive = [v for v in accel if v > .5]; negative = [-v for v in accel if v < -.5]
        gas_capacity = max(2., positive[int(.9*(len(positive)-1))] if positive else 2.)
        negative.sort()
        brake_capacity = max(2., negative[int(.9*(len(negative)-1))] if negative else 2.)
        sums = [[0.,0.,0.,0.] for _ in self.axis]
        history = deque(); blocked_until = float('-inf'); errors = []; last_tick = None
        for row,t,s in zip(rows,times,stations):
            tick = int(row['game_timestamp_ms'])
            if last_tick is not None:
                elapsed_tick=(tick-last_tick)&0xffffffff
                if elapsed_tick==0:
                    # Forza occasionally stamps consecutive packets with the
                    # same tick. Ignore that local observation, not the lap.
                    history.clear();blocked_until=t+self.response_s
                    continue
                if elapsed_tick>100:return False
            last_tick = tick
            limited = (self._number(row,'traction_cut') > .01 or row['understeer_lift']
                       or self._number(row,'understeer_throttle_cut') > .01
                       or abs(self._number(row,'lateral_error_m')) > 2. or row['shift'])
            if limited:
                blocked_until = t+self.response_s+.15
                history.clear()
            history.append((t,s,row))
            while len(history)>1 and history[1][0] <= t-self.response_s:
                history.popleft()
            target = self._number(row, 'target_kmh')/3.6
            actual = self._number(row, 'speed_kmh')/3.6
            if target < 5. or actual < 5.:
                continue
            error = target-actual; errors.append(abs(error)*3.6)
            if t <= blocked_until or t-history[0][0] < .8*self.response_s:
                continue
            _,cause_s,cause = history[0]
            rate = self._number(cause,'target_rate_mps2')
            mismatch = self._number(row,'target_rate_mps2')-self._number(row,'actual_speed_rate_mps2')
            if abs(error) < .5/3.6:
                continue
            correction = error/.5+.15*mismatch
            gas = max(self._number(cause,'throttle'),self._number(cause,'observed_game_throttle'))
            brake = max(self._number(cause,'brake'),self._number(cause,'observed_game_brake'))
            i = min(len(sums)-1, max(0,int(cause_s/self.length*len(sums))))
            if brake > .02 or rate < -.5:
                delta = clip(-.15*correction/brake_capacity, -MAX_LAP_STEP, MAX_LAP_STEP)
                if (delta>0. and brake>=.98) or (delta<0. and brake<=.02):
                    continue  # Saturation is not evidence for unlimited accumulation.
                sums[i][2] += delta; sums[i][3] += 1.
            else:
                delta = clip(.15*correction/gas_capacity, -MAX_LAP_STEP, MAX_LAP_STEP)
                if (delta>0. and gas>=.98) or (delta<0. and gas<=.02):
                    continue
                sums[i][0] += delta; sums[i][1] += 1.
        new = []; counts = []
        for channel,name,previous in ((0,'throttle',self.throttle),(2,'brake',self.brake)):
            # Smooth supported proposals only. Do not propagate into an
            # unobserved acceleration/braking phase or across an evidence gap.
            updates = [item[channel]/item[channel+1] if item[channel+1]>=2 else None for item in sums]
            values = list(previous); changed = 0
            for i,delta in enumerate(updates):
                if delta is None:
                    continue
                neighbors = [(updates[j%len(updates)], weight) for j,weight in ((i-1,1),(i,2),(i+1,1))
                             if (self.closed or 0<=j<len(updates)) and updates[j%len(updates)] is not None]
                delta = sum(v*w for v,w in neighbors)/sum(w for _,w in neighbors)
                # A saved lap may finish fitting after the next lap begins.
                # Credit the correction actually driven, never add its error
                # twice to a newer, not-yet-driven pending correction.
                candidate = round(clip(source[name][i]+delta, -MAX_CORRECTION, MAX_CORRECTION),5)
                if abs(candidate-previous[i]) >= .001:
                    values[i] = candidate; changed += 1
            new.append(values); counts.append(changed)
        self.passes += 1; self.last_record = meta['id']
        self.mean_error_kmh = round(sum(errors)/len(errors),2) if errors else None
        self.throttle,self.brake = new
        if any(counts):
            self.revision += 1
            self._sources[self.revision] = self.snapshot()
            while len(self._sources)>4:self._sources.pop(next(iter(self._sources)))
            self.last_update = f"Lap {meta['lap_no']}: throttle {counts[0]} / brake {counts[1]} locations corrected"
        else:
            self.last_update = f"Lap {meta['lap_no']}: no pedal changes; limited or already matching"
        self.save()
        with (self.session/'pedal_correction_events.jsonl').open('a',encoding='utf8') as stream:
            stream.write(json.dumps(dict(utc=utc_now(),record_id=meta['id'],lap=meta['lap_no'],
                **self.status(True)),separators=(',',':'))+'\n')
        return True

    def save(self):
        try:
            document = json.loads((self.folder/FILE).read_bytes())
        except (OSError, ValueError):
            document = {}
        if not isinstance(document,dict): document = {}
        if not isinstance(document.get('contexts'),dict): document['contexts'] = {}
        document['schema'] = 1; document['contexts'][self.key] = self.snapshot()
        atomic_json(self.folder/FILE,document,compact=True)
        atomic_json(self.session/FILE,self.snapshot(),compact=True)
