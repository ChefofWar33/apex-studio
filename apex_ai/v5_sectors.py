"""Reference-based sector timing for the map. All timings use the game's lap clock."""
import csv
from array import array
from bisect import bisect_right
from dataclasses import dataclass
import json
import math
from pathlib import Path

import numpy as np

from .v5_sector_layout import reference_layout,sector_ends,sector_number

# Legacy constants remain for older recorded/test layouts only.
MINIS_PER_SECTOR = 8
COUNT = 3 * MINIS_PER_SECTOR
CURRENT_SLIDERS = {'speed_adjustment_percent':'Speed adjustment'}
DRIVE_SLIDERS = {'grip_limit_margin_percent':'Grip limit margin','self_learning_speed':'Legacy grip probe'}
SLIDER_NAMES = {'high_margin':'High-speed corner pace','lateral_margin':'Corner throttle',
                'traction_margin':'Acceleration','brake_margin':'Brake timing'}
COLORS = {'all-time best':'#c291ff','reference pace':'#c291ff', 'ahead of best lap':'#71d98c', 'slower':'#f1c75b', 'pending':'#5d7185'}


def add_load_interval(totals,gates,start,end,dt,longitudinal,lateral):
    """Time-weight end-sample loads, dividing a crossing interval between gates."""
    if not 0<dt<=.5 or end<start:return
    if longitudinal is None and lateral is None:return
    start=max(gates[0],min(start,gates[-1]))
    end=max(gates[0],min(end,gates[-1]))
    count=len(gates)-1
    mini=min(count,max(1,bisect_right(gates,start)))
    pos=start
    while mini<=count:
        stop=min(end,gates[mini])
        weight=dt if end==start else dt*(stop-pos)/(end-start)
        row=totals.setdefault(mini,[0.]*6)
        if len(row)<9:row.extend([None]*(9-len(row)))
        if longitudinal is not None:
            peak=6 if longitudinal>=0 else 7
            row[peak]=max(row[peak] or 0.,abs(longitudinal))
            slot=0 if longitudinal>0 else 2
            if longitudinal:
                row[slot]+=weight*abs(longitudinal)
                row[slot+1]+=weight
        if lateral is not None:
            row[8]=max(row[8] or 0.,abs(lateral))
            row[4]+=weight*abs(lateral)
            row[5]+=weight
        if stop>=end:break
        pos=stop
        mini+=1


def load_means(totals,mini):
    row=totals.get(mini,()) if mini is not None else tuple(map(sum,zip(*(r[:6] for r in totals.values()))))
    return tuple(row[i]/row[i+1] if row and row[i+1] else None for i in (0,2,4))


def peak_summary(loads,speeds,mini):
    load_rows=[loads[mini]] if mini in loads else [] if mini is not None else list(loads.values())
    speed_rows=[speeds[mini]] if mini in speeds else [] if mini is not None else list(speeds.values())
    def maximum(rows,index):
        return max((r[index] for r in rows if len(r)>index and r[index] is not None),default=None)
    return maximum(load_rows,6),maximum(load_rows,7),maximum(speed_rows,3),maximum(load_rows,8)


@dataclass
class LineError:
    total: float=0.
    count: int=0
    peak: float=0.
    position: tuple|None=None

    def record(self,error,position):
        if not self.count or abs(error)>abs(self.peak):
            self.peak,self.position=error,position
        self.total+=abs(error)
        self.count+=1

    @property
    def side(self):
        if self.peak==0:return 'on line'
        return 'left' if self.peak>0 else 'right'


def line_stats(errors,mini):
    if mini is not None:return errors.get(mini,LineError())
    worst=max(errors.values(),key=lambda item:abs(item.peak),default=LineError())
    return LineError(sum(item.total for item in errors.values()),sum(item.count for item in errors.values()),
                     worst.peak,worst.position)


def line_distances(errors,mini):
    stats=line_stats(errors,mini)
    return (stats.total/stats.count,abs(stats.peak)) if stats.count else (None,None)


def speed_summary(speeds,mini):
    missing=(None,None,None)
    if mini is not None:return tuple(speeds.get(mini,missing)[:3])
    minimum=min((row[1] for row in speeds.values() if row[1] is not None),default=None)
    return speeds.get(1,missing)[0],minimum,speeds.get(max(speeds,default=1),missing)[2]


def finite_value(raw,divisor=1.):
    try:value=float(raw)/divisor
    except (TypeError,ValueError):return None
    return value if math.isfinite(value) else None


def add_speed_interval(speeds,gates,start,end,v0,v1):
    if v1 is None or end<start:return
    count=len(gates)-1
    mini=min(count,max(1,bisect_right(gates,start)))
    while mini<=count:
        lo,hi=gates[mini-1:mini+1]
        if end<lo:break
        row=speeds.setdefault(mini,[None,None,None])
        if len(row)<4:row.append(None)
        def at(station):
            if station==end:return v1
            if v0 is not None:return v0+(v1-v0)*(station-start)/(end-start)
        if start<=lo<=end and row[0] is None:row[0]=at(lo)
        if start<hi<=end:row[2]=at(hi)
        candidates=[v for v in (row[0],row[1],row[2],v1 if lo<=end<=hi else None) if v is not None]
        if candidates:row[1]=min(candidates)
        peaks=[v for v in (row[3],at(max(start,lo)),at(min(end,hi))) if v is not None]
        if peaks:row[3]=max(peaks)
        mini+=1


def reference_timing(path, length, gates=None, loads=None,speeds=None,*,legacy=False):
    if gates is None and not legacy:
        try:gates=reference_layout(path,length)
        except (ValueError,KeyError,IndexError):
            gates=np.linspace(0.,length,max(3,math.ceil(length/160.))+1).tolist()
    times, distances = [], []
    channels=[]
    velocities=[]
    previous = None
    with Path(path).open(encoding='utf-8-sig', newline='') as stream:
        for row in csv.DictReader(stream):
            try:
                t = float(row.get('lap_t', row.get('cur_lap_time')))
                x = float(row.get('x', row.get('pos_x')))
                z = float(row.get('z', row.get('pos_z')))
            except (TypeError, ValueError):
                continue
            if not all(map(math.isfinite, (t, x, z))):
                continue
            if previous is None:
                distance = 0.
            else:
                step = math.hypot(x-previous[0], z-previous[1])
                if t <= times[-1] or step < .10:
                    continue
                distance = distances[-1]+step
            times.append(t)
            distances.append(distance)
            if loads is not None:
                channels.append((finite_value(row.get('az'),9.80665),finite_value(row.get('ax'),9.80665)))
            if speeds is not None:
                speed=finite_value(row.get('speed_kmh'))
                velocities.append(speed if speed is not None else finite_value(row.get('speed_mps'),1/3.6))
            previous = x, z
    if len(times) >= 3 and abs(distances[-1]-length) < .02*length:
        stations = np.asarray(distances) * (length/distances[-1])
        if gates is None:
            gates = np.interp(np.linspace(times[0], times[-1], COUNT+1), times, stations).tolist()
        if loads is not None:
            for i in range(1,len(times)):
                add_load_interval(loads,gates,stations[i-1],stations[i],times[i]-times[i-1],*channels[i])
        if speeds is not None:
            for i in range(1,len(times)):
                if times[i]-times[i-1]<=.5:
                    add_speed_interval(speeds,gates,stations[i-1],stations[i],velocities[i-1],velocities[i])
        return gates, np.interp(gates, stations, times).tolist()
    return gates if gates is not None else np.linspace(0., length, COUNT+1).tolist(), []


def reference_gates(path, length):
    return reference_timing(path, length)[0]


def split_durations(crossings):
    splits = {}
    ends=sector_ends(len(crossings)-1)
    starts=[0,*ends[:-1]]
    for i in range(1,len(crossings)):
        splits[i] = round(1000*(crossings[i]-crossings[i-1]))
        if i in ends:
            index=ends.index(i)
            splits[f'S{index+1}'] = round(1000*(crossings[i]-crossings[starts[index]]))
    return splits


def rank_split(key, ms, reference, session_best, *, first_is_green=False,personal_best=None):
    if ms<=0:return 'pending'
    if personal_best is not None and personal_best.get(key,0)>0 and ms<=personal_best[key]:return 'all-time best'
    if personal_best is None and reference.get(key,0)>0 and ms <= reference[key]:
        return 'reference pace'
    if session_best.get(key,0)>0:
        return 'ahead of best lap' if ms < session_best[key] else 'slower'
    return 'ahead of best lap' if first_is_green else 'pending'


class TraceSegment(array):
    def __new__(cls):
        segment=super().__new__(cls,'d')
        segment.speed_delta=array('f')
        return segment


class SectorTiming:
    def __init__(self, gates,*,on_split=None,on_valid_lap=None,on_completed_lap=None):
        self.gates = gates
        self.count=len(gates)-1
        self.sector_ends=sector_ends(self.count)
        self.on_split=on_split
        self.on_valid_lap=on_valid_lap
        self.on_completed_lap=on_completed_lap
        self.record_cars={}
        self.best_lap_ms = math.inf
        self.best_lap_splits = {}
        self.best_lap_number = None
        self.completed = []
        self.invalid_splits = {}
        self.current_reasons = set()
        self.record_reasons = {}
        self.final_settings = None
        self.trace = []
        self.loads = {}
        self.best_loads = {}
        self.speeds = {}
        self.best_speeds = {}
        self.line_errors = {}
        self.best_line_errors = {}
        self.previous_speed = None
        self.finished = False
        self.last_clean = None
        self.lap = None
        self.valid = False
        self.results = {}
        self.grip_offsets = {}
        self.speed_adjustments = {}
        self.cursor = 0
        self.columns = None

    def _split(self, key, seconds):
        ms = round(seconds*1000)
        self.results[key] = (ms, rank_split(key, ms, {}, self.best_lap_splits))
        if self.on_split is not None:self.on_split(key,ms,self.lap,self.car)

    def _cross(self, station, elapsed):
        while self.next_gate <= self.count and self.gates[self.next_gate] <= station:
            boundary = self.gates[self.next_gate]
            fraction = (boundary-self.station)/(station-self.station)
            crossing = self.elapsed + fraction*(elapsed-self.elapsed)
            if self.last_cross is not None:
                self._split(self.next_gate, crossing-self.last_cross)
            if self.next_gate in self.sector_ends:
                if self.sector_start is not None:
                    self._split('S'+str(self.sector_ends.index(self.next_gate)+1), crossing-self.sector_start)
                self.sector_start = crossing
            self.last_cross = crossing
            self.next_gate += 1

    def _finish(self, elapsed):
        self._cross(self.gates[-1], elapsed)
        lap_ms = round(elapsed*1000)
        if self.valid and lap_ms < self.best_lap_ms:
            self.best_lap_ms = lap_ms
            self.best_lap_number = self.lap
            self.best_loads = self.loads
            self.best_speeds = self.speeds
            self.best_line_errors = self.line_errors
            self.best_lap_splits = {key: ms for key, (ms, _) in self.results.items()}
        if self.valid:self.last_clean = self.lap, self.results.copy()
        if self.valid and getattr(self,'_record_full_start',False) and self.on_valid_lap is not None:
            self.on_valid_lap(self.lap,self.car,self.results.copy())
        if getattr(self,'_record_full_start',False) and self.on_completed_lap is not None:
            self.on_completed_lap(self.lap,self.car,self.results.copy(),tuple(self.current_reasons))
        record=(self.lap,lap_ms,self.results.copy() if self.valid else {},self.final_settings,
                self.trace,self.loads,self.speeds,self.line_errors)
        self.completed.append(record)
        self.record_cars[id(record)]=self.car
        self.record_reasons[id(record)]=tuple(sorted(self.current_reasons))
        if not self.valid:self.invalid_splits[id(record)]=self.results.copy()
        self.finished = True
        self.valid = False

    def sample(self, lap, elapsed, station, tick, car, incident, settings=None, position=None,loads=None,speed=None,line_error=None,reason=None,target_speed=None):
        length = self.gates[-1]
        if lap != self.lap or car != getattr(self,'car',None):
            observed_start=(self.lap is not None and car==getattr(self,'car',None) and lap==self.lap+1
                and (self.station>=length-8. or self.finished) and 0<(tick-self.tick)<=500)
            if (self.lap is not None and not self.finished and lap == self.lap+1
                    and self.car == car and self.station >= length-8.):
                finish = self.elapsed + (tick-self.tick)/1000. - elapsed
                if self.elapsed <= finish <= self.elapsed+.5:
                    dt=(tick-self.tick)/1000.
                    if 0<dt<=.5 and self.previous_speed is not None and speed is not None and not incident:
                        crossing_speed=self.previous_speed+(speed-self.previous_speed)*(finish-self.elapsed)/dt
                        add_speed_interval(self.speeds,self.gates,self.station,length,self.previous_speed,crossing_speed)
                    self._finish(finish)
            # The lap timer can wrap one packet before the track-position lookup.
            # This is the new lap's start, not a visit to its finish line. Otherwise
            # the following packet manufactures a 17 ms lap and freezes its splits.
            if 0 <= elapsed <= .5 and station >= length-8.:
                if not observed_start:
                    return  # Wait for a coherent start when attaching mid-stream.
                station = 0.
            self.finished = False
            self.current_reasons=set()
            self.lap, self.car = lap, car
            self._record_full_start=observed_start or (elapsed==0. and station<=1.)
            self.valid = 0 <= elapsed <= .5 and station <= min(25.,self.gates[1])
            if not self.valid:self.current_reasons.add('Incomplete lap')
            self.station = self.elapsed = self.last_cross = self.sector_start = 0.
            self.next_gate, self.results = 1, {}
            if not self.valid:
                self.station,self.elapsed=station,elapsed
                self.next_gate=min(self.count+1,max(1,bisect_right(self.gates,station)))
                self.last_cross=self.sector_start=None
            self.final_settings = None
            self.trace = []
            self.loads = {}
            self.speeds = {}
            self.line_errors = {}
            self.previous_speed = speed if self.valid else None
        if reason:self.current_reasons.add(reason)
        if not self.finished:
            self.final_settings = settings
            dt=elapsed-self.elapsed
            end=length if self.station>=length-8 and station<self.gates[1] else station
            if line_error is not None and math.isfinite(station):
                mini=min(self.count,max(1,bisect_right(self.gates,end)))
                if mini not in self.line_errors:self.line_errors[mini]=LineError()
                self.line_errors[mini].record(line_error,position)
            if not incident and 0<=dt<=.5 and end-self.station<=max(5.,dt*130.+3.):
                add_speed_interval(self.speeds,self.gates,self.station,end,self.previous_speed,speed)
            if loads and not incident and end-self.station<=max(5.,dt*130.+3.):
                add_load_interval(self.loads,self.gates,self.station,end,dt,*loads)
            if position is None:
                if self.trace and self.trace[-1]:self.trace.append(TraceSegment())
            else:
                dt=elapsed-self.elapsed
                if not self.trace or (self.trace[-1] and
                        (dt<0 or dt>.5 or math.dist(position,self.trace[-1][-3:-1])>max(5.,dt*130.+3.))):
                    self.trace.append(TraceSegment())
                self.trace[-1].speed_delta.append(speed-target_speed if speed is not None and target_speed is not None else math.nan)
                self.trace[-1].extend(position)
                self.trace[-1].append(line_error if line_error is not None else math.nan)
        if incident or elapsed < self.elapsed or elapsed-self.elapsed > .5:
            self.valid = False
        if elapsed < self.elapsed or elapsed-self.elapsed > .5:
            self.current_reasons.add('Incomplete lap')
        if not self.finished:
            if (self.station >= length-8. and station < self.gates[1]
                    and self.elapsed <= elapsed <= self.elapsed+.5):
                self._finish(elapsed)
            elif (elapsed<self.elapsed or elapsed-self.elapsed>.5 or station<self.station-10.
                    or station-self.station>max(5.,(elapsed-self.elapsed)*130.+3.)):
                self.valid = False
                if not reason:self.current_reasons.add('Incomplete lap')
                # Resume timing at the next observed gate after a gap or reset.
                # A sector spanning missing travel has no measurable split.
                self.next_gate=min(self.count+1,max(1,bisect_right(self.gates,station)))
                self.last_cross=self.sector_start=None
            elif station > self.station:
                self._cross(station, elapsed)
        self.previous_speed=None if incident else speed
        self.station,self.elapsed,self.tick = station,elapsed,tick

    def record_grip(self,lap,station,offset):
        offset=finite_value(offset)
        if offset is None:return
        mini=min(len(self.gates)-1,max(1,bisect_right(self.gates,station)))
        self.grip_offsets.setdefault(lap,{})[mini]=offset

    def record_speed_adjustment(self,lap,station,current,best=None,effective=None,base=None):
        current=finite_value(current)
        if current is None:return
        mini=min(self.count,max(1,bisect_right(self.gates,station)))
        self.speed_adjustments.setdefault(lap,{})[mini]=dict(current=current,best=finite_value(best),effective=finite_value(effective),base=finite_value(base))

    def read_more(self, path):
        # Read only complete appended records. Limit work per Studio refresh.
        with path.open('rb') as stream:
            stream.seek(self.cursor)
            if self.columns is None:
                header = stream.readline()
                if not header.endswith(b'\n'):
                    return
                fields = next(csv.reader([header.decode('utf-8-sig')]))
                sliders=CURRENT_SLIDERS if 'tune_speed_adjustment_percent' in fields else DRIVE_SLIDERS if 'tune_grip_limit_margin_percent' in fields else SLIDER_NAMES
                self.tune_columns = [fields.index('tune_'+key) if 'tune_'+key in fields else None for key in sliders]
                self.position_columns = (fields.index('x'),fields.index('z')) if 'x' in fields and 'z' in fields else None
                self.target_column=fields.index('target_kmh') if 'target_kmh' in fields else None
                self.state_column=fields.index('controller_state') if 'controller_state' in fields else None
                self.error_column=fields.index('lateral_error_m') if 'lateral_error_m' in fields else None
                self.speed_column=fields.index('speed_kmh') if 'speed_kmh' in fields else None
                self.load_columns=[fields.index(k) if k in fields else None for k in ('measured_longitudinal_g','measured_lateral_g')]
                self.speed_adjustment_columns=[fields.index(k) if k in fields else None for k in ('mini_sector_speed_percent','mini_sector_speed_best_percent','mini_sector_speed_effective_percent','mini_sector_speed_base_percent')]
                self.grip_column=fields.index('mini_sector_grip_offset_g') if 'mini_sector_grip_offset_g' in fields else None
                self.code_column=fields.index('code_update_mixed_lap') if 'code_update_mixed_lap' in fields else None
                self.columns = [fields.index(k) for k in ('lap_no','lap_t','progress_m','game_timestamp_ms',
                                                          'vehicle_model_key','track_event_type','manual_override')]
                self.cursor = stream.tell()
            block = stream.read(1024*1024)
            end = block.rfind(b'\n')+1
            if not end:
                return
            for row in csv.reader(block[:end].decode('utf8').splitlines()):
                try:
                    n,t,s,tick,car,event,manual = (row[i] for i in self.columns)
                    settings=tuple(row[i] if i is not None and i<len(row) else '' for i in self.tune_columns)
                    position=None
                    if self.position_columns:
                        try:
                            coords=tuple(float(row[i]) for i in self.position_columns)
                            if all(map(math.isfinite,coords)):position=coords
                        except (IndexError,ValueError):pass
                    loads=tuple(finite_value(row[i]) if i is not None and i<len(row) else None for i in self.load_columns)
                    speed=finite_value(row[self.speed_column]) if self.speed_column is not None and self.speed_column<len(row) else None
                    error=finite_value(row[self.error_column]) if self.error_column is not None and self.error_column<len(row) else None
                    manual_active=manual.lower() in ('1','true')
                    reason=('Collision detected' if 'collision' in event else
                            'Checkpoint missed' if 'checkpoint' in event else
                            'Manual override' if manual_active else None)
                    mixed=self.code_column is not None and row[self.code_column].lower() in ('1','true')
                    if mixed and not reason:reason='Code updated during lap'
                    self.sample(int(n),float(t),float(s),int(tick),car,bool(event) or manual_active or mixed,
                                settings,position,loads,speed,error,reason=reason,
                                target_speed=(finite_value(row[self.target_column]) if self.target_column is not None
                                              and not manual_active and (self.state_column is None or row[self.state_column]=='TRACK') else None))
                    values=[row[i] if i is not None and i<len(row) else None for i in self.speed_adjustment_columns]
                    self.record_speed_adjustment(int(n),float(s),*values)
                    if self.grip_column is not None and self.grip_column<len(row):
                        self.record_grip(int(n),float(s),row[self.grip_column])
                except (ValueError,IndexError):
                    self.valid = False
                    self.current_reasons.add('Incomplete lap')
            self.cursor += end


class ManualSectorTiming(SectorTiming):
    """Transient F7 timing, including complete splits when opened midway through a lap."""
    def __init__(self,gates,*,on_split=None,on_valid_lap=None):
        super().__init__(gates,on_split=on_split,on_valid_lap=on_valid_lap)
        self.overlay_times={}
        self.previous_lap_splits={}
        self.improved_minis=set()
        self.session_best_minis={}
        self.last_mini=None
        self.entry=None
        self.last_sample=None
        self.free_lap=1
        self.free_start=None
        self.free_started_at_gate=False

    def _overlay_split(self,mini,ms):
        self.overlay_times[mini]=ms
        self.last_mini=mini
        self.session_best_minis[mini]=min(ms,self.session_best_minis.get(mini,ms))
        previous=self.previous_lap_splits.get(mini)
        if previous is not None and ms<previous:self.improved_minis.add(mini)
        else:self.improved_minis.discard(mini)

    def observe(self,frame,station,offset,on_course,*,collision=False):
        tick=frame.timestamp_ms
        previous=self.last_sample
        if previous and tick==previous[0]:return
        length=self.gates[-1]
        racing=frame.race_position>0
        car=(frame.car_ordinal,frame.car_pi,frame.drivetrain,racing)
        wrap=False
        continuous=False
        if previous:
            old_tick,old_s,old_car,old_lap,old_elapsed,old_on_course=previous
            dt=(tick-old_tick)/1000.
            wrap=old_s>length-8. and station<self.gates[1]
            travel=station-old_s+(length if wrap else 0.)
            continuous=(car==old_car and old_on_course and on_course and 0<dt<=.5
                        and -3.<=travel<=max(5.,130.*dt+3.))
        if not racing:
            if self.free_start is None:self.free_start=tick
            if wrap and continuous:
                self.free_lap+=1
                self.free_start=tick-round((tick-old_tick)*station/max(travel,1e-6))
                self.free_started_at_gate=True
            lap,elapsed=self.free_lap,(tick-self.free_start)/1000.
        else:lap,elapsed=frame.lap_no,frame.cur_lap_time
        if previous and (lap!=old_lap or car!=old_car or elapsed<old_elapsed):
            self.overlay_times={}
            self.improved_minis.clear()
            self.entry=self.last_mini=None
            if lap!=old_lap+1 or not wrap:continuous=False
        if not continuous:
            self.entry=None
        elif lap==old_lap and station>old_s and elapsed>=old_elapsed:
            for index in range(bisect_right(self.gates,old_s),bisect_right(self.gates,station)):
                crossing=old_elapsed+(elapsed-old_elapsed)*(self.gates[index]-old_s)/(station-old_s)
                if self.entry and self.entry[0]==index-1:
                    self._overlay_split(index,round(1000*(crossing-self.entry[1])))
                self.entry=index,crossing
        new_lap=self.lap!=lap or getattr(self,'car',None)!=car
        incident=collision or not on_course or (previous is not None and not continuous and not new_lap)
        if not racing and not self.free_started_at_gate:incident=True
        if new_lap and not incident and elapsed<=.5 and station<=min(25.,self.gates[1]):
            self.entry=(0,0.)
        was_complete=len(self.completed)
        self.sample(lap,elapsed,station,tick,car,incident,
                    position=(frame.pos_x,frame.pos_z) if on_course and (new_lap or self.valid) else None,
                    loads=(frame.az/9.80665,frame.ax/9.80665),speed=frame.speed_kmh,line_error=offset,
                    reason='Collision detected' if collision else None)
        if len(self.completed)>was_complete:
            record=self.completed[-1]
            if self.count in record[2]:
                self._overlay_split(self.count,record[2][self.count][0])
            self.previous_lap_splits={key:ms for key,(ms,_) in record[2].items()}
            self.completed[:]=[r for r in self.completed if r[2]]
            if len(self.completed)>50:
                del self.completed[max(range(len(self.completed)),key=lambda i:self.completed[i][1])]
        self.last_sample=(tick,station,car,lap,elapsed,on_course)

def latest_session(directory, key, exclude=None, before=None):
    for path in sorted(directory.glob('*/session.json'), reverse=True):
        try:
            if path.parent == exclude:
                continue
            if before is not None and path.parent.name >= before.name:
                continue
            session = json.loads(path.read_text(encoding='utf8'))
            if session.get('ended_utc') and session.get('track_map_key') == key:
                return path.parent
        except (OSError, ValueError):
            continue
    return None
