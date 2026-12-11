"""Shift at observed upshift points from one matching-car reference lap."""
from __future__ import annotations
from dataclasses import dataclass
from functools import lru_cache
from pathlib import Path
import csv,json,math
from statistics import median

@dataclass
class ShiftDecision:
    up:bool=False
    down:bool=False
    reason:str='hold'
    event:str=''
    limiter_road_rpm:float=0.


def reference_shift_ranges(file):
    file=Path(file).resolve();meta=file.with_suffix('.json')
    def stamp(path):
        stat=path.stat();return stat.st_size,stat.st_mtime_ns
    return _reference_shift_ranges(str(file),stamp(file),stamp(meta))


@lru_cache(maxsize=8)
def _reference_shift_ranges(file,csv_stamp,meta_stamp):
    file=Path(file);meta=json.loads(file.with_suffix('.json').read_text(encoding='utf-8-sig'))
    if (not meta.get('valid') or not meta.get('complete') or meta.get('reasons')
            or str(meta.get('source','')).upper() in ('APEX_AI','AI','AI_SELF','NEURAL')):
        raise ValueError('Gear speed ranges require one complete, valid reference lap.')
    car=tuple(meta.get(k) for k in ('car_ordinal','car_pi','drivetrain'))
    if not car[0] or not car[1] or car[2] not in (0,1,2):raise ValueError('Reference vehicle identity is missing.')
    # Preserve neutral samples between stable gears: manual/clutch shifts may
    # report gear 0 or 11 for several frames. Never bridge missing/corrupt data.
    segments=[];segment=[];previous=None
    def clock(row):
        for name,scale in (('timestamp_ms',.001),('game_timestamp_ms',.001),('lap_t',1.),('cur_lap_time',1.)):
            try:
                value=float(row[name])*scale
                if math.isfinite(value):return value
            except (KeyError,TypeError,ValueError):pass
        return None
    with file.open(encoding='utf-8-sig',newline='') as stream:
        for row in csv.DictReader(stream):
            identity=tuple(float(row.get(k) or expected) for k,expected in zip(('car_ordinal','car_pi','drivetrain'),car))
            if identity!=car:raise ValueError('Reference contains a vehicle change.')
            try:
                raw=float(row['gear']);gear=int(raw)
                speed=float(row['speed_mps'])*3.6 if row.get('speed_mps') else float(row['speed_kmh'])
                valid=raw==gear and 0<=gear<=11 and math.isfinite(speed) and 0.<=speed<=720.
            except (KeyError,ValueError,TypeError,OverflowError):valid=False;gear=None;speed=0.
            token=gear if valid else None
            if token!=previous and segment:
                segments.append((previous,segment));segment=[]
            segment.append((speed,clock(row)));previous=token
    if segment:segments.append((previous,segment))
    observed={};points={}
    for gear,rows in segments:
        if gear is not None and 1<=gear<=10 and len(rows)>=2:
            observed.setdefault(gear,[]).extend(speed for speed,_ in rows)
    if not observed:raise ValueError('Reference contains no sustained forward-gear telemetry.')
    for index,(gear,rows) in enumerate(segments):
        if gear not in observed or len(rows)<2:continue
        j=index+1
        while j<len(segments) and segments[j][0] in (0,11):j+=1
        if j>=len(segments):continue
        next_gear,next_rows=segments[j]
        if next_gear!=gear+1 or next_gear not in observed or len(next_rows)<2:continue
        # A clocked transition must be consecutive. Unknown-clock recordings
        # can prove direct transitions but cannot safely bridge a neutral gap.
        samples=[rows[-1],*(sample for _,part in segments[index+1:j] for sample in part),next_rows[0]]
        stamps=[tick for _,tick in samples]
        if all(tick is not None for tick in stamps):
            if any(not 0.<b-a<=.100 for a,b in zip(stamps,stamps[1:])) or stamps[-1]-stamps[0]>.500:continue
        elif j!=index+1:continue
        points.setdefault(gear,[]).append(rows[-1][0])
    ranges={}
    for gear,speeds in sorted(observed.items()):
        up=math.ceil(median(points[gear])) if gear in points else None
        ranges[str(gear)]=dict(min_kmh=math.floor(min(speeds)),max_kmh=up if up is not None else math.ceil(max(speeds)),
                               frames=len(speeds),upshift_kmh=up,upshift_samples=points.get(gear,[]))
    # Keep an overlap at a measured upshift, even if acceleration during the
    # neutral interval made the next gear's first road-speed sample higher.
    for gear in sorted(observed):
        previous=ranges.get(str(gear-1));band=ranges[str(gear)]
        if previous and previous['upshift_kmh'] is not None:
            band['min_kmh']=min(band['min_kmh'],previous['upshift_kmh'])
    vehicle=f'car_{int(car[0])}_pi_{int(car[1])}_dt_{int(car[2])}'
    return dict(reference_file=str(file),reference_id=meta.get('id',file.stem),vehicle=vehicle,
                signature=('reference_upshift_points_v2',str(file),csv_stamp,meta_stamp),
                basis='reference_upshift_points',ranges=ranges)



class LearnedShiftStrategy:
    """Reference-only speed bands; live telemetry confirms button delivery only."""
    def __init__(self):
        self.pending=None;self.pending_since=0.
        self.engagement_s=.10
        self.lower_gear_rpm=None;self.shift_lead_rpm=0.
        self._engine=None  # Compatibility with the existing timing readout.
        self._source=None
        self.range_min_kmh=None;self.range_max_kmh=None

    def reset(self):
        self.pending=None;self.pending_since=0.
        self.lower_gear_rpm=None;self.shift_lead_rpm=0.
        self.range_min_kmh=None;self.range_max_kmh=None
        self._source=None

    def step(self,now,frame,profile,throttle,brake,curvature,yaw_error=0.,planned_speed=None,*,learn=True):
        self.lower_gear_rpm=None;self.shift_lead_rpm=0.
        self.range_min_kmh=None;self.range_max_kmh=None
        table=profile.get('values',{}).get('reference_shift_ranges') or {}
        if table.get('vehicle')!=profile.get('key') or not table.get('ranges'):
            self.pending=None
            return ShiftDecision(reason='no matching-car reference gear speed ranges')
        source=table['signature']
        if source!=self._source:self.pending=None;self._source=source
        gear=int(frame.gear);speed=float(frame.speed_mps)*3.6
        band=table['ranges'].get(str(gear))
        if band:self.range_min_kmh=band['min_kmh'];self.range_max_kmh=band['max_kmh']
        if not math.isfinite(speed) or speed<0. or not 1<=gear<=10:
            self.pending=None
            return ShiftDecision(reason='neutral/invalid gear or road speed')
        # Keep the existing reliable A/X pulse and telemetry confirmation. No
        # live RPM, ratios, power, limiter, slip or engagement learning occurs.
        if self.pending:
            direction,previous=self.pending
            expected=previous+(1 if direction=='up' else -1)
            if gear==expected:
                self.pending=None
                return ShiftDecision(reason='reference shift confirmed; button released')
            if gear!=previous:
                self.pending=None
                return ShiftDecision(reason='unexpected gear change; button released')
            elapsed=now-self.pending_since
            if 0.<=elapsed<.100:
                return ShiftDecision(up=direction=='up',down=direction=='down',reason='sending '+direction+'shift button pulse')
            if .100<=elapsed<.48:return ShiftDecision(reason='awaiting gear confirmation')
            self.pending=None
            return ShiftDecision(reason='shift not confirmed; request cleared',event=f'unconfirmed {direction} from {previous}')
        if band is None:
            # A flying reference may never use first gear. Enter an observed
            # adjacent gear only once its recorded range supports this speed;
            # do not invent a range or learn one from the launch.
            higher=table['ranges'].get(str(gear+1))
            lower=table['ranges'].get(str(gear-1))
            if higher and speed>=higher['min_kmh']-1e-6:
                return self._issue('up',gear,now,'enter adjacent reference gear speed range')
            if lower and speed<=lower['max_kmh']+1e-6:
                return self._issue('down',gear,now,'enter adjacent reference gear speed range')
            return ShiftDecision(reason='current gear absent from reference lap')
        if speed>band['max_kmh']+1e-6:
            if str(gear+1) in table['ranges']:
                if table.get('basis')=='reference_upshift_points' and band.get('upshift_kmh') is None:
                    return ShiftDecision(reason='no observed reference upshift point for current gear')
                return self._issue('up',gear,now,f"above reference gear {gear} upshift point ({band['max_kmh']} km/h)")
            return ShiftDecision(reason='hold highest reference gear')
        if speed<band['min_kmh']-1e-6:
            if str(gear-1) in table['ranges']:
                return self._issue('down',gear,now,f"below reference gear {gear} range ({band['min_kmh']} km/h)")
            return ShiftDecision(reason='hold lowest reference gear')
        return ShiftDecision(reason=f"within reference gear {gear} range ({band['min_kmh']}–{band['max_kmh']} km/h)")

    def _issue(self,direction,gear,now,reason):
        self.pending=(direction,gear);self.pending_since=now
        return ShiftDecision(up=direction=='up',down=direction=='down',reason=reason,
                             event=f'{direction} from {gear}: {reason}')
