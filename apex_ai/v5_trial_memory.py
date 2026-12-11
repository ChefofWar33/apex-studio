"""Measured mini, sector and lap winners with their actual speed combinations."""
from copy import deepcopy
from pathlib import Path
from bisect import bisect_right
import csv
import math
import numpy as np
from .v5_sector_layout import sector_ends


def milliseconds(value):
    value=(value[0] if value else None) if isinstance(value,(tuple,list)) else value
    return value if type(value) is int and value>0 else None


def empty_records(baseline_id=''):
    return dict(baseline_id=baseline_id,minis={},sectors={},lap=None)


def read_target_curves(file,gates,generation,baseline_id):
    """Preserve the effective target curve so records survive lap-file expiry."""
    samples=[];counts=[0]*(len(gates)-1);previous_s=None
    with Path(file).open(encoding='utf-8-sig',newline='') as stream:
        for row in csv.DictReader(stream):
            try:
                s=float(row['reference_progress_m']);v=float(row['target_kmh'])/3.6
                if (row.get('command_state')!='APEX5' or not math.isfinite(s) or not math.isfinite(v)
                        or not 0.<=s<=gates[-1] or not 0.<=v<=200.
                        or int(float(row.get('speed_baseline_generation') or 0))!=generation
                        or (row.get('speed_baseline_record_id') or '')!=baseline_id):continue
            except (KeyError,TypeError,ValueError):continue
            if previous_s is not None and previous_s>gates[-1]-10. and s<10.:continue
            previous_s=s
            samples.append((s,v));counts[min(len(counts)-1,max(0,bisect_right(gates,s)-1))]+=1
    if not samples:return {}
    samples.sort();axis,values=map(np.asarray,zip(*samples));result={}
    for i,(lo,hi) in enumerate(zip(gates,gates[1:])):
        if counts[i]<2:continue
        station=np.r_[lo,np.arange(lo+2.5,hi,2.5),hi]
        result[i+1]=dict(stations=station.tolist(),target_mps=np.interp(station,axis,values).tolist())
    return result


def read_record_configuration(file,gates):
    observed={};identity=None;previous_s=None
    with Path(file).open(encoding='utf-8-sig',newline='') as stream:
        for row in csv.DictReader(stream):
            s=float(row['reference_progress_m'])
            if previous_s is not None and previous_s>gates[-1]-10. and s<10.:continue
            previous_s=s
            source=(int(float(row.get('speed_baseline_generation') or 0)),row.get('speed_baseline_record_id') or '')
            if identity is None:identity=source
            if source!=identity or row.get('command_state')!='APEX5':raise ValueError('Mixed record configuration')
            value=float(row['mini_sector_speed_percent'])
            if not math.isfinite(s) or not math.isfinite(value) or not -20.<=value<=40.:raise ValueError('Invalid record configuration')
            mini=min(len(gates)-1,max(1,bisect_right(gates,s)))
            observed.setdefault(mini,set()).add(round(value*10))
    return observed,identity


class TrialMemory:
    def __init__(self,gates,saved=None):
        self.gates=tuple(gates);ends=sector_ends(len(gates)-1)
        self.groups=[list(range(start+1,end+1)) for start,end in zip([0,*ends[:-1]],ends)]
        self.all_time=empty_records();self.current=empty_records()
        if saved:
            if saved.get('version')!=1 or saved.get('gates')!=list(gates):raise ValueError('Trial memory layout mismatch')
            self.all_time=deepcopy(saved['all_time']);self.current=deepcopy(saved['current'])

    def switch_baseline(self,baseline_id,restored=None):
        self.current=deepcopy(restored) if restored and restored.get('baseline_id')==baseline_id else empty_records(baseline_id)

    def needs_pass(self,splits,observed,eligible,clean_lap,lap_ms,baseline_id):
        slots=[self.all_time]+([self.current] if self.current['baseline_id']==baseline_id else [])
        for slot in slots:
            if clean_lap and (slot['lap'] is None or lap_ms<slot['lap']['ms']):return True
            for mini in eligible:
                ms=milliseconds(splits.get(mini))
                if ms and len(observed.get(mini,set()))==1 and ms<slot['minis'].get(str(mini),{}).get('ms',math.inf):return True
            for sector,members in enumerate(self.groups,1):
                if not set(members)<=set(eligible) or any(milliseconds(splits.get(i)) is None or len(observed.get(i,set()))!=1 for i in members):continue
                ms=milliseconds(splits.get('S'+str(sector))) or sum(milliseconds(splits[i]) for i in members)
                if ms<slot['sectors'].get(str(sector),{}).get('ms',math.inf):return True
        return False

    def record(self,splits,observed,eligible,*,clean_lap,lap_ms,lap,record_id,generation,baseline_id,curves):
        n=len(self.gates)-1;eligible=set(eligible)
        valid={i for i in eligible if milliseconds(splits.get(i)) and len(observed.get(i,set()))==1 and i in curves}
        vector=[next(iter(observed[i]))/10. if len(observed.get(i,set()))==1 else None for i in range(1,n+1)]
        origin=dict(record_id=record_id,lap=lap,baseline_id=baseline_id,generation=generation,configuration=vector)
        def combo(members):return [dict(mini=i,percent=vector[i-1]) for i in members]
        def curve(members):
            return dict(stations=[s for i in members for s in curves[i]['stations']],target_mps=[v for i in members for v in curves[i]['target_mps']])
        mini_rows={str(i):dict(origin,ms=milliseconds(splits[i]),percent=vector[i-1],speed_curve=curves[i]) for i in valid}
        sector_rows={}
        for sector,members in enumerate(self.groups,1):
            if not set(members)<=valid:continue
            ms=milliseconds(splits.get('S'+str(sector))) or sum(milliseconds(splits[i]) for i in members)
            sector_rows[str(sector)]=dict(origin,ms=ms,mini_combo=combo(members),speed_curve=curve(members))
        lap_row=None
        if clean_lap and len(valid)==n:
            # These sector combinations all came from THIS completed lap,
            # never from the independent best sector rows in memory.
            lap_row=dict(origin,ms=lap_ms,mini_times=[milliseconds(splits[i]) for i in range(1,n+1)],
                         sectors=[dict(sector=int(k),ms=row['ms'],mini_combo=deepcopy(row['mini_combo'])) for k,row in sector_rows.items()],
                         speed_curve=curve(range(1,n+1)))
        changed=[]
        slots=[('all_time',self.all_time)]+([('current',self.current)] if baseline_id==self.current['baseline_id'] else [])
        for name,slot in slots:
            for kind,rows in (('minis',mini_rows),('sectors',sector_rows)):
                for key,row in rows.items():
                    if row['ms']<slot[kind].get(key,{}).get('ms',math.inf):slot[kind][key]=deepcopy(row);changed.append((name,kind,key))
            if lap_row and (slot['lap'] is None or lap_ms<slot['lap']['ms']):slot['lap']=deepcopy(lap_row);changed.append((name,'lap','lap'))
        return changed

    def sector_winners(self,baseline_id):
        return self.current['sectors'] if self.current['baseline_id']==baseline_id else {}

    def snapshot(self,persist=False):
        if persist:return dict(version=1,gates=list(self.gates),all_time=deepcopy(self.all_time),current=deepcopy(self.current))
        def summary(slot):
            def row(value):return {k:deepcopy(v) for k,v in value.items() if k not in ('speed_curve','configuration','mini_times')}
            return dict(baseline_id=slot['baseline_id'],minis={k:row(v) for k,v in slot['minis'].items()},
                        sectors={k:row(v) for k,v in slot['sectors'].items()},lap=row(slot['lap']) if slot['lap'] else None)
        return dict(all_time=summary(self.all_time),current=summary(self.current))
