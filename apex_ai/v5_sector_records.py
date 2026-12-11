"""Persistent, resettable per-car/track timing records, independent of lap files."""
from copy import deepcopy
import hashlib
import json
import re
import time
import uuid

from .paths import DATA
from .v5_online_limits import writer_lock
from .v5_vehicle import atomic_json,utc_now,vehicle_key

ROOT=DATA/'sector_records'


def car_key(car):
    if isinstance(car,str):
        if re.fullmatch(r'car_\d+_pi_\d+_dt_[012]',car):return car
        return None
    if car and len(car)>=3 and car[0] and car[1] and car[2] in (0,1,2):return vehicle_key(*car[:3])


def layout_key(track,gates):
    return hashlib.sha256(json.dumps([track,[round(float(g),3) for g in gates]]).encode()).hexdigest()[:24]


def _read(folder):
    try:return json.loads((folder/'records.json').read_bytes())
    except (OSError,ValueError):return dict(schema=1,epoch=uuid.uuid4().hex,tracks={})


def reset_records(car):
    key=car_key(car)
    if not key:return
    folder=ROOT/key
    with writer_lock(folder):
        atomic_json(folder/'records.json',dict(schema=1,vehicle=key,epoch=uuid.uuid4().hex,
                                              reset_utc=utc_now(),tracks={}))


def read_records(car,track,gates):
    key=car_key(car)
    if not key:return {}
    rows=_read(ROOT/key).get('tracks',{}).get(layout_key(track,gates),{}).get('splits',{})
    return {(int(k) if k.isdigit() else k):r['ms'] for k,r in rows.items() if r.get('verified_clean_lap')}


class SectorRecords:
    def __init__(self,car,track,gates,session=None):
        self.key=car_key(car)
        self.folder=ROOT/self.key
        self.layout=layout_key(track,gates)
        self.track=track
        self.gates=list(map(float,gates))
        self.session=session
        self.pending={}
        self.last_flush=0.
        with writer_lock(self.folder):
            doc=_read(self.folder)
            doc['vehicle']=self.key
            self.epoch=doc['epoch']
            if not (self.folder/'records.json').exists():atomic_json(self.folder/'records.json',doc)
            self.rows={k:deepcopy(r) for k,r in doc.get('tracks',{}).get(self.layout,{}).get('splits',{}).items()
                       if r.get('verified_clean_lap')}

    def _stage(self,key,ms,lap,*,verified=False):
        if not verified:return
        key=str(key)
        if ms<=0 or ms>=self.rows.get(key,{}).get('ms',float('inf')):return
        row=dict(ms=int(ms),achieved_utc=utc_now(),session=self.session,lap=lap,verified_clean_lap=True)
        self.rows[key]=row
        self.pending[key]=row

    def record_lap(self,lap,car,splits,*,valid=True):
        """Publish records only after the entire lap is confirmed clean."""
        if not valid or car_key(car)!=self.key:return
        required=set(range(1,len(self.gates)))|{'S1','S2','S3'}
        if not required.issubset(splits) or any(splits[k][0]<=0 for k in required):return
        current=_read(self.folder)
        if current['epoch']!=self.epoch:
            self.epoch=current['epoch'];self.pending.clear()
            self.rows=deepcopy(current.get('tracks',{}).get(self.layout,{}).get('splits',{}))
            return
        for key in required:self._stage(key,splits[key][0],lap,verified=True)
        self.flush(force=True)

    def flush(self,*,force=False):
        if not self.pending or not force and time.monotonic()-self.last_flush<1.:return
        with writer_lock(self.folder):
            doc=_read(self.folder)
            if doc['epoch']!=self.epoch:
                self.pending.clear() # A reset must never be undone by an older live session.
                self.rows={}
                self.epoch=doc['epoch']
                return
            track=doc.setdefault('tracks',{}).setdefault(self.layout,dict(track=self.track,gates=self.gates,splits={}))
            for key,row in self.pending.items():
                old=track['splits'].get(key,{})
                if not old.get('verified_clean_lap') or row['ms']<old['ms']:track['splits'][key]=row
            atomic_json(self.folder/'records.json',doc)
            self.pending.clear()
            self.last_flush=time.monotonic()
