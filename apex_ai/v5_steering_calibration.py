"""Calibrate the gamepad command against Forza's reported steering input."""
from __future__ import annotations

import csv
import hashlib
import json
import math
from pathlib import Path
from datetime import datetime, timezone

from .paths import DATA
from .v5_track_awareness import atomic_json

DIRECTORY = DATA / 'steering_calibration'
ACTIVE = DIRECTORY / 'active.json'
CANDIDATE = DIRECTORY / 'candidate.json'


def forward(command, side):
    magnitude = max(0., min(1., (abs(command)-side['inner'])/(side['outer']-side['inner'])))
    return math.copysign(magnitude**side['exponent'], command)


def command_for(desired, calibration):
    if not math.isfinite(desired):
        raise ValueError('Steering request must be finite')
    desired = max(-1., min(1., desired))
    if desired == 0. or abs(desired) == 1. or calibration is None:
        return desired
    side = calibration['left' if desired < 0. else 'right']
    command = side['inner']+(side['outer']-side['inner'])*abs(desired)**(1./side['exponent'])
    return math.copysign(min(1., command), desired)


def validate_calibration(data):
    if not isinstance(data,dict) or data.get('schema') != 1 or data.get('accepted') is not True:
        raise ValueError('Steering calibration has not passed validation')
    if not isinstance(data.get('id'),str) or not data['id']:
        raise ValueError('Steering calibration identifier is missing')
    for name in ('left', 'right'):
        side = data[name]
        if any(type(side[k]) not in (int,float) for k in ('inner','outer','exponent')):
            raise ValueError('Invalid steering calibration curve')
        low, high, exponent = (float(side[k]) for k in ('inner','outer','exponent'))
        if not all(map(math.isfinite,(low,high,exponent))) or not (
                0. <= low <= .5 and .8 <= high <= 1. and high-low >= .3 and .3 <= exponent <= 3.):
            raise ValueError('Invalid steering calibration curve')
    if not 0. <= data['delay_ms'] <= 100.:
        raise ValueError('Invalid steering telemetry delay')
    return data


def load_active(path=None):
    try:
        return validate_calibration(json.loads(Path(path or ACTIVE).read_text(encoding='utf8')))
    except (OSError, ValueError, KeyError, TypeError):
        return None


def activate(calibration, path=None):
    validate_calibration(calibration)
    atomic_json(path or ACTIVE, calibration)


def _read_samples(path):
    """Retain packet timestamps so pauses and missing telemetry cannot pair unrelated inputs."""
    rows=[]
    with Path(path).open(encoding='utf-8-sig',newline='') as stream:
        for row in csv.DictReader(stream):
            try:
                sample=(float(row['packet_received_ns'])/1e9, float(row['steer']),
                        float(row['observed_game_steer']),float(row.get('speed_kmh') or 0))
            except (ValueError,TypeError,KeyError):
                continue
            if all(map(math.isfinite,sample)) and abs(sample[1])<=1.001 and abs(sample[2])<=1.001:
                rows.append(sample)
    if len(rows)<200:
        raise ValueError(f'{Path(path).name} needs at least 200 command/telemetry samples.')
    return rows


def recent_logs():
    paths=[]
    for folder in sorted((DATA/'sessions').glob('*'),reverse=True):
        if not (folder/'drive.csv').is_file() or not (folder/'session.json').is_file():
            continue
        try:
            meta=json.loads((folder/'session.json').read_text(encoding='utf8'))
            if meta.get('ended_utc'):
                paths.append(folder/'drive.csv')
                if len(paths)==2:break
        except (OSError,ValueError):
            continue
    if len(paths)<2:
        raise ValueError('Record two AI driving sessions or run the parked measurement.')
    return list(reversed(paths))


def fit_logs(paths, destination=None):
    """Fit on earlier recordings and validate on a separate recording or sweep pass."""
    import numpy as np
    from scipy.optimize import least_squares

    paths=[Path(p) for p in paths]
    if not paths:
        raise ValueError('Choose a command/telemetry recording.')
    arrays=[np.asarray(_read_samples(p)) for p in paths]
    if len(arrays)>1:
        training=arrays[:-1]
        validation=[arrays[-1]]
        split='Last recording held out'
    else:
        # The parked sweep repeats the full input range in both portions.
        cut=int(.65*len(arrays[0]))
        training=[arrays[0][:cut]]
        validation=[arrays[0][cut:]]
        split='Final 35% held out'

    def aligned(datasets, delay):
        pairs=[]
        for data in datasets:
            times=data[:,0]
            if np.any(np.diff(times)<=0):
                raise ValueError('Packet timestamps must increase within each recording.')
            index=np.arange(len(times))-delay
            keep=(index>=0)&(times-times[np.maximum(0,index)]<=.13)
            pairs.append(np.column_stack((data[np.maximum(0,index[keep]),1],data[keep,2])))
        return np.concatenate(pairs)

    def predict(x, params):
        low,high,exponent=params
        return np.sign(x)*np.clip((abs(x)-low)/(high-low),0,1)**exponent

    def fit_side(x,y,negative):
        mask=(x<-.02 if negative else x>.02)
        xx,yy=x[mask],y[mask]
        if len(xx)<100 or np.quantile(abs(xx),.95)<.85:
            raise ValueError('Need more left and right steering samples, including near full input.')
        bins=set(np.minimum(9,(abs(xx)*10).astype(int)))
        if len(bins)<7:
            raise ValueError('Need broader steering coverage between neutral and full input.')
        fitted=least_squares(lambda p:predict(xx,p)-yy,[.25,.99,1.4],
            bounds=([0.,.8,.3],[.5,1.,3.]),loss='soft_l1',f_scale=.025)
        return fitted.x

    best=None
    for delay in range(7):
        pairs=aligned(training,delay)
        x,y=pairs.T
        sides=[fit_side(x,y,True),fit_side(x,y,False)]
        prediction=np.where(x<0,predict(x,sides[0]),predict(x,sides[1]))
        score=float(np.mean(np.minimum(abs(prediction-y),.15)**2))
        if best is None or score<best[0]:
            best=(score,delay,sides)
    _,delay,sides=best
    intervals=np.concatenate([np.diff(a[:,0]) for a in training])
    delay_ms=float(np.median(intervals[intervals<.1]))*1000*delay
    x,y=aligned(validation,delay).T
    prediction=np.where(x<0,predict(x,sides[0]),predict(x,sides[1]))
    metrics={}
    accepted=delay_ms<=100.
    for name,mask in [('all',np.ones(len(x),dtype=bool)),('left',x<-.02),('right',x>.02)]:
        if mask.sum()<60:
            raise ValueError('Held-out recording needs more samples in both directions.')
        rmse=float(np.mean((prediction[mask]-y[mask])**2)**.5)
        original=float(np.mean((x[mask]-y[mask])**2)**.5)
        p95=float(np.percentile(abs(prediction[mask]-y[mask]),95))
        coverage=set(np.minimum(9,(abs(x[mask])*10).astype(int)))
        metrics[name]=dict(samples=int(mask.sum()),rmse=rmse,uncalibrated_rmse=original,p95_error=p95)
        accepted &= rmse<=.025 and p95<=.05 and len(coverage)>=6 and rmse<=max(.012,original*1.05)
    report=dict(schema=1,accepted=bool(accepted),created_utc=datetime.now(timezone.utc).isoformat(timespec='seconds'),
                delay_ms=delay_ms,delay_frames=delay,split=split,training_samples=sum(len(a) for a in training),
                validation=metrics,source_files=[str(p.resolve()) for p in paths])
    observed_speeds=np.concatenate([a[:,3] for a in validation])
    report['validation_speed_kmh']=[float(observed_speeds.min()),float(observed_speeds.max())]
    for name,params in zip(('left','right'),sides):
        report[name]=dict(zip(('inner','outer','exponent'),map(float,params)))
    report['id']=hashlib.sha256(json.dumps(report,sort_keys=True).encode()).hexdigest()[:16]
    atomic_json(destination or CANDIDATE,report)
    return report
