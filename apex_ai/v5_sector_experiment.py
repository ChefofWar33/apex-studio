"""Evaluate an on-track logic trial against its interleaved control laps."""
import argparse
import csv
import json
from bisect import bisect_right
from collections import defaultdict
from pathlib import Path
from statistics import median

import numpy as np

METRICS = ('split_s','line_m','entry_kmh','exit_kmh','accel_g','decel_g','lateral_g')


def median_metrics(rows):
    return {metric:median(row[metric] for row in rows) for metric in METRICS}


def sector_samples(run, first, last):
    context = json.loads((run/'reference_context.json').read_text())
    gates = context['sector_gates_m']
    samples = defaultdict(list)
    with (run/'drive.csv').open(newline='') as stream:
        for row in csv.DictReader(stream):
            if not row.get('progress_m') or not row.get('lap_no'):
                continue
            lap = int(row['lap_no'])
            if not first <= lap <= last:
                continue
            p = float(row['progress_m'])
            mini = min(len(gates)-1, max(1, bisect_right(gates,p)))
            samples[lap,mini].append((p,float(row['lap_t']),float(row['speed_kmh']),
                abs(float(row['lateral_error_m'])),float(row['measured_longitudinal_g']),
                abs(float(row['measured_lateral_g'])),
                bool(row['track_event_type']),
                any(float(row.get('logic_'+k) or 0.) for k in ('rotation','pickup','release','shift_lead'))))
    result = []
    for (lap,mini), points in sorted(samples.items()):
        lo,hi = gates[mini-1:mini+1]
        # A wrapped finish sample may be assigned to mini 1 of the outgoing lap.
        points = [r for i,r in enumerate(points) if i==0 or r[0]>=points[i-1][0]-.05]
        if len(points)<3:
            continue
        a,b = points[0],points[-1]
        if a[0]-lo>3 or hi-b[0]>3:
            continue
        dt = np.diff([r[1] for r in points])
        if dt.min()<=0 or dt.max()>.20:
            continue
        pos,t,speed,err,long_g,lat_g = np.array([r[:6] for r in points]).T
        def avg(x):
            return float(np.average((x[:-1]+x[1:])*.5,weights=dt))
        result.append(dict(lap=lap,mini=mini,
            split_s=t[-1]-t[0]+(a[0]-lo)/max(5.,speed[0]/3.6)+(hi-b[0])/max(5.,speed[-1]/3.6),
            line_m=avg(err),entry_kmh=speed[0],exit_kmh=speed[-1],
            accel_g=avg(np.maximum(long_g,0.)),decel_g=avg(np.maximum(-long_g,0.)),
            lateral_g=avg(lat_g),events=sum(r[6] for r in points),trial_override=any(r[7] for r in points)))
    return result


def evaluate(run, first, last, validation):
    rows = sector_samples(run,first,last)
    control_laps={r['lap'] for r in rows if r['lap']<validation}
    control_laps-={r['lap'] for r in rows if r['trial_override']}
    output=[]
    for mini in sorted({r['mini'] for r in rows}):
        sector=[r for r in rows if r['mini']==mini]
        controls=[r for r in sector if r['lap'] in control_laps]
        live=[r for r in sector if r['lap']>=validation]
        if not controls or not live:
            continue
        control=median_metrics(controls)
        mixed=median_metrics(live)
        output.append(dict(mini=mini,control_samples=len(controls),validation_samples=len(live),
            **{'control_'+k:round(v,4) for k,v in control.items()},
            **{'delta_'+k:round(mixed[k]-control[k],4) for k in METRICS},
            events=sum(r['events'] for r in live)))
    if output:
        with (run/'mini_sector_comparison.csv').open('w',newline='') as f:
            writer=csv.DictWriter(f,fieldnames=list(dict.fromkeys(key for row in output for key in row)))
            writer.writeheader()
            writer.writerows(output)
    return output


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run',type=Path)
    parser.add_argument('first',type=int)
    parser.add_argument('last',type=int)
    parser.add_argument('validation',type=int)
    args=parser.parse_args()
    report=evaluate(args.run,args.first,args.last,args.validation)
    print('Mini-sectors evaluated:',len(report))
