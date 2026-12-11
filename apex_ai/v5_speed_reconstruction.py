"""Geometry-based live planning and offline validation from one Anna lap.

Fitting uses speed/curvature and observed longitudinal motion. Inference accepts
only geometry and car-level curves: there is no station-specific Anna speed cap,
pedal schedule, racing-line adjustment or per-point calibration in its inputs.
"""
from dataclasses import asdict,dataclass
from pathlib import Path
from functools import lru_cache
import csv,hashlib,json,math
import numpy as np
from scipy.optimize import nnls
from .v5_control_types import G
from .v5_track import ReferencePath
from .v5_sectors import reference_gates

VERSION=1
GRID_M=2.5
WINDOW_S=.100
FOLDS=5
BLOCK_M=200.


@dataclass(frozen=True)
class ObservedModel:
    speed_cap: float
    lateral: tuple   # low speed, high speed, G at low speed, G at high speed
    acceleration: tuple
    braking: tuple
    counts: dict

    def lateral_g(self,speed):
        low,high,g0,g1=self.lateral
        fraction=np.clip((np.asarray(speed)**2-low**2)/max(1e-9,high**2-low**2),0.,1.)
        return np.maximum(.05,g0+(g1-g0)*fraction)

    def axis_g(self,speed,braking):
        points=self.braking if braking else self.acceleration
        return np.interp(speed,[p[0] for p in points],[p[1] for p in points])


def _number(row,*names,default=math.nan):
    for name in names:
        try:
            value=float(row[name])
            if math.isfinite(value):return value
        except (KeyError,TypeError,ValueError):pass
    return default


def load_reference(file):
    file=Path(file).resolve()
    meta=json.loads(file.with_suffix('.json').read_text(encoding='utf-8-sig'))
    if (not meta.get('valid') or not meta.get('complete') or meta.get('reasons')
            or str(meta.get('source','')).upper() in ('APEX_AI','AI','AI_SELF','NEURAL')):
        raise ValueError('Choose one complete, valid Anna reference lap without incidents.')
    car=tuple(meta.get(k) for k in ('car_ordinal','car_pi','drivetrain'))
    if not car[0] or not car[1] or car[2] not in (0,1,2):raise ValueError('Reference vehicle identity is missing.')
    route=ReferencePath(file)  # Original geometry only; never apply saved line offsets.
    records=[]
    with file.open(encoding='utf-8-sig',newline='') as stream:
        for row in csv.DictReader(stream):
            identity=tuple(_number(row,k,default=expected) for k,expected in zip(('car_ordinal','car_pi','drivetrain'),car))
            if identity!=car:raise ValueError('Reference contains a vehicle change.')
            old='pos_x' not in row
            record=(_number(row,'lap_t','cur_lap_time'),_number(row,'speed_mps',default=_number(row,'speed_kmh')/3.6),
                _number(row,'x','pos_x'),_number(row,'y','pos_y',default=0.),_number(row,'z','pos_z'),
                _number(row,'throttle_input',default=_number(row,'throttle') if old else _number(row,'accel')/255.),
                _number(row,'brake_input',default=_number(row,'brake') if old else _number(row,'brake')/255.))
            if not all(math.isfinite(v) for v in record[:5]):raise ValueError('Reference contains missing time, speed or position.')
            records.append(record)
    data=np.asarray(records,dtype=float)
    if len(data)<90 or np.any(np.diff(data[:,0])<=0.) or np.max(np.diff(data[:,0]))>.5:
        raise ValueError('Reference needs continuous, increasing lap times and at least 90 frames.')
    if np.any(data[:,1]<0.) or np.any(data[:,1]>200.):raise ValueError('Invalid reference speeds.')
    station=[];previous=None
    for _,_,x,y,z,*_ in data:
        fix=route.locate(x,y,z,previous);s=fix.s
        if route.closed and previous is not None and previous>route.length*.9 and s<route.length*.1:s=route.length
        s=min(route.length,max(previous or 0.,s));station.append(s);previous=s
    station=np.asarray(station)
    t=data[:,0]-data[0,0];v=data[:,1]
    before=np.maximum(t[0],t-WINDOW_S*.5);after=np.minimum(t[-1],t+WINDOW_S*.5)
    rate=(np.interp(after,t,v)-np.interp(before,t,v))/np.maximum(.001,after-before)
    curvature=np.interp(station,route.s[:-1],route.source_curvature[:-1])
    return dict(file=file,meta=meta,car=car,route=route,time=t,speed=v,station=station,
        curvature=curvature,required_g=v*v*np.abs(curvature)/G,rate_g=rate/G,
        throttle=data[:,5],brake=data[:,6],window_ok=after-before>=WINDOW_S*.8)


def _peaks(speed,observed,mask,step_kmh):
    groups={}
    for v,g in zip(speed[mask],observed[mask]):
        bucket=step_kmh*int(v*3.6/step_kmh+.5)
        old=groups.get(bucket)
        if old is None or g>old[1]:groups[bucket]=(float(v),float(g))
    return tuple(groups[k] for k in sorted(groups))


def fit_model(data,training):
    """No station-specific state survives fitting; held-out labels are excluded."""
    v=data['speed'];g=data['required_g'];rate=data['rate_g']
    training=np.asarray(training,dtype=bool)&np.isfinite(rate)&(v>=2.)
    corner=training&(v>=5.)&(g>=.35)&(g<=12.)
    anchors=_peaks(v,g,corner,1.)
    if len(anchors)<3 or max(x[0] for x in anchors)-min(x[0] for x in anchors)<10./3.6:
        raise ValueError('Insufficient cornering coverage to fit a speed-dependent lateral envelope.')
    speeds=np.array([p[0] for p in anchors]);observed=np.array([p[1] for p in anchors])
    low,high=float(min(speeds)),float(max(speeds))
    fraction=(speeds**2-low**2)/(high**2-low**2)
    ends,_=nnls(np.column_stack((1.-fraction,fraction)),observed)
    if max(ends)<.1:raise ValueError('The fitted lateral envelope is degenerate.')
    timed=training&data['window_ok']&(np.abs(rate)<=12.)
    power=timed&(data['throttle']>=.95)&(data['brake']<=.05)&(rate>=.05)
    brake=timed&(data['brake']>=.35)&(data['throttle']<=.05)&(rate<=-.05)
    acceleration=_peaks(v,rate,power,10.)
    braking=_peaks(v,-rate,brake,10.)
    if not acceleration or not braking:
        raise ValueError('Reference lacks full-throttle acceleration or sustained braking evidence.')
    return ObservedModel(float(max(v[training])),(low,high,float(ends[0]),float(ends[1])),acceleration,braking,
        dict(training_frames=int(training.sum()),corner_frames=int(corner.sum()),lateral_bins=len(anchors),
             acceleration_frames=int(power.sum()),acceleration_bins=len(acceleration),
             braking_frames=int(brake.sum()),braking_bins=len(braking))),anchors


def reconstruct(stations,curvature,travel_distances,closed,model):
    """Generate a reachable plan without receiving Anna speeds or pedal positions."""
    stations=np.asarray(stations);curvature=np.abs(np.asarray(curvature));ds=np.asarray(travel_distances)
    n=len(stations)
    if (n<2 or len(curvature)!=n or len(ds)!=(n if closed else n-1) or np.any(ds<=0.)
            or not np.isfinite(stations).all() or not np.isfinite(curvature).all() or not np.isfinite(ds).all()
            or np.any(np.diff(stations)<=0.) or not math.isfinite(model.speed_cap) or model.speed_cap<=1.):
        raise ValueError('Invalid inference geometry.')
    # First unsupported speed, including unusual fitted curves with a negative
    # intercept. Never jump across an infeasible interval to a faster solution.
    grid=np.linspace(1.,model.speed_cap,max(3,math.ceil(model.speed_cap*3.6)+1))
    available=G*model.lateral_g(grid)
    caps=np.empty(n)
    for start in range(0,n,256):
        k=curvature[start:start+256]
        safe=grid[:,None]**2*k[None,:]<=available[:,None]+1e-9
        last=np.maximum(0,np.logical_and.accumulate(safe,axis=0).sum(axis=0)-1)
        lo=grid[last];hi=grid[np.minimum(last+1,len(grid)-1)]
        for _ in range(16):
            mid=(lo+hi)*.5;ok=mid*mid*k<=G*model.lateral_g(mid)+1e-9
            lo=np.where(ok,mid,lo);hi=np.where(ok,hi,mid)
        caps[start:start+len(k)]=lo
    limits=caps.copy();reason=np.where(caps>=model.speed_cap-1e-4,'observed speed cap','curvature').astype(object)
    converged=False
    for iteration in range(64):
        before=limits.copy()
        for i in range(n-1 if closed else n-2,-1,-1):
            j=(i+1)%n
            decel=float(model.axis_g(limits[j],True))*G
            reachable=math.sqrt(limits[j]**2+2.*decel*ds[i])
            if reachable<limits[i]-1e-9:limits[i]=reachable;reason[i]='braking'
        for i in range(n if closed else n-1):
            j=(i+1)%n
            acceleration=float(model.axis_g(limits[i],False))*G
            reachable=math.sqrt(limits[i]**2+2.*acceleration*ds[i])
            if reachable<limits[j]-1e-9:limits[j]=reachable;reason[j]='acceleration'
        if np.max(before-limits)<1e-6:converged=True;break
    end=np.roll(limits,-1) if closed else limits[1:]
    start=limits if closed else limits[:-1]
    times=2.*ds/np.maximum(.01,start+end)
    return dict(station=stations,speed=limits,corner_cap=caps,reason=reason,
                segment_times=times,lap_time=float(times.sum()),iterations=iteration+1,converged=converged)


def _geometry(route,*,adjusted=False):
    stations=np.arange(0.,route.length,GRID_M)
    if not route.closed:stations=np.r_[stations,route.length]
    path=route.xyz if adjusted else route.source_xyz
    xyz=np.column_stack([np.interp(stations,route.s,path[:,j]) for j in range(3)])
    if route.closed:xyz=np.vstack((xyz,path[-1]))
    distances=np.linalg.norm(np.diff(xyz,axis=0),axis=1)
    curvature=route.curv if adjusted else route.source_curvature[:-1]
    return stations,np.interp(stations,route.s[:-1],curvature),np.maximum(.001,distances)


@lru_cache(maxsize=4)
def _reference_model(file,csv_stamp,meta_stamp):
    # File stamps invalidate the fit when the source changes. Line edits do
    # not alter the original evidence. Called by envelope preparation only.
    data=load_reference(file)
    model,_=fit_model(data,np.ones(len(data['time']),dtype=bool))
    return model,data['car']


def reference_model(file):
    file=Path(file).resolve();meta=file.with_suffix('.json')
    def stamp(path):
        stat=path.stat();return stat.st_size,stat.st_mtime_ns
    return _reference_model(str(file),stamp(file),stamp(meta))


class LearnedEnvelope:
    """Carry existing car learning into the fitted envelope by speed, not position."""
    def __init__(self,model,profile,reference_values):
        from .v5_grip import planning_grip_g,prepare_envelope_grip
        self.base=model;self.speed_cap=model.speed_cap
        current=prepare_envelope_grip(profile)
        original=prepare_envelope_grip(reference_values)
        self.speeds=np.linspace(0.,model.speed_cap,max(3,math.ceil(model.speed_cap*3.6)+1))
        self.ratios=np.asarray([planning_grip_g(v,current)/max(.05,planning_grip_g(v,original)) for v in self.speeds])

    def lateral_g(self,speed):
        return self.base.lateral_g(speed)*np.interp(speed,self.speeds,self.ratios)

    def axis_g(self,speed,braking):return self.base.axis_g(speed,braking)


def live_plan(route,profile,reference):
    from .v5_vehicle import vehicle_key
    model,car=reference_model(reference['reference_file'])
    if vehicle_key(*car)!=reference['vehicle']:
        raise ValueError('Reconstructed model does not match the driving vehicle.')
    stations,curvature,distances=_geometry(route,adjusted=True)
    plan=reconstruct(stations,curvature,distances,route.closed,LearnedEnvelope(model,profile,reference['grip_values']))
    if not plan['converged']:raise ValueError('Reconstructed speed plan did not converge.')
    plan['curvature']=curvature
    plan['source_reference']=reference['reference_file']
    plan['model_vehicle']=reference['vehicle']
    return plan


def _sample_plan(plan,stations,length,closed):
    axis=plan['station'];speed=plan['speed']
    if closed:axis=np.r_[axis,length];speed=np.r_[speed,speed[0]]
    return np.interp(stations,axis,speed)


def metrics(predicted,observed,mask=None):
    good=np.isfinite(predicted)&np.isfinite(observed)
    if mask is not None:good&=mask
    error=(predicted[good]-observed[good])*3.6
    if not len(error):return dict(samples=0,mae_kmh=None,rmse_kmh=None,bias_kmh=None,p95_kmh=None,max_kmh=None,within_5_percent=None)
    return dict(samples=int(len(error)),mae_kmh=float(np.mean(abs(error))),
        rmse_kmh=float(np.sqrt(np.mean(error**2))),bias_kmh=float(np.mean(error)),
        p95_kmh=float(np.percentile(abs(error),95)),max_kmh=float(max(abs(error))),
        within_5_percent=float(np.mean(abs(error)<=np.maximum(1.,observed[good]*3.6*.05)))*100.)


def build_report(reference):
    data=load_reference(reference);route=data['route'];stations,k,ds=_geometry(route)
    model,anchors=fit_model(data,np.ones(len(data['time']),dtype=bool))
    plan=reconstruct(stations,k,ds,route.closed,model)
    prediction=_sample_plan(plan,data['station'],route.length,route.closed)
    held=np.full(len(prediction),np.nan);folds=[]
    assignments=(data['station']//BLOCK_M).astype(int)%FOLDS
    buffer=max(25.,float(max(data['speed']))*WINDOW_S)
    for fold in range(FOLDS):
        test=assignments==fold;training=~test
        for block in range(math.ceil(route.length/BLOCK_M)):
            if block%FOLDS!=fold:continue
            lo=block*BLOCK_M-buffer;hi=min(route.length,(block+1)*BLOCK_M)+buffer
            excluded=(data['station']>=lo)&(data['station']<=hi)
            if route.closed:
                if lo<0:excluded|=data['station']>=route.length+lo
                if hi>route.length:excluded|=data['station']<=hi-route.length
            training&=~excluded
        try:
            candidate,_=fit_model(data,training)
            inferred=reconstruct(stations,k,ds,route.closed,candidate)
            held[test]=_sample_plan(inferred,data['station'][test],route.length,route.closed)
            folds.append(dict(fold=fold+1,training_frames=int(training.sum()),test_frames=int(test.sum()),
                model=asdict(candidate),metrics=metrics(held,data['speed'],test),converged=inferred['converged']))
        except ValueError as exc:folds.append(dict(fold=fold+1,error=str(exc),test_frames=int(test.sum())))
    point_reason=plan['reason'][np.minimum(len(stations)-1,np.searchsorted(stations,data['station'],side='right')-1)]
    points=[]
    for i in range(len(prediction)):
        points.append(dict(sample_index=i,time_s=float(data['time'][i]),station_m=float(data['station'][i]),
            anna_kmh=float(data['speed'][i]*3.6),rebuilt_kmh=float(prediction[i]*3.6),
            error_kmh=float((prediction[i]-data['speed'][i])*3.6),
            heldout_kmh=float(held[i]*3.6) if np.isfinite(held[i]) else None,
            heldout_error_kmh=float((held[i]-data['speed'][i])*3.6) if np.isfinite(held[i]) else None,
            curvature=float(data['curvature'][i]),required_g=float(data['required_g'][i]),
            fitted_g=float(model.lateral_g(data['speed'][i])),limiter=str(point_reason[i]),fold=int(assignments[i])+1))
    gates=reference_gates(data['file'],route.length)
    # Rebuilt times use travelled 3-D distance. Progress and lateral curvature
    # remain on the original horizontal map; no surface/grip bonus is applied.
    time_axis=np.r_[stations,route.length] if route.closed else stations
    plan_times=np.r_[0.,np.cumsum(plan['segment_times'])]
    sectors=[]
    for i,(lo,hi) in enumerate(zip(gates,gates[1:])):
        mask=(data['station']>=lo)&(data['station']<hi)
        summary=metrics(prediction,data['speed'],mask)
        actual=float(np.interp(hi,data['station'],data['time'])-np.interp(lo,data['station'],data['time']))
        rebuilt=float(np.interp(hi,time_axis,plan_times)-np.interp(lo,time_axis,plan_times))
        indices=np.flatnonzero(mask)
        worst=int(indices[np.argmax(abs(prediction[mask]-data['speed'][mask]))]) if len(indices) else 0
        sectors.append(dict(mini_sector=i+1,start_m=float(lo),end_m=float(hi),anna_time_s=actual,
            rebuilt_time_s=rebuilt,delta_s=rebuilt-actual,worst_station_m=float(data['station'][worst]),
            **summary,heldout=metrics(held,data['speed'],mask)))
    warnings=[
        'One lap demonstrates achieved demand, not the true maximum tyre limit.',
        'Acceleration and braking limits are independent observed axes; combined-load coupling is not modelled.',
        'Horizontal curvature is used without banking, grade or compression grip compensation.',
        'Outside measured curve coverage, endpoint capability is held constant; top speed is capped at observed coverage.',
        'The full-fit comparison reuses its fitting lap. Spatial holdouts test within-lap generalisation, not a different track.',
        'Held-out traces combine separate fitted models; they are a validation comparison, not one reachable speed plan.',
        'Lateral anchors use peaks per 1 km/h. Longitudinal peaks use 100 ms speed windows, ≥95% throttle or ≥35% brake.',
        'Open-route initial/final speeds are unanchored; no point-specific Anna boundary speed is supplied.' if not route.closed else
        'The reconstructed circuit is solved cyclically; Anna start/finish speed is not supplied.'
    ]
    warnings.extend(f"Holdout fold {fold['fold']} could not be scored: {fold['error']}" for fold in folds if fold.get('error'))
    return dict(schema=VERSION,method_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
        method=dict(lateral_fit='a * speed_mps² + c, fitted to peak demand per 1 km/h',
                    longitudinal_fit='peak observed acceleration/deceleration per 10 km/h; clamped interpolation',
                    observation_window_s=WINDOW_S,geometry_grid_m=GRID_M,geometry='original unadjusted reference'),
        reference_file=str(data['file']),reference_sha256=hashlib.sha256(data['file'].read_bytes()).hexdigest(),
        car=dict(zip(('car_ordinal','car_pi','drivetrain'),data['car'])),length_m=route.length,closed=route.closed,
        model=asdict(model),anchors=[dict(speed_kmh=v*3.6,required_g=g) for v,g in anchors],
        lateral_curve=[dict(speed_kmh=float(v*3.6),g=float(model.lateral_g(v))) for v in np.linspace(0.,model.speed_cap,241)],
        fit=metrics(prediction,data['speed']),heldout=metrics(held,data['speed']),
        heldout_coverage_percent=float(np.mean(np.isfinite(held)))*100.,
        anna_time_s=float(data['time'][-1]),rebuilt_time_s=plan['lap_time'],
        converged=plan['converged'],iterations=plan['iterations'],
        validation=dict(folds=FOLDS,block_m=BLOCK_M,buffer_m=buffer),folds=folds,
        warnings=warnings,sectors=sectors,points=points)


def write_report(report,directory):
    """Explicit CLI output only. UI analysis stays in memory and never saves a profile."""
    directory=Path(directory);directory.mkdir(parents=True,exist_ok=True)
    (directory/'reconstruction.json').write_text(json.dumps(report,indent=2,allow_nan=False),encoding='utf-8')
    for name,rows in (('points',report['points']),('mini_sectors',[{k:v for k,v in r.items() if k!='heldout'} for r in report['sectors']])):
        with (directory/(name+'.csv')).open('w',newline='',encoding='utf-8') as stream:
            writer=csv.DictWriter(stream,fieldnames=list(rows[0]));writer.writeheader();writer.writerows(rows)


if __name__=='__main__':
    import argparse
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--reference',required=True);parser.add_argument('--output')
    args=parser.parse_args();report=build_report(args.reference)
    if args.output:write_report(report,args.output)
    print(json.dumps({key:report[key] for key in ('car','anna_time_s','rebuilt_time_s','fit','heldout','heldout_coverage_percent','converged')},indent=2))
