"""APEX 5: geometry-only 3-D racing-line, independent of driver inputs.

Historical lap CSVs are read in place; only XYZ and progress/order are used.
The control path uses a ground projection. Surface estimates use the selected pass only.
"""
from __future__ import annotations
from bisect import bisect_left
from dataclasses import dataclass
from pathlib import Path
import csv, json, math
import numpy as np
from scipy.ndimage import gaussian_filter1d
from scipy.signal import find_peaks
from .v5_track_surface import TrackSurface


def wrap(angle):
    return (float(angle)+math.pi)%(2.*math.pi)-math.pi


DEFAULT_CHECKPOINT_MARGIN = .8

def checkpoint_bend(stations, curvature, length, closed, station):
    """Sign of the nearest bend within the correction footprint; zero on straights."""
    gap=np.abs(stations[:len(curvature)]-station)
    if closed:gap=np.minimum(gap,length-gap)
    candidates=np.flatnonzero((gap<30.) & (np.abs(curvature)>=.003))
    return int(np.sign(curvature[candidates[np.argmin(gap[candidates])]])) if len(candidates) else 0

def _split_compound_turn(stations, smooth, group, length):
    """Keep the original apex and split at openings between distinct peaks."""
    first, last = group[0], group[-1]
    indices = (np.arange(first, last+1) if first <= last else
               np.r_[first:len(smooth), 0:last+1])
    strength = np.abs(smooth[indices])
    distance = stations[indices] - stations[first]
    distance = np.where(distance < 0, distance + length, distance)
    primary = group[np.argmax(np.abs(smooth[group]))]
    kept = [int(np.flatnonzero(indices == primary)[0])]
    candidates, _ = find_peaks(strength)
    for peak in sorted(candidates, key=strength.__getitem__, reverse=True):
        slot = bisect_left(kept, peak)
        neighbors = kept[max(0, slot-1):slot+1]
        if strength[peak] < .003 or any(abs(distance[peak]-distance[p]) < 75 for p in neighbors):
            continue
        # Each adjacent accepted apex must have a valley at least 40% below
        # the smaller peak. Processing strongest first keeps existing anchors.
        if all(strength[min(p,peak):max(p,peak)+1].min() <= .60*strength[peak] for p in neighbors):
            kept.insert(slot, peak)
    bounds = [0] + [a + np.argmin(strength[a:b+1]) for a,b in zip(kept,kept[1:])] + [len(indices)-1]
    return [(float(stations[indices[a]]), float(stations[indices[p]]), float(stations[indices[b]]))
            for a,p,b in zip(bounds,kept,bounds[1:])]


def circuit_turns(stations, curvature, length, closed):
    """Return entry, peak-curvature station, and exit in driving order."""
    step=float(np.median(np.diff(stations)))
    smooth=gaussian_filter1d(curvature, max(1.,5./step),mode='wrap' if closed else 'nearest')
    active=np.flatnonzero(np.abs(smooth)>=.003)
    if not len(active):return []
    splits=(np.diff(stations[active])>12.) | (np.diff(np.sign(smooth[active]))!=0)
    groups=list(np.split(active,np.flatnonzero(splits)+1))
    if closed and len(groups)>1:
        first,last=active[0],active[-1]
        if length-stations[last]+stations[first]<=12 and smooth[first]*smooth[last]>0:
            groups[0]=np.r_[groups.pop(),groups[0]]
    turns=[]
    for group in groups:
        start,end=stations[group[0]],stations[group[-1]]
        span=end-start if end>=start else length-start+end
        if span<10 or np.sum(np.abs(smooth[group]))*step<math.radians(15):continue
        turns.extend(_split_compound_turn(stations,smooth,group,length))
    return sorted(turns,key=lambda turn:turn[1])


def checkpoint_turns(geometry,waypoints,length,closed):
    # A checkpoint near an existing apex identifies that turn. Else it
    # identifies a distinct turn, even within one long detected sweeper.
    peaks={r['s_m'] for r in waypoints}
    if not peaks:return geometry
    def distance(a,b):
        gap=abs(a-b)
        return min(gap,length-gap) if closed else gap
    matches={apex:[] for _,apex,_ in geometry}
    spans={}
    for p in sorted(peaks):
        nearest=min(matches,key=lambda apex:(distance(p,apex),apex),default=None)
        if nearest is not None and distance(p,nearest)<=50.:
            matches[nearest].append(p)
        elif not any(distance(p,other)<=50. for other in spans):
            spans[p]=[p-10.,p+10.]
    for entry,apex,end in geometry:
        centre=min(matches[apex],key=lambda p:(distance(p,apex),p),default=apex)
        spans[centre]=[centre-distance(entry,apex),centre+distance(apex,end)]
    centres=sorted(spans)
    turns=[]
    for i,p in enumerate(centres):
        lo,hi=spans[p]
        if i or closed:
            prev=centres[i-1] if i else centres[-1]-length
            lo=max(lo,(prev+p)/2)
        if i+1<len(centres) or closed:
            nxt=centres[i+1] if i+1<len(centres) else centres[0]+length
            hi=min(hi,(p+nxt)/2)
        turns.append((lo%length if closed else max(0.,lo),p,hi%length if closed else min(length,hi)))
    return turns


MAX_CHECKPOINT_MARGIN_M=3.

def checkpoint_margin_m(record):
    if 'margin_m' in record:return float(record['margin_m'])
    correction=record.get('line_correction') or {}
    basis=abs(correction.get('offset_m',0.)) or (1.5 if record.get('direction','learned')!='learned' else 0.)
    return basis*record.get('margin_override',record.get('initial_margin',DEFAULT_CHECKPOINT_MARGIN))

def checkpoint_radius(metres):
    # Widen the transition with the square root of displacement to bound
    # the added curvature (which scales as displacement / distance squared).
    return max(45.,65.*math.sqrt(abs(metres)))

def checkpoint_offsets(stations,length,closed,waypoints,curvature):
    waypoints=list(waypoints)
    automatic=[w for w in waypoints if w.get('kind')=='checkpoint_auto']
    if automatic:
        manual=[w for w in waypoints if w.get('kind')!='checkpoint_auto']
        # Bound both the total and each new change where adjacent footprints overlap.
        left=np.zeros_like(stations,dtype=float)
        right=np.zeros_like(left)
        for anchor in automatic:
            if 'boundary' in anchor:
                station,offset=signed_anchor(stations,length,closed,anchor,curvature)
                join=dict(anchor,kind='sector_join',s_m=station,offset_m=offset)
                bump=checkpoint_offsets(stations,length,closed,[join],curvature)
            else:
                bump=_line_offsets(stations,length,closed,[anchor],curvature)
            np.maximum(left,bump,out=left)
            np.minimum(right,bump,out=right)
        return np.clip(checkpoint_offsets(stations,length,closed,manual,curvature)+left+right,
                       -MAX_CHECKPOINT_MARGIN_M,MAX_CHECKPOINT_MARGIN_M)
    joins=[w for w in waypoints if w.get('kind')=='sector_join']
    if joins:
        manual=[w for w in waypoints if w.get('kind')!='sector_join']
        offsets=checkpoint_offsets(stations,length,closed,manual,curvature)
        for join in joins:
            delta=stations-join['s_m']
            nearby=np.array([w['s_m']-join['s_m'] for w in manual])
            if closed:
                delta=(delta+length/2)%length-length/2
                nearby=(nearby+length/2)%length-length/2
            before=min(join['before_m'],min(-nearby[nearby<0],default=length))
            after=min(join['after_m'],min(nearby[nearby>0],default=length))
            t=np.clip(1-abs(delta)/np.where(delta<0,before,after),0,1)
            weight=t**3*(10-15*t+6*t*t)
            offsets+=weight*(join['offset_m']-offsets)
        return np.clip(offsets,-MAX_CHECKPOINT_MARGIN_M,MAX_CHECKPOINT_MARGIN_M)
    contacts=[w for w in waypoints if w.get('kind')=='collision' or w.get('additive')]
    if contacts:
        # Wall clearance is relative to the user's already tuned racing line.
        base=[w for w in waypoints if w.get('kind')!='collision' and not w.get('additive')]
        return np.clip(_line_offsets(stations,length,closed,base,curvature)
                       +_line_offsets(stations,length,closed,contacts,curvature),
                       -MAX_CHECKPOINT_MARGIN_M,MAX_CHECKPOINT_MARGIN_M)
    return _line_offsets(stations,length,closed,waypoints,curvature)

def signed_anchor(stations,length,closed,waypoint,curvature):
    correction=waypoint.get('line_correction') or {}
    station=correction['station_m'] if correction else waypoint['s_m']
    direction=waypoint.get('direction','learned')
    sign=np.sign(correction.get('offset_m',0.))
    if direction in ('inside','outside'):
        bend=checkpoint_bend(stations,curvature,length,closed,station)
        sign=bend if direction=='inside' else -bend
    elif direction in ('left','right'):
        sign=1 if direction=='left' else -1
    offset=sign*min(MAX_CHECKPOINT_MARGIN_M,checkpoint_margin_m(waypoint))
    return station,offset

def _line_offsets(stations,length,closed,waypoints,curvature):
    anchors=[signed_anchor(stations,length,closed,w,curvature) for w in waypoints]
    anchors=[a for a in anchors if a[1]]
    offsets=np.zeros_like(stations,dtype=float)
    if not anchors:return offsets
    anchors.sort()
    if closed:
        anchors=[(anchors[-1][0]-length,anchors[-1][1]),*anchors,(anchors[0][0]+length,anchors[0][1])]
    anchors=[(anchors[0][0]-checkpoint_radius(anchors[0][1]),0.),*anchors,
             (anchors[-1][0]+checkpoint_radius(anchors[-1][1]),0.)]
    def transition(start,end,left,right):
        if end<=start:return
        mask=(stations>=start)&(stations<=end)
        t=(stations[mask]-start)/(end-start)
        offsets[mask]=left+(right-left)*t**3*(10.-15.*t+6.*t*t)
    for (start,left),(end,right) in zip(anchors,anchors[1:]):
        left_end=start+(checkpoint_radius(left) if left else 0.)
        right_start=end-(checkpoint_radius(right) if right else 0.)
        if left_end>=right_start:
            transition(start,end,left,right)
        else:
            transition(start,left_end,left,0.)
            transition(right_start,end,0.,right)
    return offsets


@dataclass(frozen=True)
class PathFix:
    s: float
    lateral_m: float
    distance_m: float
    tangent_rad: float
    curvature: float
    x: float
    y: float
    z: float
    segment: int


class ReferencePath:
    def __init__(self, path, *, max_smoothing_m=0.65):
        self.file=Path(path)
        if not self.file.is_file():raise FileNotFoundError(str(self.file))
        meta=self.file.with_suffix('.json')
        self.meta=json.loads(meta.read_text(encoding='utf8')) if meta.is_file() else {}
        if self.meta.get('complete') is False:
            raise ValueError('Reference lap is not complete')
        with self.file.open('r',encoding='utf-8-sig',newline='') as f:
            samples=list(csv.DictReader(f))
        if len(samples)<45:raise ValueError('Reference needs at least 45 points')
        points=[];surface_rows=[]
        for row in samples:
            try:
                x=float(row.get('x',row.get('pos_x')))
                y=float(row.get('y',row.get('pos_y',0.)))
                z=float(row.get('z',row.get('pos_z')))
                if all(math.isfinite(v) for v in (x,y,z)):
                    if not points or math.hypot(x-points[-1][0],z-points[-1][2])>=0.10:
                        points.append((x,y,z))
                        surface_rows.append(row)
            except (ValueError,TypeError):continue
        if len(points)<35:raise ValueError('Reference has too few distinct positions')
        original=np.asarray(points,dtype=np.float64)
        segments=np.linalg.norm(np.diff(original[:,[0,2]],axis=0),axis=1)
        if np.any(segments>60.):raise ValueError('Reference contains a position teleport')
        distances=np.r_[0.,np.cumsum(segments)]
        if distances[-1]<100.:raise ValueError('Reference is shorter than 100 metres')
        # Endpoints normally bracket a start/finish crossing; don't invent
        # a sharp turn if the final point doesn't coincide with the first.
        self.closed=bool(np.linalg.norm(original[-1,[0,2]]-original[0,[0,2]])<12.)
        self.length=float(distances[-1]);self.original_length=self.length
        step=max(.40,min(1.0,self.length/1700.))
        s=np.arange(0.,self.length+1e-6,step)
        xyz=np.column_stack([np.interp(s,distances,original[:,j]) for j in range(3)])
        sigma=max(0.,min(max_smoothing_m/step,1.5))
        if sigma>0:
            smooth=gaussian_filter1d(xyz,sigma,axis=0,mode='nearest')
            # Keep measured positions within a small tolerance of the original
            # polyline; no spline overshoot or artificial corner cutting.
            xyz[:,0]=smooth[:,0];xyz[:,2]=smooth[:,2]
        self.s=s
        self.anna_speeds=None
        self.anna_deceleration=None
        self.anna_lateral_slip=None
        identity=tuple(self.meta.get(k) for k in ('car_ordinal','car_pi','drivetrain'))
        if (self.meta.get('complete') and self.meta.get('valid') and identity[0]
                and identity[1] and identity[2] in (0,1,2)
                and str(self.meta.get('source','')).upper() not in ('APEX_AI','AI','AI_SELF','NEURAL')):
            from .v5_anna_baseline import reference_descriptor
            self.meta['anna_baseline']=reference_descriptor(self.file)
            recorded=np.asarray([float(row.get('speed_mps') or float(row['speed_kmh'])/3.6)
                                 for row in surface_rows])
            if np.all(np.isfinite(recorded)) and np.all(recorded>=0.):
                self.anna_speeds=(distances,recorded)
                # Dedicated normalized LATERAL channels. Never substitute
                # combined slip, wheelspin or braking slip for missing data.
                front=[]
                for row in surface_rows:
                    try:
                        values=[abs(float(row['slip_angle_'+wheel])) for wheel in ('fl','fr')]
                        front.append(sum(values)/2. if all(math.isfinite(v) for v in values) else np.nan)
                    except (KeyError,TypeError,ValueError):
                        front.append(np.nan)
                if np.any(np.isfinite(front)):
                    self.anna_lateral_slip=(distances,np.asarray(front))
                try:
                    times=np.asarray([float(row.get('lap_t') or row.get('cur_lap_time'))
                                      for row in surface_rows])
                except (ValueError,TypeError):
                    times=np.array([])
                if (len(times)==len(recorded) and np.all(np.isfinite(times))
                        and np.all(np.diff(times)>0.) and np.max(np.diff(times))<=.5):
                    times=times-times[0]
                    horizon=.150
                    if self.closed:
                        future=np.interp(times+horizon,np.r_[times,times[1:]+times[-1]],
                                         np.r_[recorded,recorded[1:]])
                        elapsed=horizon
                    else:
                        deadlines=np.minimum(times+horizon,times[-1])
                        future=np.interp(deadlines,times,recorded)
                        elapsed=np.maximum(.001,deadlines-times)
                    self.anna_deceleration=(distances,np.maximum(0.,(recorded-future)/elapsed))
        self.surface=TrackSurface.from_reference(s,distances,original,surface_rows,closed=self.closed)
        self.source_xyz=xyz.copy()
        self.geometry_revision=0
        self._set_geometry(xyz,source=True)
        self.source_curvature=np.r_[self.curv,self.curv[-1]]
        normals=np.column_stack((-self.tangent[:,1],self.tangent[:,0]))
        self.source_normals=np.vstack((normals,normals[-1]))

    def apply_checkpoint_offsets(self,waypoints):
        """Shift the local line along its original left normal, in source station coordinates."""
        offsets=checkpoint_offsets(self.s,self.length,self.closed,waypoints,self.source_curvature)
        xyz=self.source_xyz.copy()
        xyz[:,[0,2]]+=self.source_normals*offsets[:,None]
        if not np.array_equal(xyz,self.xyz):
            self._set_geometry(xyz)
            self.geometry_revision+=1
        return offsets

    def _set_geometry(self,xyz,source=False):
        self.xyz=xyz
        a=xyz[:-1,[0,2]];b=xyz[1:,[0,2]]
        self.segment_start=a;self.segment_delta=b-a
        self._segment_squared_len=np.maximum(1e-9,np.sum(self.segment_delta**2,axis=1))
        self.segment_len=np.maximum(1e-8,np.linalg.norm(self.segment_delta,axis=1))
        self.tangent=self.segment_delta/self.segment_len[:,None]
        self.heading=np.arctan2(self.tangent[:,1],self.tangent[:,0])
        theta=np.unwrap(self.heading)
        midpoints=(self.s[:-1]+self.s[1:])*.5
        if not source:
            # Convert heading change per source metre to change per driven metre.
            length_scale=self.segment_len/self.source_segment_len
        else:
            self.source_segment_len=self.segment_len.copy()
            length_scale=1.
        self.curv=np.gradient(theta,midpoints,edge_order=1)/length_scale if len(theta)>2 else np.zeros_like(theta)
        self.curv=np.clip(gaussian_filter1d(self.curv,1.3,mode='nearest'),-.22,.22)

    def peak_curvature_ahead(self,fix,distance):
        end=fix.s+distance
        if self.closed and end>=self.length:
            if distance>=self.length:return float(np.max(np.abs(self.curv)))
            stop=int(np.searchsorted(self.s,end-self.length,side='right'))
            return max(float(np.max(np.abs(self.curv[fix.segment:]))),
                       float(np.max(np.abs(self.curv[:stop]))))
        stop=int(np.searchsorted(self.s,end,side='right'))
        return float(np.max(np.abs(self.curv[fix.segment:stop])))

    def at(self,station):
        s=(float(station)%self.length if self.closed else min(max(float(station),0.),self.length-1e-5))
        idx=min(len(self.segment_len)-1,int(np.searchsorted(self.s,s,side='right')-1))
        t=min(1.,max(0.,(s-self.s[idx])/max(1e-8,self.s[idx+1]-self.s[idx])))
        p=self.xyz[idx]*(1.-t)+self.xyz[idx+1]*t
        return PathFix(s,0.,0.,float(self.heading[idx]),float(self.curv[idx]),float(p[0]),float(p[1]),float(p[2]),idx)

    def locate(self,x,y,z,last_s=None,window_m=35.,global_reacquire_m=4.):
        car=np.array([float(x),float(z)])
        if last_s is None:idx=np.arange(len(self.segment_len))
        elif 0.<=float(last_s)<=self.length:
            centre=float(last_s)
            radius=max(10.,float(window_m))
            starts=self.s[:-1]
            intervals=[(centre-radius,centre+radius)]
            if self.closed:
                if radius>=self.length/2.:
                    intervals=[(0.,self.length)]
                elif centre-radius<0.:
                    intervals=[(0.,centre+radius),(self.length+centre-radius,self.length)]
                elif centre+radius>self.length:
                    intervals=[(0.,centre+radius-self.length),(centre-radius,self.length)]
            chunks=[]
            for low,high in intervals:
                left=int(starts.searchsorted(low-1e-9,side='left'))
                right=int(starts.searchsorted(high+1e-9,side='right'))
                chunks.append(np.arange(left,right))
            idx=np.concatenate(chunks)
            gap=np.abs(starts[idx]-centre)
            if self.closed:gap=np.minimum(gap,self.length-gap)
            idx=idx[gap<=radius]
            if not len(idx):idx=np.arange(len(self.segment_len))
        else:
            gap=np.abs(self.s[:-1]-float(last_s))
            if self.closed:gap=np.minimum(gap,self.length-gap)
            idx=np.flatnonzero(gap<=max(10.,float(window_m)))
            if not len(idx):idx=np.arange(len(self.segment_len))
        def project(indexes):
            delta=self.segment_delta[indexes];start=self.segment_start[indexes]
            t=np.clip(np.sum((car-start)*delta,axis=1)/self._segment_squared_len[indexes],0.,1.)
            foot=start+t[:,None]*delta
            off=car-foot;d2=np.einsum('ij,ij->i',off,off)
            j=int(np.argmin(d2));k=int(indexes[j]);v=off[j]
            signed=float(self.tangent[k,0]*v[1]-self.tangent[k,1]*v[0])
            station=float(self.s[k]+t[j]*(self.s[k+1]-self.s[k]))
            yy=float(self.xyz[k,1]*(1.-t[j])+self.xyz[k+1,1]*t[j])
            return PathFix(station,signed,float(math.sqrt(d2[j])),float(self.heading[k]),float(self.curv[k]),float(foot[j,0]),yy,float(foot[j,1]),k)
        found=project(idx)
        if found.distance_m>global_reacquire_m and len(idx)<len(self.segment_len):
            other=project(np.arange(len(self.segment_len)))
            if other.distance_m+1.0<found.distance_m:found=other
        return found

    def ahead(self,station,lookahead_m,step_m=3.):
        n=max(2,int(math.ceil(lookahead_m/step_m)))
        return [self.at(float(station)+i*lookahead_m/n) for i in range(n+1)]
