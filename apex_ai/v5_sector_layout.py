"""Car-independent timing boundaries from original racing-line geometry."""
from bisect import bisect_left
import hashlib
import json
import math
from pathlib import Path

import numpy as np

from .paths import DATA

VERSION=1


def sector_ends(count):
    if count<3:return list(range(1,count+1))
    first=max(1,min(count-2,round(count/3)))
    second=max(first+1,min(count-1,round(2*count/3)))
    return [first,second,count]


def sector_number(mini,count):
    return min(3,1+bisect_left(sector_ends(count),mini))


def curvature_gates(route):
    """Centre a section on each curvature apex; fill long straight gaps."""
    from .v5_track import circuit_turns
    length=route.length
    turns=circuit_turns(route.s,route.source_curvature,length,route.closed)
    spans=[]
    for i,(entry,apex,exit) in enumerate(turns):
        previous=turns[i-1][1] if i else turns[-1][1]-length if route.closed else 0.
        following=turns[i+1][1] if i+1<len(turns) else turns[0][1]+length if route.closed else length
        extent=(exit-entry)%length if route.closed else exit-entry
        half=min(max(25.,extent*.5),120.,.45*(apex-previous),.45*(following-apex))
        if half<5.:continue
        lo,hi=apex-half,apex+half
        spans.append([max(0.,lo),min(length,hi)])
        if lo<0.:spans.append([length+lo,length])
        if hi>length:spans.append([0.,hi-length])
    spans.sort()
    # Absorb short gaps into neighbouring corners instead of tiny extra cells.
    for left,right in zip(spans,spans[1:]):
        if 0.<=right[0]-left[1]<30.:
            left[1]=right[0]=(left[1]+right[0])*.5
    gates=[0.]
    for lo,hi in [*spans,[length,length]]:
        if lo>gates[-1]+1e-6:
            count=max(1,math.ceil((lo-gates[-1])/160.))
            gates.extend(np.linspace(gates[-1],lo,count+1)[1:].tolist())
        if hi>gates[-1]+1e-6:gates.append(float(hi))
    while len(gates)<4:
        i=int(np.argmax(np.diff(gates)))
        gates.insert(i+1,(gates[i]+gates[i+1])*.5)
    return gates


def reference_layout(path,length,*,registry=None):
    """Share one physical layout across references/cars on the same circuit.

    The registry contains track setup only: no lap times, car IDs, inputs or
    current user offsets. Original geometry determines the initial layout.
    """
    from .v5_track import ReferencePath
    from .v5_vehicle import atomic_json
    path=Path(path)
    route=ReferencePath(path)
    if registry is None and path.resolve().is_relative_to((DATA/'laps').resolve()):
        registry=DATA/'tracks'/'sector_layouts'
    sample=np.column_stack([np.interp(np.linspace(0.,route.length,33),route.s,route.source_xyz[:,j])
                            for j in (0,2)])
    if registry is not None:
        registry=Path(registry)
        for saved in sorted(registry.glob('*.json')):
            try:
                doc=json.loads(saved.read_text())
                shape=np.asarray(doc['geometry'])
                if (doc.get('version')!=VERSION or shape.shape!=sample.shape
                        or bool(doc['closed'])!=route.closed
                        or abs(doc['length_m']/route.length-1.)>.10
                        or np.linalg.norm(shape[0]-sample[0])>25.
                        or np.max(np.linalg.norm(shape-sample,axis=1))>50.):continue
                fractions=np.asarray(doc['fractions'])
                gate_points=np.asarray(doc['gate_points'])
                if (fractions.ndim!=1 or len(fractions)<4 or not np.isfinite(fractions).all()
                        or fractions[0]!=0. or fractions[-1]!=1. or np.any(np.diff(fractions)<=0.)
                        or gate_points.shape!=(len(fractions),2) or not np.isfinite(gate_points).all()):continue
                projected=[]
                for fraction,(x,z) in zip(fractions[1:-1],doc['gate_points'][1:-1]):
                    fix=route.locate(x,0.,z)
                    projected.append(fix.s if abs(fix.s-fraction*route.length)<max(30.,.03*route.length)
                                     else fraction*route.length)
                gates=np.r_[0.,projected,route.length]
                if np.any(np.diff(gates)<2.):gates=fractions*route.length
                return (gates*(length/route.length)).tolist()
            except (OSError,ValueError,KeyError,TypeError):continue
    gates=curvature_gates(route)
    if registry is not None:
        points=np.column_stack([np.interp(gates,route.s,route.source_xyz[:,j]) for j in (0,2)])
        identity=hashlib.sha256(sample.round(1).astype('<f8').tobytes()).hexdigest()[:20]
        atomic_json(registry/(identity+'.json'),dict(version=VERSION,length_m=route.length,closed=route.closed,
            geometry=sample.tolist(),fractions=(np.asarray(gates)/route.length).tolist(),gate_points=points.tolist()))
    return (np.asarray(gates)*(length/route.length)).tolist()
