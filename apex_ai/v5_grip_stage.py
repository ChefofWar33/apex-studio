"""Re-express accepted corner targets against newly measured vehicle grip."""
from copy import deepcopy
import numpy as np
from .v5_control import SpeedPlanner


def rebase_corner_targets(route,tune,old_values,new_values,local_speed):
    old=deepcopy(old_values)
    old.update(mini_sector_speed=deepcopy(local_speed),lap_speed_trial_mode=True)
    new=deepcopy(new_values)
    new.pop('mini_sector_speed',None);new.pop('lap_speed_offset_kmh',None)
    new['lap_speed_trial_mode']=True
    before=SpeedPlanner();before.prepare_envelope(route,old,tune)
    after=SpeedPlanner();after.prepare_envelope(route,new,tune)
    stations=before._route_cache[0]
    n=len(stations)
    delta=(before._corner_limits[:n]-after._corner_limits[:n])*3.6
    gates=np.asarray(local_speed['gates'])
    centres=(gates[:-1]+gates[1:])/2.
    offsets=np.round(np.interp(centres,stations,delta),2)
    blended=(np.interp(stations,centres,offsets,period=route.length) if route.closed
             else np.interp(stations,centres,offsets))
    return offsets.tolist(),stations.tolist(),(delta-blended).tolist()
