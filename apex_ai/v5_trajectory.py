"""Per-frame preview of the existing spatial speed plan."""
import time

import numpy as np
from .v5_live_response import braking_capacity


class RollingForecast:
    def __init__(self):
        self.reset()

    def reset(self):
        self.compute_ms = 0.
        self.end_station = 0.
        self.minimum_speed = 0.
        self.required_decel = 0.

    def preview(self, station, axis, limits, speed, profile, margin):
        start = time.perf_counter_ns()
        speed = max(0., speed)
        braking = braking_capacity(profile)*(1.-margin)
        horizon = min(330., max(speed*3., speed**2/(2.*max(.5, braking))))
        self.end_station = min(axis[-1], station+horizon)
        left = axis.searchsorted(station, side='right')
        right = axis.searchsorted(self.end_station, side='left')
        stations = np.r_[station, axis[left:right], self.end_station]
        targets = np.interp(stations, axis, limits)
        self.minimum_speed = float(targets.min())
        lag = max(.02, min(.30, profile.get('Lag', .09)))
        settle = max(1., speed*max(2.*lag, .20))
        distance = np.maximum(settle, stations-station)
        self.required_decel = max(0., float(np.max((speed**2-targets**2)/(2.*distance))))
        self.compute_ms = (time.perf_counter_ns()-start)/1e6
