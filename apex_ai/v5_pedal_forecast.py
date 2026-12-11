"""Short, measured-response forecast of brake pressure with direct throttle output."""
import math
import time

import numpy as np

from .v5_pedal_slew import PedalSlewLimiter
from .v5_live_response import braking_capacity


class PedalRampForecast:
    def __init__(self):
        self.reset()

    def reset(self):
        self.compute_ms=0.
        self.predicted_speed=None
        self.raw_brake=0.
        self.requested_brake=0.
        self.feedback_state=None
        self.feedback_brake=0.
        self.feedback_throttle=0.
        self.coast_acceleration=0.

    @staticmethod
    def brake_curve(frame,profile,measured_accel=None):
        capacity=braking_capacity(profile)
        return lambda pedal:capacity*pedal

    def brake_request(self,raw,state,frame,profile,path,measured_accel,dt,*,waiting_throttle=0.,continuous=True):
        start=time.perf_counter_ns()
        self.raw_brake=raw
        observed_gas=max(0.,min(1.,getattr(frame,'accel',0)/255.))
        observed_brake=max(0.,min(1.,getattr(frame,'brake',0)/255.))
        if self.feedback_state is None or not continuous or not 0.<dt<=.15:
            matched_brake,matched_gas=observed_brake,observed_gas
        else:
            previous_brake,previous_gas,matched_brake,matched_gas=self.feedback_state
            # Speed differences measure an interval, then use a 50 ms EMA in
            # SpeedPlanner.pedals. Match both the interval and filter here;
            # today's low pressure must not explain yesterday's hard slowing.
            response=1.-math.exp(-dt/.05)
            matched_brake+=((previous_brake+observed_brake)*.5-matched_brake)*response
            matched_gas+=((previous_gas+observed_gas)*.5-matched_gas)*response
        self.feedback_state=(observed_brake,observed_gas,matched_brake,matched_gas)
        self.feedback_brake=matched_brake;self.feedback_throttle=matched_gas
        station,axis,limits=path
        speed=max(0.,frame.speed_mps)
        horizon=1./PedalSlewLimiter.RATE
        end=station+speed*horizon
        left,right=np.searchsorted(axis,(station,end))
        local=float(np.interp(station,axis,limits))
        floor=min(float(np.interp(end,axis,limits)),float(np.min(limits[left:right],initial=local)))
        if raw<=0. and state[1]<=0. and floor>=local-.15:
            self.requested_brake=0.;self.predicted_speed=speed
            self.compute_ms=(time.perf_counter_ns()-start)/1e6
            return 0.
        force=self.brake_curve(frame,profile,measured_accel)
        # Calibrate the rollout to current net acceleration. No response map
        # or new vehicle-learning value is written by this calculation.
        residual=measured_accel+force(matched_brake)
        engine=max(0.,residual)/matched_gas if matched_gas>.05 else 0.
        bias=min(0.,residual-engine*matched_gas)
        self.coast_acceleration=bias
        interval=max(1/120,min(.15,dt))
        count=max(8,min(30,math.ceil(horizon/max(1/120,min(1/30,interval)))))
        # The first interval is the command being chosen now. Later intervals
        # may build pressure at the full permitted rate; they need not hold
        # today's request. Include the exact decision boundary in the grid.
        steps=np.r_[interval,np.full(count-1,(horizon-interval)/(count-1))]

        def project(request,build=False):
            pedals=state;v=speed;s=station;vs=[];ss=[]
            for i,step in enumerate(steps):
                # Use the same direct throttle and brake ramp as the live output.
                pressure=1. if build and i else request
                gas=waiting_throttle if i==0 and request<=0. else 0.
                pedals=PedalSlewLimiter.advance(pedals,gas,pressure,step)
                acceleration=bias+engine*pedals[0]-force(pedals[1])
                following=max(0.,v+acceleration*step)
                s+=(v+following)*.5*step;v=following
                vs.append(v);ss.append(s)
            targets=np.interp(ss,axis,limits)
            return vs,targets

        coast,targets=project(0.)
        full_speeds,full_targets=project(1.,True)
        initial_error=max(0.,speed-local)
        times=np.cumsum(steps)
        allowance=np.maximum(.15,initial_error*np.exp(-times/.20))
        allowance=np.maximum(allowance,np.asarray(full_speeds)-full_targets)

        def error(request):
            vs,ts=project(request,True)
            return float(np.max(np.asarray(vs)-ts-allowance)),vs[-1]

        if float(np.max(np.asarray(coast)-targets-allowance))<=1e-9:
            request=0.;predicted=coast[-1]
        else:
            # Wait if releasing pressure for this frame, then building as
            # fast as allowed, still meets every intervening speed limit.
            # Reevaluate next frame rather than booking an early fixed hold.
            waiting,predicted=error(0.)
            if waiting<=1e-9:request=0.
            else:
                low,high=0.,1.
                for _ in range(6):
                    middle=(low+high)*.5
                    excess,_=error(middle)
                    if excess>1e-9:low=middle
                    else:high=middle
                request=high
                _,predicted=error(request)
        # When this frame must use the full upward slew, ask for full brake.
        # Larger requests deliver the identical next pressure under the ramp.
        if request>0. and PedalSlewLimiter.advance(state,0.,request,interval)[1]==PedalSlewLimiter.advance(state,0.,1.,interval)[1]:
            request=1.
        self.requested_brake=request;self.predicted_speed=predicted
        self.compute_ms=(time.perf_counter_ns()-start)/1e6
        return request
