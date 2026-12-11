"""Temporary speed-bonus feedback from lateral slip, never longitudinal slip."""
import math

import numpy as np

from .v5_control_types import clip


def reference_bonus_weight(front_slip):
    """Taper bonus between 0.5 and 1.0 normalized lateral slip.

    This is an allowance policy, not a conversion to grip, degrees or percent
    wheel slip. Missing lateral evidence leaves the existing allowance alone.
    """
    values=np.asarray(front_slip,dtype=float)
    return np.where(np.isfinite(values),np.clip((1.-values)/.5,0.,1.),1.)


class LateralSpeedFeedback:
    def __init__(self):
        self.reset()

    def reset(self):
        self.fraction=1.
        self.evidence_s=0.
        self.last_tick=None
        self.last_station=None
        self.car=None
        self.turn=0
        self.front_slip=None
        self.rear_slip=None
        self.requested_rate=0.
        self.actual_rate=0.
        self.outward_speed=0.
        self.active=False

    @staticmethod
    def axle(frame,wheels):
        try:
            values=[abs(float(getattr(frame,'slip_angle_'+wheel))) for wheel in wheels]
        except (AttributeError,TypeError,ValueError):
            return None
        return sum(values)/2. if all(math.isfinite(v) for v in values) else None

    def observe(self,frame,fix,reference_front,heading_error,course_rate):
        """Require 100 ms of corroborated front-limited cornering.

        Longitudinal ratio, combined slip and brake demand are deliberately
        absent. High lateral slip alone cannot trim the positive speed bonus.
        """
        tick=getattr(frame,'timestamp_ms',None)
        car=tuple(getattr(frame,k,None) for k in ('car_ordinal','car_pi','drivetrain'))
        station=float(fix.s)
        speed=max(0.,float(frame.speed_mps))
        curvature=float(getattr(fix,'curvature',0.))
        turn=1 if curvature>0. else -1 if curvature<0. else 0
        dt=(((int(tick)-int(self.last_tick))&0xffffffff)/1000.
            if tick is not None and self.last_tick is not None else 0.)
        if tick is not None and tick==self.last_tick and car==self.car:
            return self.fraction
        discontinuity=(not 0.<dt<=.15 or car!=self.car or turn!=self.turn
                       or (self.last_station is not None
                           and not -1.<=station-self.last_station<=max(20.,speed*.3)))
        if discontinuity:
            self.reset();dt=0.
        self.last_tick=tick;self.last_station=station;self.car=car;self.turn=turn
        self.front_slip=self.axle(frame,('fl','fr'))
        self.rear_slip=self.axle(frame,('rl','rr'))
        valid=(heading_error is not None and course_rate is not None
               and math.isfinite(heading_error) and math.isfinite(course_rate))
        # Matching path rotation preserves a wrong outward course angle.
        # Include the rotation needed to remove that angle over 0.5 seconds;
        # this judges speed headroom only and never writes a steering command.
        alignment=clip(turn*heading_error,0.,.3)/.5 if valid else 0.
        self.requested_rate=speed*curvature+turn*alignment
        self.actual_rate=float(course_rate) if valid else 0.
        self.outward_speed=turn*speed*math.sin(heading_error) if valid else 0.
        wanted=abs(self.requested_rate)
        deficit=wanted-turn*self.actual_rate
        threshold=max(.85,reference_front+.10) if np.isfinite(reference_front) else .85
        limited=(valid and speed>5. and abs(speed*curvature)>.08
                 and self.front_slip is not None and self.rear_slip is not None
                 and self.front_slip>threshold and self.rear_slip<1.
                 and self.front_slip>self.rear_slip+.10
                 and float(getattr(fix,'lateral_m',0.))*curvature<0.
                 and self.outward_speed>.15 and deficit>max(.03,.05*wanted))
        self.evidence_s=self.evidence_s+dt if limited else 0.
        self.active=limited and self.evidence_s>=.10-1e-9
        goal=1.
        if self.active:
            severity=(clip((self.front_slip-threshold)/.25,0.,1.)
                      *clip(deficit/max(.10,.25*wanted),0.,1.)
                      *clip(self.outward_speed/.5,0.,1.))
            goal=1.-severity
        # Fast, continuous withdrawal; gradual restoration when response returns.
        tau=.10 if goal<self.fraction else .50
        self.fraction+=(goal-self.fraction)*(-math.expm1(-dt/tau))
        return self.fraction
