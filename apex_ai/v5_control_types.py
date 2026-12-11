from dataclasses import dataclass
import math

G=9.80665

def clip(x,lo,hi):return max(lo,min(hi,float(x)))

def braking_lateral_share(lateral_g, longitudinal_g):
    # Direction of the measured acceleration, fading small loads below 1 g.
    return abs(lateral_g) / max(1., math.hypot(lateral_g, longitudinal_g))


def grip_trial_fraction(learning_speed):
    return .001*clip(learning_speed,0.,100.)


@dataclass(frozen=True)
class DriveLogic:
    # Internal feedback gains, independent of the driver's saved tune.
    rotation: float=1.
    pickup: float=1.
    release: float=1.
    shift_lead: float=1.
    peak_lead: float=0.

    def __post_init__(self):
        if any(type(v) not in (int,float) or not 0.<=v<=1. for v in vars(self).values()):
            raise ValueError('Driving logic gains must be finite numbers from zero to one')


@dataclass(frozen=True)
class PedalPlan:
    actual: float
    target_speed: float
    actual_speed_rate: float
    target_speed_rate: float
    forecast_target: float
    throttle_target: float | None
    planned_decel: float
    spatial_decel: float | None
    exit_decel_needed: float | None
    plan_floor: float | None
    brake_error: float
    throttle_error: float
    wants_throttle: bool
    pickup_ready: bool
    continuous: bool
    dt: float
    path_acceleration: float | None = None
    delivered_throttle: float | None = None
    brake_speed_rate: float | None = None
    delivered_brake: float | None = None
