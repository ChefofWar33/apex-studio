"""Planned brake demand and direct pressure output for in-game ABS."""
from .v5_control_types import clip
from .v5_live_response import braking_capacity


class BrakingStrategy:
    def __init__(self):
        self.reset()

    def reset(self):
        self.full_brake_demand=False
        self.full_brake_retained=False
        self.brake_hold_frames=0
        self.required_decel=0.
        self.calibrated_brake=0.
        self.release_trim=0.
        self.trail_brake_reduction=0.
        self.exit_brake_reduction=0.

    def command(self,plan,frame,profile,release_gain):
        """Request pressure from the spatial plan; Forza handles wheel lock."""
        self.required_decel=0.
        self.full_brake_demand=False
        self.calibrated_brake=0.
        self.release_trim=0.
        self.trail_brake_reduction=0.
        self.exit_brake_reduction=0.
        demand=plan.spatial_decel
        if demand is None:
            if plan.wants_throttle or plan.brake_error>-.25:
                return None
            distance=max(1.,plan.actual*.40)
            demand=max(0.,(plan.actual**2-plan.target_speed**2)/(2.*distance))
            if plan.plan_floor is not None and plan.plan_floor<min(plan.actual,plan.target_speed):
                demand=max(demand,(plan.actual**2-plan.plan_floor**2)/(2.*distance))
        if plan.exit_decel_needed is not None:
            demand=min(demand,plan.exit_decel_needed)
        self.required_decel=max(0.,demand)
        if demand<=.5 or plan.pickup_ready:
            return None
        request=clip(demand/braking_capacity(profile),0.,1.)
        delivered=getattr(plan,'delivered_brake',None)
        gas=getattr(plan,'delivered_throttle',None)
        if (plan.continuous and delivered is not None and delivered>.04
                and gas is not None and gas<.05 and plan.actual_speed_rate<-.5):
            # Compare pressure and deceleration from the same response window.
            # A peak reference capacity is a conversion scale, not proof that
            # partial pressure currently delivers that fraction of peak g.
            request=clip(delivered+(demand+plan.actual_speed_rate)/braking_capacity(profile),0.,1.)
        self.calibrated_brake=request
        self.full_brake_demand=request>=1.
        return request

    def apply_hold(self,brake,actual_speed,forecast_target):
        self.brake_hold_frames=0
        self.full_brake_retained=False
        return brake
