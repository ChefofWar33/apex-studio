"""Shared speed planning and coordination of the steering and pedal strategies."""
from __future__ import annotations
from collections import deque
from dataclasses import dataclass
import math
import time
import numpy as np
from .v5_track import wrap
from .v5_steering import SteeringController
from .v5_control_types import G,clip,DriveLogic,PedalPlan,grip_trial_fraction
from .v5_braking import BrakingStrategy
from .v5_live_response import braking_capacity
from .v5_traction import TractionStrategy
from .v5_grip import planning_grip_g, prepare_envelope_grip, MAX_GRIP_G
from .v5_sector_grip import local_grip_offset
from .v5_trajectory import RollingForecast
from .v5_pedal_forecast import PedalRampForecast
from .v5_speed_reconstruction import live_plan
from .v5_pedal_learning import correction_at

REFERENCE_SPEED_LEAD_S=.050

@dataclass
class Tune:
    # Fixed production baseline, shared by every vehicle and route.
    high_margin: float=0.
    lateral_margin: float=0.
    traction_margin: float=0.
    brake_margin: float=0.
    # Older session snapshots use the speed-dependent reserve.
    grip_limit_margin: float | None=None
    self_learning_speed: int=100
    grip_offsets_enabled: bool=False
    vehicle_learning_enabled: bool=False
    grip_offset_learning_enabled: bool=False

    mini_sector_learning_enabled: bool=True
    mini_sector_reset: int=0
    speed_trial_start_percent: float | None=None
    pedal_correction_learning_enabled: bool=True
    speed_adjustment: float=0.

    @classmethod
    def from_settings(cls,settings):
        return cls(grip_limit_margin=0.,speed_adjustment=(settings.get('speed_adjustment_percent',0.)/100.
                       if settings.get('mini_sector_speed_learning_enabled',False) else 0.),
                   speed_trial_start_percent=settings.get('speed_adjustment_percent',0.),
                   pedal_correction_learning_enabled=settings.get('pedal_correction_learning_enabled',True),
                   mini_sector_learning_enabled=settings.get('mini_sector_speed_learning_enabled',False),
                   mini_sector_reset=settings.get('mini_sector_speed_reset',0),
                   self_learning_speed=0,
                   grip_offsets_enabled=False,
                   vehicle_learning_enabled=False,
                   grip_offset_learning_enabled=False)

    @classmethod
    def from_pace(cls,percent):
        return cls(high_margin=slider_value('high_margin',percent))

    def __post_init__(self):
        self.speed_adjustment=round(clip(self.speed_adjustment,-.2,.4),3)
        if self.grip_limit_margin is not None:self.grip_limit_margin=clip(self.grip_limit_margin,0.,.4)
        self.self_learning_speed=round(clip(self.self_learning_speed,0,100))
        for key in ('high_margin','lateral_margin','traction_margin','brake_margin'):
            low,high=tuning_bounds(key)
            setattr(self,key,clip(getattr(self,key),low,high))


def tuning_bounds(key):
    if key=='high_margin':return -.4,.4
    return -1.,1.


def slider_percent(key,value):
    low,high=tuning_bounds(key)
    if low==0:return round(100*value)
    direction=-1 if key in ('high_margin','lateral_margin','traction_margin') else 1
    return round(50+50*direction*value/high)


def slider_value(key,percent):
    low,high=tuning_bounds(key)
    if low==0:return percent/100.
    direction=-1 if key in ('high_margin','lateral_margin','traction_margin') else 1
    return direction*high*(percent-50)/50.


@dataclass
class Decision:
    steer:float
    throttle:float
    brake:float
    target_speed_mps:float
    grip_fraction:float
    lateral_error_m:float
    heading_error_rad:float
    state:str='TRACK'
    reason:str=''

class SpeedPlanner:
    """Preview curve limits with proactive, measured-rate pedal control."""
    def __init__(self):
        self.logic=DriveLogic()
        self._reset_grip()
        self.traction=TractionStrategy()
        self.braking=BrakingStrategy()
        self.trajectory=RollingForecast()
        self.ramp_forecast=PedalRampForecast()
        self.pedal_state=None
        self.ramp_path=None
        self._speed_adjustment_cache=None
        self._speed_lead_cache=None
        self.unled_target_kmh=None
        self._mini_percent_axis=None
        self.mini_speed_base_percent=None
        self.mini_speed_percent=None
        self.mini_speed_effective_percent=None
        self.mini_speed_best_percent=None
        self.mini_speed_revision=0
        self.last_actual=None
        self.actual_speed_rate=0.
        self.forecast_target=0.
        self.decel_credit=0.
        self.last_target=None
        self.last_sample_time=None
        self.target_speed_rate=0.
        self.path_acceleration=None
        self._pedal_feedback=None
        self.pedal_response_horizon_s=0.
        self.pedal_predicted_error=0.
        self.pedal_response_rate=0.
        self.pedal_response_throttle=None
        self.pedal_response_brake=None
        self.response_min_speed=None
        self.response_opening=False
        self.pedal_error=0.
        self.throttle_target=None
        self.throttle_pickup_credit=0.
        self.planned_decel=0.
        self.corner_brake_lead_s=0.
        self._route_cache_key=None
        self._route_cache=None
        self.cache_build_ms=0.
        self.learning_push=0.
        self.corner_probe=0.
        self.brake_probe=0.
        self.corner_learning_push=0.
        self.brake_learning_push=0.
        self._push_time=None
        self._push_cooldown=0.
        self._probe_limits=None
        self._probe_corners=None
        self._probe_blend=None
        self._contact_limits=None

    def reset(self):
        self.learning_push=0.
        self.corner_probe=0.
        self.brake_probe=0.
        self.corner_learning_push=0.
        self.brake_learning_push=0.
        self._push_time=None
        self._push_cooldown=0.
        self.traction.reset()
        self.braking.reset()
        self.trajectory.reset()
        self.ramp_forecast.reset()
        self.pedal_state=None
        self.ramp_path=None
        self._speed_adjustment_cache=None
        self._speed_lead_cache=None
        self.unled_target_kmh=None
        self._reset_grip()
        self.last_actual=None
        self.actual_speed_rate=0.
        self.forecast_target=0.
        self.decel_credit=0.
        self.last_target=None
        self.last_sample_time=None
        self.target_speed_rate=0.
        self.path_acceleration=None
        self._pedal_feedback=None
        self.pedal_response_horizon_s=0.
        self.pedal_predicted_error=0.
        self.pedal_response_rate=0.
        self.pedal_response_throttle=None
        self.pedal_response_brake=None
        self.response_min_speed=None
        self.response_opening=False
        self.pedal_error=0.
        self.throttle_target=None
        self.throttle_pickup_credit=0.
        self.planned_decel=0.
        self.corner_brake_lead_s=0.
        # The route speed envelope is retained across control frames. Reset
        # clears only pedal transients; new cars or tuning automatically
        # invalidate the envelope through the cache key.
    grip_g=staticmethod(planning_grip_g)

    @staticmethod
    def corner_reserve(speed_mps,tune):
        if tune.grip_limit_margin is not None:return tune.grip_limit_margin
        return SpeedPlanner.high_speed_reserve(speed_mps,tune)

    @staticmethod
    def high_speed_reserve(speed_mps,tune):
        # Original high-speed blend: no reserve below 12 m/s, full above 60 m/s.
        blend=np.clip((speed_mps-12.)/48.,0.,1.)
        # Preserve the logged slider encoding. At high speed 0..100% pace
        # uses 60..100% of supported grip; pace cannot manufacture grip.
        return (.4+tune.high_margin)*.5*blend*blend*(3.-2.*blend)

    def _reset_grip(self):
        self.front_grip_scale=1.
        self.rear_grip_scale=1.
        self.grip_turn=0
        self.grip_sample_time=None

    def observe_grip(self,frame,fix,heading,course_rate,target_yaw,profile,now):
        """Vehicle grip is reference-only; no live grip estimates are accumulated."""
        self._reset_grip()

    def curve_limit(self,kappa,profile,tune,cap=110.):
        k=abs(float(kappa))
        if k<1e-5:return cap
        # Higher speed increases downforce and thus the available G; find
        # largest feasible speed from a conservative finite search.
        lo,hi=0.,cap
        for _ in range(28):
            v=(lo+hi)*.5
            usable=self.grip_g(v,profile)*G*(1.-self.corner_reserve(v,tune))
            if v*v*k<=usable:lo=v
            else:hi=v
        return lo

    def update_learning_push(self,frame,fix,heading,steer,yaw,target_yaw,tune,now,profile=None):
        self.corner_probe=self.brake_probe=0.
        self.corner_learning_push=self.brake_learning_push=self.learning_push=0.

    def _build_speed_envelope(self,route,profile,tune):
        self._reconstruction=None
        self.reconstructed_kmh=None
        self.anna_reference_kmh=None
        self.reconstruction_constraint=''
        self._probe_limits=None
        self._probe_corners=None
        self._build_budget_envelope(route,profile,tune)
        if profile.get('_reference_speed_tracking'):
            # Tracking calibration uses the recorded speeds themselves, never
            # a promoted actual-speed trace or retained mini trial percentages.
            stations,_,length,closed=self._route_cache
            source=getattr(route,'anna_speeds',None)
            if source is None:raise ValueError('Reference-speed tracking needs recorded reference speeds')
            limits=np.clip(np.interp(stations,*source),3.5,110.)
            extended=np.r_[limits,limits,limits[0]] if closed else limits
            self._route_cache=(stations,limits,length,closed)
            self._forecast_limits=extended;self._corner_limits=extended
            self._requested_corner_kmh=limits*3.6;self._trial_delta_kmh=np.zeros_like(limits)
            self.baseline_mode='Reference-speed tracking'
        else:
            self._apply_promoted_speed_profile(route,profile)
        self._apply_mini_percent(route,profile)

    def _apply_promoted_speed_profile(self,route,profile):
        promoted=profile.get('_promoted_speed_profile')
        if not promoted or promoted.get('geometry_revision',route.geometry_revision)!=route.geometry_revision:return
        stations,_,length,closed=self._route_cache
        limits=np.clip(np.interp(stations,promoted['stations'],promoted['speed_mps']),3.5,110.)
        def extended(values):return np.r_[values,values,values[0]] if closed else values
        self._route_cache=(stations,limits,length,closed)
        self._forecast_limits=extended(limits);self._corner_limits=extended(limits)
        self._requested_corner_kmh=limits*3.6;self._trial_delta_kmh=np.zeros_like(limits)
        self.baseline_mode='Fastest clean lap speed baseline'

    def _apply_mini_percent(self,route,profile):
        trial=profile.get('_mini_sector_speed_percent')
        self._mini_percent_axis=None
        if not trial:return
        stations,base,length,closed=self._route_cache
        centres=(np.asarray(trial['gates'][:-1])+np.asarray(trial['gates'][1:]))*.5
        percentages=np.interp(stations,centres,trial['percents'],period=length) if closed else np.interp(stations,centres,trial['percents'])
        caps=trial.get('collision_limits_percent')
        if caps:
            # Interpolation from a faster neighboring mini must not undo this
            # cell's collision reduction. The reachability pass below builds
            # the braking approach without altering neighboring tune values.
            owner=np.clip(np.searchsorted(trial['gates'],stations,side='right')-1,0,len(caps)-1)
            ceilings=np.asarray([value if value is not None else 40. for value in caps])[owner]
            percentages=np.minimum(percentages,ceilings)
        factors=1.+percentages/100.
        limits=np.clip(base*factors,3.5,110.)
        corners=np.clip(self._corner_limits[:len(stations)]*factors,3.5,110.)
        # Constant values are exactly the existing slider. For a different
        # percentage ahead, propagate braking reachability upstream while
        # retaining the original plan's demonstrated braking ramp.
        if np.ptp(percentages)>1e-9:
            cap=braking_capacity(profile);n=len(stations)
            for _ in range(3 if closed else 1):
                for i in range(n-1 if closed else n-2,-1,-1):
                    j=(i+1)%n;ds=(stations[j]-stations[i]) if j>i else length-stations[i]
                    demonstrated=max(0.,(base[i]**2-base[j]**2)/(2.*max(.01,ds)))*factors[i]**2
                    limits[i]=min(limits[i],math.sqrt(limits[j]**2+2.*max(cap,demonstrated)*max(.01,ds)))
        def extended(values):return np.r_[values,values,values[0]] if closed else values
        self._route_cache=(stations,limits,length,closed)
        self._forecast_limits=extended(limits);self._corner_limits=extended(corners)
        self._mini_percent_axis=extended(percentages)

    def _build_reconstructed_envelope(self,route,profile,tune,reference):
        start=time.perf_counter_ns()
        plan=live_plan(route,profile,reference)
        stations=plan['station'];limits=plan['speed'];corners=plan['corner_cap']
        # Preserve the brake timing control, not Anna's per-position braking
        # schedule. The reachable plan itself comes from car curves + geometry.
        if tune.brake_margin>0.:
            limits=self.advance_braking(stations,limits,route.length,route.closed,tune.brake_margin)
        elif tune.brake_margin<0.:
            n=len(stations);axis=stations;curve=limits
            if route.closed:axis=np.r_[stations-route.length,stations];curve=np.tile(limits,2)
            times=np.r_[0.,np.cumsum(2.*np.diff(axis)/(curve[:-1]+curve[1:]))]
            past=np.interp(times[-n:]+tune.brake_margin,times,curve)
            falling=np.diff(curve,prepend=curve[0])[-n:]<0.
            limits=np.where(falling,np.minimum(corners,np.maximum(limits,past)),limits)
        self.baseline_mode='Geometry-reconstructed Anna envelope'
        self._reconstruction=plan
        plan['forecast_speed']=(np.r_[plan['speed'],plan['speed'],plan['speed'][0]]
                                if route.closed else plan['speed'])
        self._requested_corner_kmh=corners*3.6
        self._trial_delta_kmh=np.zeros_like(limits)
        self._route_cache=(stations,limits,route.length,route.closed)
        def extended(values):
            return np.r_[values,values,values[0]] if route.closed else values
        self._forecast_stations=(np.r_[stations,stations+route.length,2.*route.length]
                                 if route.closed else stations)
        self._forecast_limits=extended(limits)
        self._corner_limits=extended(corners)
        self._forecast_curvature=extended(plan['curvature'])
        self._contact_limits=np.full_like(self._forecast_limits,np.inf)
        self.cache_build_ms=(time.perf_counter_ns()-start)/1e6

    def _surface_corner_speeds(self,route,stations,curvature,speeds,flat_grip,profile,tune,probe):
        """Upper corner speed and wheel-contact ceiling at each station of the selected line."""
        surface=getattr(route,'surface',None)
        grade=np.zeros_like(stations)
        if surface is not None:
            sampled=np.interp(stations,surface.stations,surface.grade)
            grade=.01*np.where(np.isfinite(sampled),sampled,0.)
        cos_grade=1./np.hypot(1.,grade)
        side_k=np.abs(curvature)*cos_grade**2
        normal_g=G*cos_grade

        v2=speeds[:,None]**2
        budget_fraction=np.asarray(probe*(1.-self.corner_reserve(speeds,tune))).reshape(-1,1)
        # Apply unloading to the mechanical component only. The speed-dependent
        # surplus in the grip curve already includes the car's aero contribution.
        offsets=np.asarray([local_grip_offset(s,profile) for s in stations])*G
        limits=np.empty_like(stations)
        contact=np.empty_like(stations)
        # Bound temporary arrays on long routes. All surface work is part of
        # building the cached plan, independent of the live controller rate.
        for start in range(0,len(stations),256):
            part=slice(start,start+256)
            normal=normal_g[part]
            local_flat=np.clip(flat_grip[:,None]+offsets[None,part],.35*G,MAX_GRIP_G*G)
            local_mechanical=np.minimum(local_flat/G,max(.35,float(profile.get('Grp',.9))))
            capacity=local_flat+local_mechanical*np.minimum(normal-G,0.)
            outward_demand=v2*side_k[part]
            touching=capacity>0.
            feasible=touching & (outward_demand<=capacity*budget_fraction+1e-9)
            # A distant feasible island in a noisy grip curve is unreachable.
            for mask,result in ((feasible,limits),(touching,contact)):
                indices=np.logical_and.accumulate(mask,axis=0).sum(axis=0)-1
                result[part]=np.maximum(3.5,speeds[np.maximum(0,indices)])
            contact[part]=np.where(contact[part]==speeds[-1],np.inf,contact[part])
        return limits,contact

    def _build_budget_envelope(self,route,profile,tune,probe=1.):
        """Build one grip-constrained, brake-reachable speed plan per car/tune.

        The old implementation recomputed thousands of nonlinear grip
        estimates *every single 60-Hz frame*. This precomputes the same
        physical constraints on fixed world-path geometry, and accounts for
        the lateral tyre force already committed while braking into bends.
        Off-line position is intentionally absent from every calculation.
        """
        start=time.perf_counter_ns()
        stations=np.arange(0.,route.length,2.5,dtype=np.float64)
        if len(stations)<2:raise ValueError('Reference path too short for speed planning')
        curvature=np.interp(stations,route.s[:-1],route.curv)
        speed_grid=np.linspace(0.,110.,551,dtype=np.float64)
        profile=prepare_envelope_grip(profile)
        flat_grip=np.asarray([self.grip_g(v,profile)*G for v in speed_grid])
        limits,contact=self._surface_corner_speeds(route,stations,curvature,speed_grid,
                                                   flat_grip,profile,tune,probe)
        anna=profile.get('anna_baseline')
        reference_anna=getattr(route,'meta',{}).get('anna_baseline') or {}
        anna_speeds=getattr(route,'anna_speeds',None)
        baseline_speeds=None
        self.baseline_mode='Vehicle grip plan'
        if anna and anna_speeds is not None and anna.get('vehicle')==reference_anna.get('vehicle'):
            self.baseline_mode='Reference speed baseline'
            baseline_speeds=np.clip(np.interp(stations,*anna_speeds),3.5,110.)
            demonstrated=prepare_envelope_grip(reference_anna['grip_values'])
            original=np.asarray([self.grip_g(v,demonstrated) for v in baseline_speeds])
            base_profile=profile
            reductions=profile.get('corner_grip_reduction_pct')
            fine=profile.get('corner_grip_1kmh_pct')
            if reductions or fine:
                base_profile=dict(profile)
                base_profile.pop('corner_grip_reduction_pct',None)
                base_profile.pop('corner_grip_1kmh_pct',None)
                base_profile.pop('_corner_grip_fit',None)
            current=np.asarray([self.grip_g(v,base_profile) for v in baseline_speeds])
            # Keep Anna's acceleration baseline where the current grip can
            # support the actual curvature. A lower speed-bin estimate is a
            # cornering constraint, not a proportional cut to straight speed.
            curvature_limits=limits
            reserve=np.asarray([1.-self.corner_reserve(v,tune) for v in baseline_speeds])
            ratio=current/original
            limits=np.clip(baseline_speeds*np.sqrt(np.maximum(1.,ratio)*reserve*probe),3.5,110.)
            # Test demand at the target itself. A lower-speed dip in a
            # non-monotone grip curve must not cap a supported faster target.
            cos_grade=np.ones_like(stations)
            surface=getattr(route,'surface',None)
            if surface is not None:
                grade=np.interp(stations,surface.stations,surface.grade)
                cos_grade=1./np.hypot(1.,.01*np.where(np.isfinite(grade),grade,0.))
            offsets=np.asarray([local_grip_offset(s,profile) for s in stations])*G
            local_flat=np.clip(current*G+offsets,.35*G,MAX_GRIP_G*G)
            mechanical=np.minimum(local_flat/G,max(.35,float(profile.get('Grp',.9))))
            capacity=(local_flat+mechanical*np.minimum(G*cos_grade-G,0.))*reserve*probe
            demand=limits**2*np.abs(curvature)*cos_grade**2
            if (profile.get('grip_limit_fit')=='parabolic'
                    and demonstrated.get('grip_limit_fit')=='parabolic'):
                # Anna's actual speed can demonstrate more authority than a
                # least-squares fit at a noisy geometry sample. Preserve that
                # reference calibration so a tiny fit change cannot produce a
                # large discontinuous cut. Use the original geometry, never an
                # edited line, as the evidence for this scale.
                source_curvature=getattr(route,'source_curvature',route.curv)
                source_s=route.s if len(source_curvature)==len(route.s) else route.s[:-1]
                source_k=np.abs(np.interp(stations,source_s,source_curvature))
                reference_demand=baseline_speeds**2*source_k*cos_grade**2
                original_mechanical=np.minimum(original,max(.35,float(demonstrated.get('Grp',.9))))
                reference_capacity=(original*G+original_mechanical*np.minimum(G*cos_grade-G,0.))
                calibration=np.maximum(1.,reference_demand/np.maximum(.35*G,reference_capacity))
                capacity=capacity*calibration
                curvature_limits=np.sqrt(np.maximum(0.,capacity)/np.maximum(np.abs(curvature)*cos_grade**2,1e-12))
            constrained=(ratio<1.) & (demand>capacity+1e-9)
            limits=np.where(constrained,np.minimum(limits,curvature_limits),limits)
            if reductions or fine:
                # Test the speed the slider will actually request. Cap only
                # the incremental effect of the observed grip shortfall.
                multiplier=1.+tune.speed_adjustment
                candidate=limits*multiplier
                turn_demand=candidate**2*np.abs(curvature)*cos_grade**2
                candidate_grip=np.asarray([self.grip_g(v,base_profile) for v in candidate])
                factors=np.asarray([self.grip_g(v,profile) for v in candidate])/candidate_grip
                available=capacity*candidate_grip/np.maximum(.35,current)
                allowed=np.maximum(available,turn_demand)*factors
                scale=np.sqrt(np.minimum(1.,allowed/np.maximum(turn_demand,1e-9)))
                limits=np.where((factors<1.) & (turn_demand>allowed),limits*scale,limits)
        # Speed trials move the target, never the measured tyre capability.
        # Rebuild the braking approach below for the new corner targets.
        speed_offset=max(0.,float(profile.get('lap_speed_offset_kmh',0.)))/3.6
        local_speed=profile.get('mini_sector_speed') or {}
        if local_speed:
            gates=np.asarray(local_speed['gates'])
            centres=(gates[:-1]+gates[1:])/2.
            adjustments=np.asarray(local_speed['offsets_kmh'])/3.6
            speed_offset=np.interp(stations,centres,adjustments,period=route.length) if route.closed else np.interp(stations,centres,adjustments)
            if local_speed.get('rebase_stations'):
                speed_offset+=np.interp(stations,local_speed['rebase_stations'],local_speed['rebase_offsets_kmh'])/3.6
        base_corner=limits
        limits=limits+speed_offset
        phase_delta=np.zeros_like(limits)
        phase_weight=np.zeros_like(limits)
        for peak,left_width,right_width,goal in local_speed.get('phase_requests',()):
            delta=stations-peak
            if route.closed:
                delta=(delta+route.length/2.)%route.length-route.length/2.
            width=np.where(delta<0.,left_width,right_width)
            # Cover the two surrounding grid samples so interpolation at the
            # requested phase cannot miss its speed through a narrow triangle.
            weight=np.clip((width-np.abs(delta))/np.maximum(.001,width-2.5),0.,1.)
            phase_delta+=weight*(goal/3.6-limits)
            phase_weight+=weight
        limits=limits+phase_delta/np.maximum(1.,phase_weight)
        # A confirmed front-limit failure is a live upper bound even during a
        # speed trial. A trial must not restore the grip the tyres just lost.
        # Quadratic profiles already fit these observations into their capacity.
        # Legacy profiles retain their explicit pointwise constraints.
        if profile.get('grip_limit_fit')!='parabolic':
            for speed,cap in profile.get('outside_grip_ceilings',{}).items():
                speed=float(speed)
                if speed<=0.:continue
                radius_limit=np.sqrt(max(.35,float(cap))*G/np.maximum(np.abs(curvature),1e-9))
                near=np.abs(limits-speed)<=10./3.6
                limits=np.where(near,np.minimum(limits,radius_limit),limits)
        if local_speed.get('collision_cuts'):
            mini=np.clip(np.searchsorted(gates,stations,side='right')-1,0,len(gates)-2)
            limits=limits+np.asarray(local_speed['collision_cuts'])[mini]/3.6
        requested=np.maximum(3.5,limits)
        limits=np.minimum(requested,np.minimum(contact,speed_grid[-1]))
        self._requested_corner_kmh=requested*3.6
        self._trial_delta_kmh=(requested-base_corner)*3.6
        corner_limits=limits.copy()
        brake_cap=braking_capacity(profile)
        def supported_rate(band):
            return brake_cap
        fraction=1.-(tune.grip_limit_margin or 0.)
        straight_cap=supported_rate('straight')*fraction
        loaded_cap=supported_rate('loaded')*fraction
        offsets=np.asarray([local_grip_offset(s,profile) for s in stations])*G
        n=len(limits)
        # Reaching the corner at its maximum lateral grip utilisation leaves
        # nearly no tyre force for simultaneous braking. Earlier code assumed
        # full braking capability even in these conditions, braking too late
        # on the repeating high-speed incident at ~1.7 km into the circuit.
        for _ in range(3 if route.closed else 1):
            changed=False
            for i in range(n-1 if route.closed else n-2,-1,-1):
                j=(i+1)%n
                v_next=float(limits[j])
                # With nonnegative deceleration the reachable speed is at least v_next.
                if limits[i]<=v_next:continue
                ds=(stations[j]-stations[i]) if j>i else route.length-stations[i]
                usable=float(clip(np.interp(v_next,speed_grid,flat_grip)+offsets[j],.35*G,MAX_GRIP_G*G))*probe*fraction
                # Reserve combined lateral/longitudinal tyre force. The next
                # road section's curvature matters for braking near turn-in.
                turn_k=max(abs(float(curvature[i])),abs(float(curvature[j])))
                lateral=v_next*v_next*turn_k
                residual=math.sqrt(max(0.,usable*usable-lateral*lateral))
                loaded=clip((lateral/usable-.35)/.30,0.,1.)
                decel=min(straight_cap+(loaded_cap-straight_cap)*loaded,max(.8,residual))
                if baseline_speeds is not None:
                    demonstrated_decel=max(0.,(baseline_speeds[i]**2-baseline_speeds[j]**2)/(2.*max(.01,ds)))
                    brake_ratio=brake_cap/(max(.3,reference_anna['braking_g'])*G)
                    decel=max(decel,demonstrated_decel*brake_ratio)
                reachable=math.sqrt(v_next*v_next+2.*decel*max(.01,ds))
                if reachable<limits[i]:
                    limits[i]=reachable
                    changed=True
            if not changed:break
        if tune.brake_margin>0.:
            limits=self.advance_braking(stations,limits,route.length,route.closed,tune.brake_margin)
        elif tune.brake_margin<0.:
            # Delay the approach ramp in travel time. Retain local curvature
            # limits and leave the acceleration side of each valley alone.
            s=stations
            curve=limits
            if route.closed:
                s=np.r_[stations-route.length,stations]
                curve=np.tile(limits,2)
            times=np.r_[0.,np.cumsum(2.*np.diff(s)/(curve[:-1]+curve[1:]))]
            past=np.interp(times[-n:]+tune.brake_margin,times,curve)
            falling=np.diff(curve,prepend=curve[0])[-n:]<0.
            limits=np.where(falling,np.minimum(corner_limits,np.maximum(limits,past)),limits)
        self._route_cache=(stations,limits,route.length,route.closed)
        if route.closed:
            self._forecast_stations=np.r_[stations,stations+route.length,2.*route.length]
            self._forecast_limits=np.r_[limits,limits,limits[0]]
            self._corner_limits=np.r_[corner_limits,corner_limits,corner_limits[0]]
            self._forecast_curvature=np.r_[curvature,curvature,curvature[0]]
            self._contact_limits=np.r_[contact,contact,contact[0]]
        else:
            self._forecast_stations=stations
            self._forecast_limits=limits
            self._corner_limits=corner_limits
            self._forecast_curvature=curvature
            self._contact_limits=contact
        self.cache_build_ms=(time.perf_counter_ns()-start)/1e6

    @staticmethod
    def advance_braking(stations,limits,length,closed,lead_seconds):
        """Look ahead in predicted travel time, preserving the corner speed at the apex."""
        count=len(stations)
        if closed:
            stations=np.r_[stations,stations+length,2.*length]
            limits=np.r_[limits,limits,limits[0]]
        mean_speed=(limits[:-1]+limits[1:])*.5
        times=np.r_[0.,np.cumsum(np.diff(stations)/mean_speed)]
        deadlines=times[:count]+lead_seconds
        advanced=np.interp(deadlines,times,limits)
        # Sliding minimum includes any apex between the current and future station.
        minima=deque()
        right=0
        for left,deadline in enumerate(deadlines):
            while minima and minima[0]<left:minima.popleft()
            while right<len(times) and times[right]<=deadline:
                while minima and limits[minima[-1]]>=limits[right]:minima.pop()
                minima.append(right)
                right+=1
            advanced[left]=min(advanced[left],limits[minima[0]])
        return advanced

    def _local_grip_limits(self,station,speed,profile,axis,speeds,corners,margin=0.):
        scale=min(self.front_grip_scale,self.rear_grip_scale)
        if scale==1.:return axis,speeds,corners
        # Use the current bend's evidence only through the live brake preview.
        # Anchor the far end to the route plan so a good corner cannot raise
        # the approach speed for an unseen corner beyond the preview.
        start=max(0,int(axis.searchsorted(station))-1)
        stop=int(axis.searchsorted(station+max(5.,speed*.8),side='right'))+1
        window=slice(start,stop)
        original_axis,original_speeds,original_corners=axis,speeds,corners
        axis=axis[window]
        speeds=speeds[window]
        corners=corners[window]
        if len(axis)<2:return original_axis,original_speeds,original_corners
        curvature=self._forecast_curvature[window]
        same_turn=np.logical_and.accumulate(curvature*self.grip_turn>0.)
        if not same_turn[0]:return original_axis,original_speeds,original_corners
        weight=np.clip((axis[-1]-axis)/max(2.5,axis[-1]-station),0.,1.)*same_turn
        local_corners=corners*np.sqrt(1.+(scale-1.)*weight)
        if scale>1. and self._contact_limits is not None:
            local_corners=np.minimum(local_corners,self._contact_limits[window])
        limits=np.where(speeds<corners-1e-6,np.minimum(speeds,local_corners),local_corners)
        # Preserve upstream braking reachability if a local limit changed.
        capacity=self.grip_g(speed,profile)*G*(1.-margin)
        brake=braking_capacity(profile)*(1.-margin)
        for i in range(len(axis)-2,-1,-1):
            supported=capacity*(1.+(scale-1.)*weight[i])
            lateral=limits[i+1]**2*max(abs(curvature[i]),abs(curvature[i+1]))
            decel=min(brake,max(.8,math.sqrt(max(0.,supported**2-lateral**2))))
            reachable=math.sqrt(limits[i+1]**2+2.*decel*(axis[i+1]-axis[i]))
            # Rework only the adjustment; keep the trained brake envelope as
            # the basis where a higher local limit is supported.
            if scale>=1.:
                reachable=max(reachable,speeds[i])
            else:
                nominal_lat=speeds[i+1]**2*max(abs(curvature[i]),abs(curvature[i+1]))
                nominal_decel=min(brake,max(.8,math.sqrt(max(0.,capacity**2-nominal_lat**2))))
                nominal=math.sqrt(speeds[i+1]**2+2.*nominal_decel*(axis[i+1]-axis[i]))
                reachable+=max(0.,speeds[i]-nominal)
            limits[i]=min(limits[i],reachable)
        result_speeds=original_speeds.copy()
        result_corners=original_corners.copy()
        result_speeds[window]=limits
        result_corners[window]=local_corners
        return original_axis,result_speeds,result_corners

    @staticmethod
    def envelope_key(route,profile,tune):
        return (id(route),getattr(route,'geometry_revision',0),id(profile),tune.high_margin,
                tune.brake_margin,tune.grip_limit_margin,tune.speed_adjustment)

    def prepare_envelope(self,route,profile,tune):
        self._build_speed_envelope(route,profile,tune)
        self._route_cache_key=self.envelope_key(route,profile,tune)
        # Prepare the lead on the worker, never rebuild full arrays per frame.
        self._lead_speed_curve(self._forecast_stations,self._forecast_limits,self._corner_limits)

    def _lead_speed_curve(self,axis,speeds,corners):
        """Use one consistent future reference for planning and pedal control.

        Advance by distance covered in 50 ms at the reference speed. This
        changes command timing, not geometry, reference evidence or grip.
        """
        cached=self._speed_lead_cache
        if cached is None or cached[0] is not axis or cached[1] is not speeds or cached[2] is not corners:
            stations,_,length,closed=self._route_cache
            query=axis+np.maximum(0.,speeds)*REFERENCE_SPEED_LEAD_S
            if closed:
                n=len(stations)
                lead=np.interp(query,axis[:n],speeds[:n],period=length)
                corner_lead=np.interp(query,axis[:n],corners[:n],period=length)
            else:
                lead=np.interp(query,axis,speeds)
                corner_lead=np.interp(query,axis,corners)
            cached=(axis,speeds,corners,lead,corner_lead)
            self._speed_lead_cache=cached
        return cached[3:]

    def adopt_envelope(self,prepared):
        # Published arrays are immutable. Transfer only the spatial plan;
        # pedal feedback, grip feedback and timing remain local to this drive.
        self._requested_corner_kmh=prepared._requested_corner_kmh
        self._trial_delta_kmh=prepared._trial_delta_kmh
        self._mini_percent_axis=prepared._mini_percent_axis
        self.baseline_mode=prepared.baseline_mode
        self._reconstruction=getattr(prepared,'_reconstruction',None)
        self._route_cache=prepared._route_cache
        self._route_cache_key=prepared._route_cache_key
        self._forecast_stations=prepared._forecast_stations
        self._forecast_limits=prepared._forecast_limits
        self._corner_limits=prepared._corner_limits
        self._probe_limits=prepared._probe_limits
        self._probe_corners=prepared._probe_corners
        self._forecast_curvature=prepared._forecast_curvature
        self._contact_limits=prepared._contact_limits
        self.cache_build_ms=prepared.cache_build_ms
        self._speed_lead_cache=prepared._speed_lead_cache

    def target_speed(self,route,fix,frame,profile,tune):
        # Identity changes only when loading another vehicle/profile;
        # brake timing changes trigger immediate rebuilds.
        key=self.envelope_key(route,profile,tune)
        if key!=self._route_cache_key or self._route_cache is None:
            self._build_speed_envelope(route,profile,tune)
            self._route_cache_key=key
        stations,limits,length,closed=self._route_cache
        station=(float(fix.s)%length) if closed else clip(fix.s,0.,length)
        self.pedal_station=station
        trial=profile.get('_mini_sector_speed_percent')
        self.mini_speed_base_percent=0. if profile.get('_promoted_speed_profile') else tune.speed_adjustment*100.
        self.mini_speed_revision=trial['revision'] if trial else 0
        if trial:
            mini=min(len(trial['percents'])-1,max(0,int(np.searchsorted(trial['gates'],station,side='right'))-1))
            self.mini_speed_percent=trial['percents'][mini]
            self.mini_speed_best_percent=trial['best_percents'][mini]
            self.mini_speed_effective_percent=float(np.interp(station,self._forecast_stations,self._mini_percent_axis))
        else:
            self.mini_speed_percent=self.mini_speed_best_percent=self.mini_speed_effective_percent=tune.speed_adjustment*100.
        raw=getattr(self,'_requested_corner_kmh',None)
        if raw is not None:
            i=min(len(stations)-1,int(station/2.5))
            j=(i+1)%len(stations) if closed else min(i+1,len(stations)-1)
            spacing=length-stations[i] if j<i else 2.5
            blend=(station-stations[i])/spacing
            self.requested_corner_kmh=float(raw[i]+blend*(raw[j]-raw[i]))*(1.+self.mini_speed_effective_percent/100.)
            delta=self._trial_delta_kmh
            self.trial_delta_kmh=float(delta[i]+blend*(delta[j]-delta[i]))
        axis=self._forecast_stations
        speeds=self._forecast_limits
        corners=getattr(self,'_corner_limits',speeds)
        if self.learning_push and self._probe_limits is not None:
            corner_weight=self.corner_probe/grip_trial_fraction(100.)
            cached=self._probe_blend
            if (cached is None or cached[0] is not speeds or cached[1] is not corners
                    or cached[2] is not self._probe_limits or cached[3] is not self._probe_corners
                    or cached[4]!=corner_weight):
                base=speeds**2
                blended_speeds=np.sqrt(base+corner_weight*(self._probe_limits**2-base))
                blended_corners=np.sqrt(corners**2+corner_weight*(self._probe_corners**2-corners**2))
                cached=(speeds,corners,self._probe_limits,self._probe_corners,
                        corner_weight,blended_speeds,blended_corners)
                self._probe_blend=cached
            speeds,corners=cached[5:]
        axis,speeds,corners=self._local_grip_limits(station,frame.speed_mps,profile,axis,speeds,corners,tune.grip_limit_margin or 0.)
        # Scale the completed plan once, after local grip feedback and before
        # every speed/pressure forecast. Do not scale learned grip or actuators.
        if tune.speed_adjustment and not trial:
            factor=1.+tune.speed_adjustment
            cached=self._speed_adjustment_cache
            if cached is None or cached[0] is not speeds or cached[1] is not corners or cached[2]!=factor:
                cached=(speeds,corners,factor,np.clip(speeds*factor,3.5,110.),
                        np.clip(corners*factor,3.5,110.))
                self._speed_adjustment_cache=cached
            speeds,corners=cached[3:]
        self.unled_target_kmh=float(np.interp(station,axis,speeds))*3.6
        speeds,corners=self._lead_speed_curve(axis,speeds,corners)
        self.ramp_path=(station,axis,speeds)
        self.trajectory.preview(station,axis,speeds,frame.speed_mps,profile,
                                tune.grip_limit_margin or 0.)
        v=float(np.interp(station,axis,speeds))
        end=station+max(0.,frame.speed_mps)*.40
        end_speed=float(np.interp(end,axis,speeds))
        left,right=axis.searchsorted((station,end))
        self.plan_floor=min(v,end_speed,float(np.min(speeds[left:right],initial=v)))
        # Demand is an acceleration in m/sÂ², obtained from the kinetic energy
        # to shed by each station. Allow one response interval to settle small
        # tracking errors instead of dividing by a nearly zero gate distance.
        speed=max(0.,frame.speed_mps)
        lag=clip(profile.get('Lag',.09),.02,.30)
        settle=max(1.,speed*max(2.*lag,.20))
        preview_demand=(speed**2-v**2)/(2.*settle)
        for i in range(left,right):
            preview_demand=max(preview_demand,(speed**2-speeds[i]**2)/(2.*max(settle,axis[i]-station)))
        preview_demand=max(preview_demand,(speed**2-end_speed**2)/(2.*max(settle,end-station)))
        response_end=min(float(axis[-1]),station+max(1.,speed*lag))
        onset_speed=float(np.interp(response_end,axis,speeds))
        response_right=axis.searchsorted(response_end)
        response_distance=max(.01,response_end-station)
        # Follow the reachable plan's acceleration, rather than starting a
        # second, gentle braking ramp across the whole 400 ms preview.
        # The same spatial derivative supplies acceleration pickup on exits.
        self.path_acceleration=(onset_speed**2-v**2)/(2.*response_distance)
        response_rate=self.path_acceleration
        for i in range(left,response_right):
            if speeds[i]<v:
                response_rate=min(response_rate,(speeds[i]**2-v**2)/(2.*max(.01,axis[i]-station)))
        feedback=(v**2-speed**2)/(2.*settle)
        demand=max(0.,-(response_rate+feedback))
        # A sudden lower limit must still get immediate braking if waiting
        # would require more than this car's full measured braking authority.
        capacity=braking_capacity(profile)
        if preview_demand>capacity:demand=max(demand,preview_demand)
        self.response_min_speed=min(v,onset_speed,float(np.min(speeds[left:response_right],initial=v)))
        after_response=float(np.interp(response_end+max(1.,speed/60.),axis,speeds))
        self.response_opening=(self.response_min_speed<v-.01 and after_response>=onset_speed-1e-6
                               and preview_demand<=capacity)
        self.throttle_target=v
        self.planned_decel=demand
        self.corner_brake_lead_s=0.
        # The preview uses actual speed in each kinetic-energy constraint.
        # Underspeed is already included in that remaining deceleration.
        self.spatial_decel=self.planned_decel
        self.exit_decel_needed=None
        if getattr(frame,'brake',0)>0 and frame.speed_mps>v:
            # Inspect two pedal forecast intervals to distinguish an opening
            # exit from an approach ramp or a second tightening bend.
            stop=axis.searchsorted(end+(end-station),side='right')
            first=axis.searchsorted(station,side='right')
            plan=speeds[first:stop]
            if len(plan)>=2 and plan[-1]>self.plan_floor+.45:
                # Brake timing can extend the minimum into a plateau.
                # Meet that target before the plateau ends, while respecting
                # the actual curvature limit at every intervening station.
                minimum=len(plan)-1-int(np.argmin(plan[::-1]))
                if (plan[minimum]<=v and np.all(np.diff(plan[:minimum+1])<=0.)
                        and np.all(np.diff(plan[minimum:])>=0.)
                        and frame.speed_mps<=np.interp(station,axis,corners)):
                    distance=axis[first:stop]-station
                    required=(frame.speed_mps**2-corners[first:stop]**2)/(2.*distance)
                    floor_rate=(frame.speed_mps**2-plan[minimum]**2)/(2.*distance[minimum])
                    self.exit_decel_needed=max(0.,floor_rate,float(required.max()))
        return max(3.5,min(110.,v))

    def _pedal_response(self,frame,continuous,dt,actual,target):
        """Match delivered pedals to the same 50 ms filter as measured acceleration.

        Anticipate one telemetry interval of command delivery. This does not
        move the reference curve or store a vehicle/grip calibration.
        """
        gas=clip(getattr(frame,'accel',0)/255.,0.,1.)
        brake=clip(getattr(frame,'brake',0)/255.,0.,1.)
        gear=getattr(frame,'gear',None)
        before=self._pedal_feedback
        trusted=continuous and before is not None and before[4]==gear
        if trusted:
            previous_gas,previous_brake,matched_gas,matched_brake,_=before
            response=1.-math.exp(-dt/.05)
            matched_gas+=((previous_gas+gas)*.5-matched_gas)*response
            matched_brake+=((previous_brake+brake)*.5-matched_brake)*response
        else:matched_gas,matched_brake=gas,brake
        self._pedal_feedback=(gas,brake,matched_gas,matched_brake,gear)
        self.pedal_response_throttle=matched_gas if trusted else None
        self.pedal_response_brake=matched_brake if trusted else None
        self.pedal_response_horizon_s=clip(dt,1./120.,.05) if continuous else 0.
        self.pedal_predicted_error=target-actual
        self.pedal_response_rate=self.path_acceleration
        if self.ramp_path is None or not continuous:return
        station,axis,limits=self.ramp_path
        horizon=self.pedal_response_horizon_s
        future=min(float(axis[-1]),station+actual*horizon+.5*self.actual_speed_rate*horizon*horizon)
        future=max(station,future)
        wanted=float(np.interp(future,axis,limits))
        predicted=max(0.,actual+self.actual_speed_rate*horizon)
        self.pedal_predicted_error=wanted-predicted
        end=min(float(axis[-1]),future+max(1.,predicted*max(dt,.025)))
        following=float(np.interp(end,axis,limits))
        if end>future:
            self.pedal_response_rate=(following**2-wanted**2)/(2.*(end-future))

    def pedals(self,actual_speed,target_speed,frame,profile,tune,now=None,plan_floor=None,exit_decel_needed=None,spatial_decel=None,tracking_error_m=None):
        if now is not None and self.last_sample_time is not None and not 0.<now-self.last_sample_time<=.15:
            self.braking.reset()
        actual=max(0.,float(actual_speed))
        dt=now-self.last_sample_time if now is not None and self.last_sample_time is not None else 0.
        continuous=0.<dt<=.15
        if continuous:
            raw_rate=clip((target_speed-self.last_target)/dt,-12.,12.)
            alpha=clip(dt/(.18+dt),.04,.35)
            self.target_speed_rate+=(raw_rate-self.target_speed_rate)*alpha
            # Speed loss can exceed 5 g in high-grip cars. A fixed 2 g clamp
            # hid that slowing from brake release and pressure feedback.
            speed_rate=(actual-self.last_actual)/dt
            response=1.-math.exp(-dt/.05)
            self.actual_speed_rate+=(speed_rate-self.actual_speed_rate)*response
        else:
            dt=1./60.
            self.target_speed_rate=0.
            self.actual_speed_rate=0.
        if self.path_acceleration is not None:
            self.target_speed_rate=self.path_acceleration
        self.last_actual=actual
        self.last_target=float(target_speed)
        self.last_sample_time=now
        self._pedal_response(frame,continuous,dt,actual,target_speed)
        response_rate=self.pedal_response_rate
        if spatial_decel is not None and response_rate is not None:
            # Track speed where this command takes effect, with feedforward
            # for the reference's required acceleration at that location.
            spatial_decel=max(0.,-response_rate-self.pedal_predicted_error/.20)
            capacity=braking_capacity(profile)
            if self.planned_decel>capacity:spatial_decel=max(spatial_decel,self.planned_decel)
            self.planned_decel=spatial_decel
            self.spatial_decel=spatial_decel
        # A decreasing limit ahead is a reason to release throttle BEFORE
        # actual speed has exceeded the instantaneous limit. Bounded to avoid
        # overreacting to an isolated curvature measurement.
        forecast=max(-4.5,min(0.,self.target_speed_rate*.40))
        if plan_floor is not None:
            forecast=max(forecast,min(0.,plan_floor-target_speed))
        self.forecast_target=float(target_speed)+forecast
        approach_error=self.forecast_target-actual
        # Credit measured slowing only against anticipatory braking. This
        # keeps overspeed braking available and avoids reapplying throttle
        # just because the previous brake command is still slowing the car.
        self.decel_credit=min(-forecast,max(0.,-self.actual_speed_rate*.40))
        brake_error=approach_error+self.decel_credit
        self.pedal_error=brake_error
        self.throttle_pickup_credit=0.
        throttle_error=approach_error
        throttle_deadband=.45
        pickup_ready=False
        if spatial_decel is not None and self.throttle_target is not None:
            throttle_error=self.pedal_predicted_error
            throttle_deadband=.15
            # Use the weaker of current body acceleration and filtered speed
            # decay. A stale braking transient must not predict extra slowing
            # after pressure has been released. Require sufficient slowing
            # for every constraint in the existing braking preview.
            coast_rate=max(min(0.,self.actual_speed_rate),min(0.,float(getattr(frame,'az',0.))))
            if (getattr(frame,'brake',0)<=5 and coast_rate<-.5
                    and self.planned_decel<=-coast_rate):
                lag=clip(profile.get('Lag',.09),.02,.30)
                self.throttle_pickup_credit=min(1.,-coast_rate*lag)
                throttle_error+=self.throttle_pickup_credit
                pickup_ready=throttle_error>=throttle_deadband
        gas_correction,brake_correction=correction_at(profile.get('_pedal_corrections'),getattr(self,'pedal_station',0.))
        self.learned_throttle_correction=gas_correction
        self.learned_brake_correction=0.
        plan=PedalPlan(actual,target_speed,self.actual_speed_rate,response_rate if response_rate is not None else self.target_speed_rate,self.forecast_target,
                       self.throttle_target,self.planned_decel,spatial_decel,exit_decel_needed,plan_floor,
                       brake_error,throttle_error,throttle_error>=throttle_deadband or (
                           response_rate is not None and response_rate>0.
                           and throttle_error>=-throttle_deadband) or (
                           (gas_correction>0. or (self.pedal_response_throttle or 0.)>.05)
                           and throttle_error>=-.15 and self.planned_decel<=.5
                           and (response_rate or 0.)>=-.5),
                       pickup_ready,continuous,dt,response_rate,
                       delivered_throttle=self.pedal_response_throttle,
                       brake_speed_rate=self.actual_speed_rate,delivered_brake=self.pedal_response_brake)
        request=self.braking.command(plan,frame,profile,self.logic.release)
        if self.pedal_state is not None and self.ramp_path is not None:
            measured=self.actual_speed_rate if continuous else float(frame.az)
            adjusted=self.ramp_forecast.brake_request(request or 0.,self.pedal_state,
                frame,profile,self.ramp_path,measured,dt,
                waiting_throttle=1. if plan.wants_throttle else 0.,continuous=continuous)
            # The preview can require additional pressure. It must not erase
            # the current reference-acceleration demand and wait for overspeed.
            if adjusted>0.:request=max(request or 0.,adjusted)
            elif request is not None and request>0.:pass
            elif request is not None:request=None if (self.path_acceleration or 0.)>=0. else 0.
            self.braking.full_brake_demand=bool(request is not None and request>=1.)
        # Learned pressure only acts in a braking phase. It cannot extend
        # braking along an opening exit or cancel urgent overspeed braking.
        braking_phase=request is not None or (self.path_acceleration or 0.)<-.5
        if braking_phase and brake_correction and (brake_correction<0. or actual-target_speed>=-.5):
            delta=brake_correction
            if delta<0. and actual-target_speed>2.:delta=0.
            before=request or 0.
            after=clip(before+delta,0.,1.)
            self.learned_brake_correction=after-before
            request=after if after>0. else None
        self.braking.full_brake_demand=bool(request is not None and request>=1.)
        throttle=self.traction.command(plan,frame,profile,tune,self.logic.pickup,
                                       tracking_error_m,enabled=request is None,station=getattr(self,'pedal_station',0.))
        self.learned_throttle_correction=self.traction.learned_correction
        brake=self.braking.apply_hold(request or 0.,actual,self.forecast_target)
        return (0. if brake>0. else throttle),brake


class ApexController:
    def __init__(self,steering_input_delay_s=None):
        self.steering=SteeringController(steering_input_delay_s);self.speed=SpeedPlanner()
    def reset(self):
        self.steering.reset()
        self.speed.reset()
    def step(self,frame,route,fix,profile,tune,now):
        steering_start=time.perf_counter_ns()
        heading=wrap(fix.tangent_rad-self.steering.world_course(frame))
        outward=-math.copysign(1.,fix.lateral_m)*math.sin(heading)*frame.speed_mps
        lead=.35
        if outward>0.:
            lead=1. if outward>1. and abs(self.steering.prev)<.98 else .70
        if self.steering.logic.peak_lead!=lead:
            self.steering.logic=DriveLogic(peak_lead=lead)
        steer,heading_err,yaw_rate=self.steering.decide(frame,fix,profile,tune,now,route)
        steering_end=time.perf_counter_ns()
        self.speed.observe_grip(frame,fix,heading_err,yaw_rate-self.steering.slip_rate,
                                self.steering.target_yaw_rate,profile,now)
        self.speed.update_learning_push(frame,fix,heading_err,steer,yaw_rate,
                                        self.steering.target_yaw_rate,tune,now,profile)
        target=self.speed.target_speed(route,fix,frame,profile,tune)
        planning_end=time.perf_counter_ns()
        # Positive lateral error is left of the line. Project signed offset
        # through the response interval to catch divergence on either side.
        horizon=.25+clip(profile.get('Lag',.09),.02,.30)
        projected=fix.lateral_m-frame.speed_mps*math.sin(heading_err)*horizon
        tracking_error=max(abs(fix.lateral_m),abs(projected))
        throttle,brake=self.speed.pedals(frame.speed_mps,target,frame,profile,tune,now,self.speed.plan_floor,self.speed.exit_decel_needed,self.speed.spatial_decel,tracking_error)
        pedals_end=time.perf_counter_ns()
        self.stage_timing=dict(steering_ms=(steering_end-steering_start)/1e6,
                               speed_planning_ms=(planning_end-steering_end)/1e6,
                               pedal_control_ms=(pedals_end-planning_end)/1e6)
        return Decision(steer,throttle,brake,target,1.-(tune.grip_limit_margin if tune.grip_limit_margin is not None else tune.lateral_margin),
                        fix.lateral_m,heading_err,'TRACK',f'grip-paced; yaw={yaw_rate:+.2f} rad/s')
