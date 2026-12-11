"""Throttle pickup, lateral understeer lift and driven-wheel traction control."""
import math
from .v5_control_types import G,clip
from .v5_slip_regulator import SlipRegulator
from .v5_pedal_learning import correction_at


UNDERSTEER_FRONT_SLIP_TARGET = 1.10
RECOVERY_LOOKAHEAD_S = .050
RECOVERY_MAX_FRONT_SLIP = 1.15
RECOVERY_MAX_THROTTLE_FRACTION = .50
DRIVEN_SLIP_TARGET = .15
AWD_SLIP_TARGET = .15


class TractionStrategy:
    def __init__(self):
        self.reset()

    def reset(self):
        self._reset_wheelspin()
        self.slip_ready=False
        self.slip_status='unavailable'
        self.speed_error_throttle=0.
        self.understeer_lift=False
        self._previous_front_slip=None
        self._previous_slip_tick=None
        self._previous_slip_fall=0.

    def _reset_wheelspin(self):
        self._wheelspin_control=SlipRegulator()
        self.traction_ceiling=1.
        self._traction_gear=None
        self._supported_throttle=0.
        self._stable_traction_s=0.
        self._previous_driven_slip=None

    def _wheelspin_ceiling(self,frame,dt):
        control=self._wheelspin_control
        self.traction_ceiling=control.update(
            self.driven_slip,self.slip_target,self.throttle_request,
            getattr(frame,'accel',0)/255.,dt,
            can_recover=not self.understeer_lift and getattr(frame,'brake',0)<=5,
            identity=getattr(frame,'gear',None))
        self._traction_gear=control.identity
        self._supported_throttle=control.supported
        self._stable_traction_s=control.stable_s
        self._previous_driven_slip=control.previous_slip

    def _understeer_throttle_fraction(self,frame,plan,enabled):
        front=self.front_lateral_slip
        tick=getattr(frame,'timestamp_ms',None)
        elapsed=((tick-self._previous_slip_tick)&0xffffffff)/1000. if (
            tick is not None and self._previous_slip_tick is not None) else 0.
        valid=(enabled and math.isfinite(front) and self.rear_lateral_slip<1.
               and plan.wants_throttle and getattr(frame,'brake',0)<=5)
        fall=0.
        if valid and plan.continuous and 0.<elapsed<=.030 and self._previous_front_slip is not None:
            fall=max(0.,(self._previous_front_slip-front)/elapsed)
        rate=min(fall,self._previous_slip_fall)
        self._previous_front_slip=front if valid else None
        self._previous_slip_tick=tick if valid else None
        self._previous_slip_fall=fall
        if not self.understeer_lift:
            return 1.
        if rate<=0. or front>RECOVERY_MAX_FRONT_SLIP:
            return 0.
        time_to_target=(front-UNDERSTEER_FRONT_SLIP_TARGET)/rate
        return RECOVERY_MAX_THROTTLE_FRACTION*clip(1.-time_to_target/RECOVERY_LOOKAHEAD_S,0.,1.)

    def command(self,plan,frame,profile,tune,pickup_gain,tracking_error_m,enabled,station=0.):
        """Apply understeer relief after normal throttle and wheelspin control."""
        self.front_lateral_slip=(abs(getattr(frame,'slip_angle_fl',math.nan))+
                                 abs(getattr(frame,'slip_angle_fr',math.nan)))*.5
        self.rear_lateral_slip=(abs(getattr(frame,'slip_angle_rl',math.nan))+
                                abs(getattr(frame,'slip_angle_rr',math.nan)))*.5
        self.understeer_lift=(UNDERSTEER_FRONT_SLIP_TARGET < self.front_lateral_slip < math.inf
                              and self.rear_lateral_slip < 1.)
        understeer_fraction=self._understeer_throttle_fraction(frame,plan,enabled)
        if not plan.continuous:self._reset_wheelspin()
        if (not plan.continuous or not enabled or not plan.wants_throttle
                or getattr(frame,'brake',0)>5):
            self.speed_error_throttle=0.
        actual=plan.actual
        dt=plan.dt
        self.pickup_trim=0.
        self.throttle_request=0.
        self.learned_correction=0.
        self.line_pickup_throttle=0.
        self.traction_cut=0.
        self.understeer_throttle_cut=0.
        wheels={0:('fl','fr'),1:('rl','rr')}.get(getattr(frame,'drivetrain',None),('fl','fr','rl','rr'))
        # The driver supplies the same per-frame radius-derived measurement
        # used by the live map and saved log, before any pedal is calculated.
        # Missing calibration is not zero slip and never falls back to the
        # differently scaled native TireSlipRatio signal.
        measured=getattr(frame,'derived_wheel_slip',None) or {}
        values=tuple(measured.get('derived_slip_'+wheel) for wheel in wheels)
        self.slip_ready=all(isinstance(v,(int,float)) and math.isfinite(v) for v in values)
        self.slip_status='ready' if self.slip_ready else measured.get('derived_slip_status','unavailable')
        if not self.slip_ready and self.slip_status in ('ready','partial'):
            self.slip_status='missing_driven_wheel'
        self.driven_slip=max(0.,*values) if self.slip_ready else 0.
        # Physical wheel overspeed: .15 means 15% faster than ground speed.
        # Apply the same allowance to every drivetrain, independent of reference lap.
        awd=getattr(frame,'drivetrain',None)==2
        self.slip_target=(AWD_SLIP_TARGET if awd else DRIVEN_SLIP_TARGET)-.03*tune.traction_margin
        if enabled and plan.wants_throttle:
            # The baseline sets demand. Wheelspin feedback governs delivery.
            lateral=clip(abs(frame.ax)/G,0.,1.)
            gain=1.+.5*max(0.,-tune.traction_margin)
            lag=clip(profile.get('Lag',.09),.02,.30)
            rising=max(0.,plan.target_speed_rate-max(0.,plan.actual_speed_rate))
            self.slip_target-=.018*tune.lateral_margin*lateral
            slip_reserve=clip((self.slip_target-self.driven_slip)/self.slip_target,0.,1.) if self.slip_ready else 0.
            self.pickup_trim=pickup_gain*min(1.,rising*lag)*slip_reserve
            limit=min(1.-max(0.,tune.traction_margin),1.-max(0.,tune.lateral_margin)*lateral)
            # Supply the acceleration already requested by the spatial plan;
            # don't wait for a speed deficit to build after every brake release.
            # This is pedal demand only. The existing wheelspin and understeer
            # feedback below retains final authority over delivery.
            path_rate=max(0.,getattr(plan,'path_acceleration',None) or 0.)
            acceleration_lead=path_rate*(.60+lag)
            self.throttle_request=clip((.22+.19*(plan.throttle_error+self.pickup_trim+acceleration_lead))*gain,0.,limit)
            if (tracking_error_m is not None and tracking_error_m<1.5 and plan.continuous
                    and plan.throttle_target is not None and plan.planned_decel<=.5
                    and getattr(frame,'brake',255)<=5):
                # Respond to measured acceleration without a learned capacity cap.
                needed=max(0.,path_rate+plan.throttle_error/(.60+lag))
                shortfall=max(0.,needed-max(0.,plan.actual_speed_rate,frame.az))
                tracking=clip((1.5-tracking_error_m)/.75,0.,1.)
                extra=.20*clip(shortfall/max(.25*G,needed),0.,1.)*tracking*slip_reserve
                self.line_pickup_throttle=min(extra,limit-self.throttle_request)
                self.throttle_request+=self.line_pickup_throttle
                delivered=getattr(plan,'delivered_throttle',None)
                delivered_brake=getattr(plan,'delivered_brake',None)
                if (delivered is not None and delivered>.02 and delivered_brake is not None
                        and delivered_brake<.02 and self.slip_ready and self.traction_ceiling>=.999
                        and self.driven_slip<self.slip_target and not self.understeer_lift
                        and plan.actual_speed_rate>=-.5):
                    capacity=max(.2*G,float(profile.get('Trc',.8))*G)
                    response_request=clip(delivered+(needed-plan.actual_speed_rate)/capacity,0.,limit)
                    self.line_pickup_throttle=max(0.,response_request-self.throttle_request)
                    self.throttle_request=response_request
            if plan.planned_decel<=.5:
                # A flat or briefly falling reference-speed curve must not
                # remove acceleration demand while we are still underspeed.
                # Taper over a speed-scaled band and the speed already gained
                # during one response interval, using live acceleration only.
                target=plan.throttle_target if plan.throttle_target is not None else plan.target_speed
                gap=max(0.,target-actual)
                band=max(.5,.02*target,max(0.,plan.actual_speed_rate)*(lag+dt))
                fraction=clip(gap/band,0.,1.)
                floor=limit*fraction*fraction*(3.-2.*fraction)
                self.throttle_request=max(self.throttle_request,floor)
            # Integrate persistent underspeed only while tracking and delivering
            # unrestricted power. At full output, freeze positive accumulation
            # but retain the correction already earned. Allow negative error to
            # unwind it even while saturated.
            if not self.slip_ready or self.driven_slip>=self.slip_target or self.traction_ceiling<.999:
                self.speed_error_throttle=0.
            elif (plan.continuous and tracking_error_m is not None and tracking_error_m<1.5
                    and getattr(frame,'brake',0)<=5):
                increment=.12*plan.throttle_error*dt
                saturated=self.throttle_request+self.speed_error_throttle>=limit
                if not self.understeer_lift and (increment<0. or not saturated):
                    self.speed_error_throttle+=increment
                self.speed_error_throttle=clip(self.speed_error_throttle,0.,limit)
            else:
                self.speed_error_throttle=0.
            self.throttle_request=clip(self.throttle_request+self.speed_error_throttle,0.,limit)
            # Feedforward learning changes requested power only. Wheelspin
            # and understeer relief retain final authority over this request.
            correction,_=correction_at(profile.get('_pedal_corrections'),
                                       station)
            before=self.throttle_request
            self.throttle_request=clip(before+correction,0.,limit)
            self.learned_correction=self.throttle_request-before
            if self.slip_ready:
                self._wheelspin_ceiling(frame,dt)
            else:
                # Preserve the last ceiling without using stale slope/support
                # evidence to cut or rebuild while the measurement is absent.
                self._wheelspin_control.previous_slip=None
                self._wheelspin_control.stable_s=0.
                self._wheelspin_control.supported=0.
                self._previous_driven_slip=None
                self._stable_traction_s=0.
                self._supported_throttle=0.
                if self.slip_status in ('low_speed','not_forward','car_mismatch'):
                    self._reset_wheelspin()
            delivered=min(self.throttle_request,self.traction_ceiling)
            self.traction_cut=self.throttle_request-delivered
            if self.understeer_lift:
                self.understeer_throttle_cut=delivered*(1.-understeer_fraction)
                return delivered*understeer_fraction
            return delivered
        self._reset_wheelspin()
        return 0.
