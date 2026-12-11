"""Geometry supplies a rotation goal; one closed-loop servo supplies steering."""
from collections import deque
import math
import statistics

from .v5_control_types import G, clip, DriveLogic
from .v5_track import wrap


class SteeringController:
    """World CCW yaw is positive; gamepad steering has the opposite sign."""

    def __init__(self,input_delay_s=None):
        self.input_delay_s=input_delay_s
        self.logic=DriveLogic()
        self.reset()

    def reset(self):
        self.prev=0.;self.last_time=None;self.last_course=None
        self.last_yaw_rate=0.;self.yaw_accel=0.
        self.last_slip_angle=None;self.slip_rate=0.
        self.rotation_slip_rate=0.
        self.previous_rear_slip=None;self.previous_rear_slip_tick=None
        self.response_rear_growth=0.
        self.rotation_goal=0.;self.rotation_error=0.;self.rotation_predicted=0.
        self.rotation_integral=0.;self.rotation_response=3.;self.rotation_rear_weight=0.
        self.rotation_projected_offset=0.;self.rotation_projected_heading=0.
        self.rotation_prediction_horizon=0.
        self.rotation_anticipation=0.
        self._response_samples=deque(maxlen=9)
        # Keep recorded diagnostics readable across the controller transition.
        self.preview_m=0.;self.long_preview_m=0.;self.target_yaw_rate=0.
        self.feedback_steer=0.;self.long_preview_steer=0.;self.linked_bend_yaw=0.
        self.preview_yaw_reduction=0.;self.initial_steering_response=.7
        self.crossing_station=None;self.crossing_angle=None;self.crossing_steer=0.
        self.crossing_yaw_build=0.;self.response_check='tracking';self.response_yaw_gap=0.
        self.inside_steer_release=0.;self.oversteer_weight=0.;self.oversteer_steer=0.
        self.rotation_gap_mean=None;self.rotation_gap_steer=0.;self.tracking_trim=0.
        self.rotation_trim=0.;self.peak_steer=0.

    @staticmethod
    def world_course(frame):
        bearing=math.pi*.5-float(frame.yaw)
        lateral=float(frame.vel_x);forward=float(frame.vel_z)
        if math.hypot(lateral,forward)>1.5 and forward>0.:
            bearing-=math.atan2(lateral,forward)
        return wrap(bearing)

    def update_slip_rate(self,frame,now,lag):
        elapsed=now-self.last_time if self.last_time is not None else 0.
        angle=math.atan2(frame.vel_x,frame.vel_z) if frame.vel_z>1.5 else None
        if angle is None or self.last_slip_angle is None or not 0.<elapsed<=.15:
            self.slip_rate=0.;self.rotation_slip_rate=0.
        else:
            measured=wrap(angle-self.last_slip_angle)/elapsed
            fraction=-math.expm1(-elapsed/lag)
            # Preserve the existing course-rate evidence used by the speed
            # planner. Steering's disturbance estimate is independent of it.
            self.slip_rate+=fraction*(clip(measured,-5.,5.)-self.slip_rate)
            if getattr(frame,'az',None) is not None:
                # Both estimates measure the SAME sideslip-rate disturbance.
                # Acceleration in the rotating vehicle frame supplies an
                # independent measurement, avoiding dependence on the noisy
                # difference of two successive velocity angles alone.
                vx=frame.vel_x;vz=frame.vel_z;vy=getattr(frame,'vel_y',0.)
                vertical=vy*(vz*getattr(frame,'angvel_z',0.)+vx*getattr(frame,'angvel_x',0.))
                inertial=-frame.angvel_y+(vz*frame.ax-vx*frame.az+vertical)/(vx*vx+vz*vz)
                if math.isfinite(inertial):measured=.5*(measured+inertial)
            measured=clip(measured,-5.,5.)
            self.rotation_slip_rate+=fraction*(measured-self.rotation_slip_rate)
        self.last_slip_angle=angle

    @staticmethod
    def preview_mean_curvature(samples,fraction):
        """Mean of the existing three-interval preview up to the arrival point."""
        fraction=clip(fraction,0.,1.)
        if fraction<1e-8:return samples[0]
        area=0.
        for i in range(3):
            span=clip(fraction-i/3.,0.,1./3.)
            end=samples[i]+(samples[i+1]-samples[i])*span*3.
            area+=.5*(samples[i]+end)*span
        return area/fraction

    def rotation_command(self,frame,goal,yaw_rate,now,lag,rear_weight):
        """One signed PI loop, with delay preview and saturation anti-windup.

        The applied input is evidence for the conversion estimate, never the
        starting point for a separate slip-recovery output. No mode owns or
        retains countersteer; the current rotation error is evaluated every frame.
        """
        elapsed=now-self.last_time if self.last_time is not None else 0.
        continuous=0.<elapsed<=.15
        dt=clip(elapsed,.004,.06) if continuous else 1./60.
        if continuous:
            acceleration=clip((yaw_rate-self.last_yaw_rate)/elapsed,-30.,30.)
            self.yaw_accel+=(-math.expm1(-elapsed/.03))*(acceleration-self.yaw_accel)
        else:
            self.yaw_accel=0.;self.rotation_integral=0.
        observed=-clip(float(getattr(frame,'steer',0))/127.,-1.,1.)
        delay=clip(self.input_delay_s if self.input_delay_s is not None else .02,0.,.12)
        # Account for rotation still building before estimating authority.
        # A transient low ratio during turn-in is not weak steering authority:
        # dividing the feedback gains by it makes the arriving rotation hunt.
        old_response=self.rotation_response
        supported=yaw_rate+lag*self.yaw_accel
        if (continuous and abs(observed)>=.08 and observed*yaw_rate>0.
                and observed*supported>0. and frame.speed_mps>1.5):
            self._response_samples.append(clip(abs(supported/observed),.18,3.))
            candidate=statistics.median(self._response_samples)
            settled=abs(self.yaw_accel)*lag<=max(.025,.15*abs(yaw_rate))
            if candidate>=old_response or settled:
                # Filter the conversion estimate, never the steering output.
                # Weaker authority (higher feedback gain) needs settled yaw;
                # stronger measured authority can reduce gain during turn-in.
                fraction=-math.expm1(-dt/max(.1,2.*(lag+delay)))
                self.rotation_response=math.exp(math.log(old_response)+fraction*math.log(candidate/old_response))
        response=self.rotation_response
        # Compare the goal with rotation arriving when this command reaches
        # the car, rather than continuing to add steering through that delay.
        lead=clip(self.yaw_accel*min(delay,.04),-max(.1,.5*abs(yaw_rate)),max(.1,.5*abs(yaw_rate)))
        predicted=yaw_rate+lead
        error=goal-predicted
        # PI holds the working steering in its integral. Curvature never
        # contributes another output, and changing the response estimate is
        # bumpless rather than dividing feedforward by a transient ratio.
        self.rotation_integral=clip(self.rotation_integral+.7*error*(1./old_response-1./response),-1.,1.)
        proportional=.7*error/response
        if abs(goal)>.03 and goal*yaw_rate<=0. and goal*(proportional+self.rotation_integral)<0.:
            # Only measured wrong-way rotation can invalidate the stored
            # bias. A forecast crossing zero must not discard working
            # countersteer. Remove just the bias that would steer farther
            # away, rather than resetting it and kicking the output.
            self.rotation_integral=clip(-proportional,-1.,1.)
        raw=proportional+self.rotation_integral
        increment=error*dt/(response*max(.08,lag,4.*delay))
        if abs(raw)<1. or raw*increment<0.:
            self.rotation_integral=clip(self.rotation_integral+increment,-1.,1.)
        world=clip(proportional+self.rotation_integral,-1.,1.)
        self.rotation_goal=goal;self.rotation_error=goal-yaw_rate
        self.rotation_predicted=predicted;self.response_yaw_gap=goal-yaw_rate
        self.crossing_yaw_build=lead;self.initial_steering_response=response
        self.tracking_trim=-self.rotation_integral
        self.long_preview_steer=0.
        self.rotation_trim=-proportional
        self.response_check=('rotation_met' if abs(error)<=.03 else
                             'more_rotation' if goal*error>0. else 'excess_rotation')
        return -world

    def decide(self,frame,fix,profile,tune,now,route=None):
        speed=max(0.,float(frame.speed_mps))
        course=self.world_course(frame)
        # AngVelY is Forza's change of game yaw. A mathematical world heading
        # of pi/2-yaw changes with the OPPOSITE sign. Direct gyro avoids
        # noisy differentiation of the velocity-derived course/sideslip.
        yaw_rate=clip(-float(frame.angvel_y),-5.,5.)
        # Anticipate the approaching tangent rather than waiting until the
        # car is already rotating inside the corner. Keep preview bounded so
        # the exact reference-line feedback remains the primary authority.
        # Average the curvature arriving through the response interval to
        # reject isolated geometric kinks.
        lag=clip(profile.get('Lag',.09),.02,.30)
        self.update_slip_rate(frame,now,lag)
        # With calibrated output, preview only through the car's response
        # and the measured command-to-telemetry delay.
        preview_time=lag+(.12 if self.input_delay_s is None else self.input_delay_s)
        preview_m=0.
        preview_curvatures=(fix.curvature,)*4
        self.long_preview_m=0.
        near_curvature=fix.curvature
        future_curvature=fix.curvature
        peak_curvature=abs(fix.curvature)
        self.linked_bend_yaw=0.
        if route is not None and hasattr(route,'at'):
            self.long_preview_m=clip(speed*preview_time,1. if self.input_delay_s is not None else 2.,17.)
            # Track the next metre locally; use the original adaptive horizon
            # for curvature feedforward. Open routes stop at the finish.
            preview_m=1. if getattr(route,'closed',True) else clip(route.length-fix.s,0.,1.)
            near_curvature=.5*(fix.curvature+route.at(fix.s+preview_m).curvature)
            c1=route.at(fix.s+self.long_preview_m/3.).curvature
            c2=route.at(fix.s+2.*self.long_preview_m/3.).curvature
            c3=route.at(fix.s+self.long_preview_m).curvature
            peak_curvature=max(peak_curvature,abs(near_curvature))
            future_curvature=.45*c1+.35*c2+.20*c3
            preview_curvatures=(fix.curvature,c1,c2,c3)
        target_yaw=speed*(.48*fix.curvature+.52*future_curvature)
        if preview_m and speed>38. and abs(frame.ax)>.5*G:
            # Preview the measured response interval for reversing yaw.
            # Confirm the opposite bend at two stations within that window.
            carried=min(abs(frame.ax),abs(yaw_rate)*speed)/G
            reversal_time=2.*lag+.12 if self.input_delay_s is None else preview_time
            window=speed*reversal_time
            if carried>.5 and window>self.long_preview_m and (getattr(route,'closed',True) or fix.s+window<route.length):
                middle=route.at(fix.s+.5*(self.long_preview_m+window)).curvature
                end_curve=route.at(fix.s+window).curvature
                if middle*end_curve>0. and middle*yaw_rate<0.:
                    next_curve=math.copysign(min(abs(middle),abs(end_curve)),middle)
                    load=min(carried,abs(next_curve)*speed**2/G)
                    weight=.60*clip((load-.5)/.30,0.,1.)*clip((speed-38.)/12.,0.,1.)
                    next_yaw=speed*next_curve
                    if (next_yaw-target_yaw)*next_yaw>0.:
                        self.linked_bend_yaw=weight*(next_yaw-target_yaw)
                        target_yaw+=self.linked_bend_yaw
        heading_err=wrap(fix.tangent_rad-course)
        if getattr(frame,'brake',0)>0 and fix.curvature*future_curvature<0.:
            # In a braking-zone change of direction, the next bend can cancel
            # the steering needed to finish following the current tangent.
            direction=math.copysign(1.,fix.curvature)
            local_yaw=speed*fix.curvature
            heading_deficit=max(0.,direction*heading_err)/lag
            if local_yaw:
                unmet=clip(1.-yaw_rate/local_yaw,0.,1.)
                preview_loss=direction*(local_yaw-target_yaw)
                target_yaw+=direction*unmet*min(preview_loss,heading_deficit)
        near_yaw=speed*near_curvature
        lateral_speed=-speed*math.sin(heading_err)
        kline=clip(2.0+.7*float(profile.get('Rsp',.6)),1.2,4.8)
        preview_increment=target_yaw-near_yaw
        self.preview_yaw_reduction=0.
        if speed>1.5 and fix.lateral_m*lateral_speed>0. and preview_increment*fix.lateral_m>0.:
            # A future bend can ask for rotation toward the side we are
            # already drifting onto. Trim only the incremental preview yaw.
            horizon=lag+.5/kline
            # While braking, reserve some yaw to recover the offset already
            # accumulated. Fade the reserve as outward travel approaches zero.
            braking=clip(getattr(frame,'brake',0)/255.,0.,1.)
            recovery_angle=math.atan2(kline*abs(fix.lateral_m),speed+3.)
            correction_angle=abs(heading_err)+braking*min(abs(heading_err),recovery_angle)
            correction=min(correction_angle/horizon,abs(fix.lateral_m)/(speed*horizon*horizon))
            self.preview_yaw_reduction=math.copysign(min(abs(preview_increment),correction),preview_increment)
            target_yaw-=self.preview_yaw_reduction
        # Geometry is retained separately for pedal/planner consumers. The
        # steering goal also includes heading and cross-track recovery.
        self.preview_m=preview_m;self.target_yaw_rate=target_yaw
        horizon=lag+(self.input_delay_s if self.input_delay_s is not None else .02)
        if self.long_preview_m and speed>1.5:
            horizon=min(horizon,self.long_preview_m/speed)
            if not getattr(route,'closed',True):horizon=min(horizon,max(0.,route.length-fix.s)/speed)
        fraction=(speed*horizon/self.long_preview_m if self.long_preview_m else 0.)
        mean_path_curvature=self.preview_mean_curvature(preview_curvatures,fraction)
        self.rotation_prediction_horizon=horizon
        course_rate=yaw_rate-self.rotation_slip_rate
        heading_rate=speed*mean_path_curvature-course_rate
        projected_heading=wrap(heading_err+heading_rate*horizon)
        # Integrate cross-track velocity through the response interval. Keep
        # its signed value after a forecast crossing so the goal can arrest
        # an overshoot before the car has already crossed the line.
        projected_offset=fix.lateral_m-.5*speed*horizon*(math.sin(heading_err)+math.sin(projected_heading))
        self.rotation_projected_offset=projected_offset
        self.rotation_projected_heading=projected_heading
        rear=.5*(abs(frame.slip_angle_rl)+abs(frame.slip_angle_rr))
        tick=frame.timestamp_ms
        rear_elapsed=((tick-self.previous_rear_slip_tick)&0xffffffff)/1000. if self.previous_rear_slip_tick is not None else 0.
        self.response_rear_growth=0.
        if self.previous_rear_slip is not None and .005<=rear_elapsed<=.060:
            self.response_rear_growth=(rear-self.previous_rear_slip)/rear_elapsed
        self.previous_rear_slip=rear;self.previous_rear_slip_tick=tick
        projected_rear=rear+min(.24,.10*max(0.,self.response_rear_growth))
        signed_rear=.5*(frame.slip_angle_rl+frame.slip_angle_rr)
        direction=math.copysign(1.,-signed_rear) if signed_rear else 0.
        growing=clip(direction*self.rotation_slip_rate/.15,0.,1.) if direction*yaw_rate>0. else 0.
        weight=clip((projected_rear-.30)/.70,0.,1.)*growing
        self.rotation_rear_weight=weight
        # Rear slip changes the rotation goal, not a second steering output.
        # Cross-track correction remains in the goal throughout recovery.
        approach=math.atan2(kline*projected_offset,speed+3.)
        heading_time=max(.35,lag+1./kline)
        beta=math.atan2(frame.vel_x,frame.vel_z) if frame.vel_z>1.5 else 0.
        # Use observed body slip. Rear recovery is already changing its rate;
        # extending that rate through the whole interval can over-unwind.
        heading_goal=wrap(projected_heading-approach-weight*beta)
        # Give the visible curve ahead more weight in steering's geometry
        # goal: 77% preview / 23% current instead of 52% / 48%. This builds
        # rotation sooner on entry and unwinds sooner as a bend opens, with
        # no extra gain on constant-radius corners or straight-line recovery.
        anticipation=.25*speed*(future_curvature-fix.curvature)
        if (anticipation*self.preview_yaw_reduction>0. or
                getattr(frame,'brake',0)>0 and fix.curvature*future_curvature<0.):
            anticipation=0.
        self.rotation_anticipation=(1.-weight)*anticipation
        steering_yaw=target_yaw+self.rotation_anticipation
        goal=clip(steering_yaw+heading_goal/heading_time+(1.-weight)*self.rotation_slip_rate,-5.,5.)
        actual_yaw=-float(frame.angvel_y)
        steering=self.rotation_command(frame,goal,actual_yaw,now,lag,weight)
        self.prev=steering;self.last_course=course;self.last_time=now;self.last_yaw_rate=actual_yaw
        self.feedback_steer=steering
        return steering,heading_err,yaw_rate
