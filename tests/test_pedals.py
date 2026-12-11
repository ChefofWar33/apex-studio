from tests.support import APP
from dataclasses import replace
from types import SimpleNamespace as NS
import unittest
from apex_ai.v5_control import Tune,SpeedPlanner
from apex_ai.v5_control_types import PedalPlan
from apex_ai.v5_traction import TractionStrategy
from apex_ai.v5_braking import BrakingStrategy
from apex_ai.v5_live_response import braking_capacity

def fixture():
    profile={'Lag':.09,'Trc':.8,'anna_baseline':{'braking_g':2.}}
    frame=NS(accel=128,brake=0,gear=3,drivetrain=2,ax=0.,az=2.,speed_mps=30.,timestamp_ms=0,
             slip_angle_fl=.2,slip_angle_fr=.2,slip_angle_rl=.2,slip_angle_rr=.2,
             derived_wheel_slip={f'derived_slip_{w}':.02 for w in ('fl','fr','rl','rr')})
    plan=PedalPlan(30.,30.,2.,3.,30.,30.,0.,0.,None,30.,0.,0.,True,False,True,1/60.,3.,
                   delivered_throttle=.5,brake_speed_rate=2.,delivered_brake=0.)
    return frame,profile,plan

class PedalTests(unittest.TestCase):
    def test_rising_reference_requests_required_acceleration(self):
        frame,profile,plan=fixture()
        request=TractionStrategy().command(plan,frame,profile,Tune(),1.,.2,True)
        self.assertGreater(request,.5)
        lower=TractionStrategy().command(replace(plan,actual_speed_rate=4.),frame,profile,Tune(),1.,.2,True)
        self.assertLess(lower,request)

    def test_understeer_relief_keeps_final_authority(self):
        frame,profile,plan=fixture();frame.slip_angle_fl=frame.slip_angle_fr=1.3
        self.assertEqual(TractionStrategy().command(plan,frame,profile,Tune(),1.,.2,True),0.)

    def test_traction_control_keeps_final_authority(self):
        frame,profile,plan=fixture();frame.derived_wheel_slip={f'derived_slip_{w}':.6 for w in ('fl','fr','rl','rr')}
        strategy=TractionStrategy()
        for _ in range(20):request=strategy.command(plan,frame,profile,Tune(),1.,.2,True)
        self.assertGreater(strategy.traction_cut,0.);self.assertLess(request,strategy.throttle_request)

    def test_pressure_feedback_and_release(self):
        frame,profile,plan=fixture();strategy=BrakingStrategy()
        plan=replace(plan,actual_speed_rate=-6.,planned_decel=8.,spatial_decel=8.,wants_throttle=False,
                     delivered_throttle=0.,delivered_brake=.5)
        self.assertAlmostEqual(strategy.command(plan,frame,profile,1.),.5+2./braking_capacity(profile))
        self.assertLess(strategy.command(replace(plan,actual_speed_rate=-10.),frame,profile,1.),.5)
        self.assertIsNone(strategy.command(replace(plan,spatial_decel=0.),frame,profile,1.))
        self.assertEqual(strategy.command(replace(plan,spatial_decel=3*braking_capacity(profile)),frame,profile,1.),1.)

    def test_gear_change_and_reset_discard_response_window(self):
        frame,_,_=fixture();p=SpeedPlanner();p.path_acceleration=0.
        p._pedal_response(frame,False,1/60.,30.,30.);self.assertIsNone(p.pedal_response_throttle)
        frame.accel=255;p._pedal_response(frame,True,1/60.,30.,30.)
        self.assertGreater(p.pedal_response_throttle,.5)
        frame.gear=4;p._pedal_response(frame,True,1/60.,30.,30.)
        self.assertIsNone(p.pedal_response_throttle);p.reset();self.assertIsNone(p._pedal_feedback)

if __name__=='__main__':unittest.main()
