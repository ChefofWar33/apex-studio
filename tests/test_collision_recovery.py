from tests.support import APP
from copy import deepcopy
from types import SimpleNamespace as NS
import json
import unittest
import numpy as np
from apex_ai.v5_mini_speed_learning import MiniSectorSpeedLearning,LOW
from apex_ai.v5_control import SpeedPlanner

GATES=[0.,100.,200.,300.,400.,500.,600.]
QUALITY={i:dict(max_error_m=.5,longest_limit_excess_ms=0.) for i in range(1,7)}

def fixture():
    t=MiniSectorSpeedLearning('synthetic',GATES,8.)
    t._remember([80]*6,[1000]*6,QUALITY,1,'clean')
    for state in t.states:state.update(current=81,step=1)
    return t

def observed(t):return {i+1:{s['current']} for i,s in enumerate(t.states)}

class CollisionTests(unittest.TestCase):
    def test_repeat_impacts_reduce_instead_of_oscillating(self):
        t=fixture();before=t.memory.snapshot(True);last=81
        for lap in range(2,24):
            t.completed_lap({i:500 for i in range(1,7)},observed(t),eligible={1,5,6},incidents={3},
                            record_id=str(lap),lap=lap,quality=QUALITY)
            state=t.states[2]
            self.assertLessEqual(state['current'],last)
            if last>LOW:self.assertLess(state['current'],last)
            self.assertEqual(state['current'],state['collision_cap']);last=state['current']
        self.assertEqual(t.benchmark['record_id'],'clean')
        self.assertEqual(t.memory.snapshot(True),before)
        self.assertTrue(all(t.states[i]['collision_cap'] is None for i in (0,1,3,4,5)))

    def test_three_clean_passes_before_small_retry(self):
        t=fixture();t.collision_backoff(3,2,'hit');held=t.states[2]['current']
        for lap in (3,4,5):
            t.completed_lap({i:1000 for i in range(1,7)},observed(t),record_id=str(lap),lap=lap,quality=QUALITY)
            if lap<5:self.assertEqual(t.states[2]['current'],held)
        self.assertGreater(t.states[2]['current'],held)
        self.assertLessEqual(t.states[2]['current'],held+5)

    def test_same_lap_backoff_once_and_cold_load(self):
        t=fixture();t.collision_backoff(3,2,'hit');before=t.snapshot(persist=True)
        self.assertFalse(t.collision_backoff(3,2,'hit'))
        self.assertEqual(t.snapshot(persist=True),before)
        copy=MiniSectorSpeedLearning(t.key,GATES,8.,json.loads(json.dumps(before)))
        self.assertEqual(copy.snapshot(persist=True),before)

    def test_disabled_learning_preserves_recovery(self):
        t=fixture();t.collision_backoff(3,2,'hit');before=t.snapshot(persist=True)
        self.assertFalse(t.completed_lap({}, {},enabled=False))
        self.assertEqual(t.snapshot(persist=True),before)
        self.assertEqual(t.snapshot(enabled=False)['collision_limits_percent'],[None]*6)

    def test_baseline_promotion_preserves_absolute_recovery_limit(self):
        t=fixture();t.vehicle='car';t.fastest_lap_ms=10000;t.reference_speeds=([0.,600.],[30.,30.])
        t.collision_backoff(3,2,'hit');allowed=30.*(1.+t.states[2]['collision_cap']/1000.)
        profile=dict(record_id='winner',vehicle='car',lap=3,lap_ms=9000,stations=[0.,300.,600.],speed_mps=[31.,31.,31.])
        self.assertTrue(t.promote_speed_profile(profile,{i:1500 for i in range(1,7)},QUALITY))
        self.assertLessEqual(31.*(1.+t.states[2]['collision_cap']/1000.),allowed+1e-9)
        t.validate_promotion_lap(9100,4,'a');self.assertEqual(t.validate_promotion_lap(9200,5,'b'),'rollback')
        self.assertIsNone(t.speed_profile)
        self.assertLessEqual(30.*(1.+t.states[2]['collision_cap']/1000.),allowed+1e-9)

    def test_neighbor_interpolation_cannot_override_local_cap(self):
        p=SpeedPlanner();axis=np.arange(301.,dtype=float);base=np.full_like(axis,30.)
        p._route_cache=(axis,base,300.,False);p._corner_limits=base.copy()
        trial=dict(gates=[0.,100.,200.,300.],percents=[40.,6.,40.],collision_limits_percent=[None,6.,None])
        before=deepcopy(trial)
        p._apply_mini_percent(NS(length=300.,closed=False),{'_mini_sector_speed_percent':trial})
        self.assertLessEqual(float(p._mini_percent_axis[100:200].max()),6.)
        self.assertLessEqual(float(p._route_cache[1][100:200].max()),31.8+1e-8)
        self.assertEqual(trial,before)

if __name__=='__main__':unittest.main()
