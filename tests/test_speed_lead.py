from tests.support import APP
import unittest
import numpy as np
from apex_ai.v5_control import SpeedPlanner,REFERENCE_SPEED_LEAD_S

class SpeedLeadTests(unittest.TestCase):
    def test_lead_direction_flat_sections_and_no_source_mutation(self):
        p=SpeedPlanner();axis=np.arange(1001.,dtype=float)
        speeds=np.interp(axis,[0.,100.,300.,500.,600.,1000.],[20.,20.,40.,40.,20.,20.])
        original=speeds.copy();corners=speeds.copy();p._route_cache=(axis,speeds,1000.,False)
        lead,corner=p._lead_speed_curve(axis,speeds,corners)
        self.assertEqual(REFERENCE_SPEED_LEAD_S,.05)
        self.assertGreater(lead[200],speeds[200]);self.assertLess(lead[550],speeds[550])
        self.assertEqual(lead[50],speeds[50]);self.assertEqual(lead[-1],speeds[-1])
        np.testing.assert_array_equal(speeds,original)
        np.testing.assert_array_equal(lead,corner)
        self.assertIs(p._lead_speed_curve(axis,speeds,corners)[0],lead)

    def test_closed_finish_is_periodic(self):
        p=SpeedPlanner();s=np.arange(1000.,dtype=float);base=30.+5.*np.sin(s*2.*np.pi/1000.)
        axis=np.r_[s,s+1000.,2000.];values=np.r_[base,base,base[0]]
        p._route_cache=(s,base,1000.,True)
        lead,_=p._lead_speed_curve(axis,values,values)
        np.testing.assert_allclose(lead[:1000],lead[1000:2000],atol=1e-12)
        self.assertLess(abs(lead[999]-lead[1000]),.1)

if __name__=='__main__':unittest.main()
