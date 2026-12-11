from tests.support import APP
from copy import deepcopy
import unittest
from apex_ai.v5_pedal_learning import speed_error_stats,finish_samples

class ErrorTests(unittest.TestCase):
    def test_opposite_speed_errors_do_not_cancel_absolute_error(self):
        rows=[dict(controller_state='TRACK',manual_override=0,target_kmh=100.,speed_kmh=v) for v in (90.,110.)]
        values=speed_error_stats(rows,1)
        self.assertEqual(values['bias_kmh'],0.);self.assertEqual(values['mean_abs_kmh'],10.)
        self.assertEqual(values['max_abs_kmh'],10.)

    def test_missing_target_is_not_zero_error(self):
        self.assertEqual(speed_error_stats([dict(controller_state='TRACK',target_kmh=None,speed_kmh=90.)],1),{})

    def test_finish_wrap_drops_only_proven_terminal_packet(self):
        rows=[dict(progress_m=0.,lap_t=0.,game_timestamp_ms=0),
              dict(progress_m=995.,lap_t=39.98,game_timestamp_ms=39980),
              dict(progress_m=0.,lap_t=40.,game_timestamp_ms=40000)]
        self.assertEqual(finish_samples(rows,40.,1000.),rows[:-1])
        for change in (dict(progress_m=20.),dict(lap_t=35.),dict(game_timestamp_ms=41000)):
            other=deepcopy(rows);other[-1].update(change)
            self.assertEqual(finish_samples(other,40.,1000.),other)

if __name__=='__main__':unittest.main()
