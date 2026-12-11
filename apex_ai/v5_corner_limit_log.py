"""Record the front-axle slip measured on each live understeer intervention."""
from math import isfinite

from .v5_traction import UNDERSTEER_FRONT_SLIP_TARGET


LOG_FIELDS = (
    'corner_limit_warning', 'corner_limit_qualified', 'corner_limit_observation',
    'corner_limit_outside_m', 'corner_limit_outward_mps', 'corner_limit_front_slip',
    'corner_limit_rear_slip', 'corner_limit_rotation_deficit_radps',
    'corner_limit_lateral_g', 'corner_limit_requested_radps', 'corner_limit_reduction_pct',
)


def _finite_value(row, name):
    try:
        value = float(row[name])
    except (KeyError, ValueError, TypeError):
        return None
    return value if isfinite(value) else None


class CornerLimitLog:
    def __init__(self):
        self.reset()

    def reset(self):
        self.context = None
        self.tick = None
        self.outside = None
        self.turn = 0

    def observe(self, frame, row, *, incident=False):
        if (incident or not frame.is_race_on or row.get('controller_state') != 'TRACK'
                or row.get('manual_override') in (True, '1', 'True')):
            self.reset()
            return {}
        context = (frame.car_ordinal, frame.car_pi, frame.drivetrain, frame.lap_no)
        tick = int(frame.timestamp_ms)
        elapsed = (tick - self.tick) & 0xffffffff if self.context == context else None
        if elapsed == 0 or (elapsed is not None and elapsed >= 0x80000000):
            return {}
        self.context, self.tick = context, tick

        front = (abs(frame.slip_angle_fl) + abs(frame.slip_angle_fr)) * .5
        rear = (abs(frame.slip_angle_rl) + abs(frame.slip_angle_rr)) * .5
        active = row.get('understeer_lift') in (True, 1, '1')
        observed = active and isfinite(front) and front > 0. and isfinite(frame.speed_mps)
        result = dict(corner_limit_warning=int(active), corner_limit_qualified=int(observed),
                      corner_limit_observation=int(observed))
        if isfinite(front):
            result['corner_limit_front_slip'] = round(front, 5)
        if isfinite(rear):
            result['corner_limit_rear_slip'] = round(rear, 5)
        if isfinite(frame.ax):
            result['corner_limit_lateral_g'] = round(abs(frame.ax)/9.80665, 4)
        if observed:
            result['corner_limit_reduction_pct'] = min(10., max(.01,
                50.*(front - UNDERSTEER_FRONT_SLIP_TARGET)/front))

        # Keep line and rotation diagnostics independent of observation eligibility.
        curvature = _finite_value(row, 'road_curvature')
        turn = (1 if curvature > 0 else -1) if curvature else 0
        lateral = _finite_value(row, 'lateral_error_m')
        outside = -turn*lateral if turn and lateral is not None else None
        if outside is not None:
            result['corner_limit_outside_m'] = round(outside, 4)
            if elapsed is not None and elapsed <= 120 and self.outside is not None and turn == self.turn:
                result['corner_limit_outward_mps'] = round((outside - self.outside)*1000/elapsed, 4)
        self.outside, self.turn = outside, turn
        requested = _finite_value(row, 'steering_target_yaw_radps')
        slip_rate = _finite_value(row, 'crossing_slip_rate_radps')
        if turn and requested is not None:
            result['corner_limit_requested_radps'] = round(turn*requested, 5)
            if slip_rate is not None and isfinite(frame.angvel_y):
                course_rate = max(-5., min(5., -frame.angvel_y)) - slip_rate
                result['corner_limit_rotation_deficit_radps'] = round(turn*(requested - course_rate), 5)
        return result
