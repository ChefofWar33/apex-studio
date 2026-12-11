"""Read-only grip telemetry and scoring on sustained tyre saturation."""
from collections import deque
import json
import math
from statistics import median
from typing import NamedTuple

from .v5_control_types import G


WINDOW_MS = 100
IMPACT_CONFIRM_MS = 250
LOG_FIELDS = ('pitch_rad', 'roll_rad', 'vertical_acceleration_g', 'normal_load_proxy_g',
              'load_adjusted_grip_g', 'suspension_mean', 'suspension_left_minus_right',
              'grip_comparison_samples','mini_sector_grip_revision','mini_sector_grip_offset_g','mini_sector_grip_target_g',
              'lap_speed_offset_kmh','lap_speed_best_average_kmh','mini_sector_speed_offset_kmh','speed_trial_revision',
              'grip_observe_only','speed_settle_circuits','code_update_mixed_lap')


class CornerMotion(NamedTuple):
    speed: float
    accel: float
    longitudinal: float
    grip: float
    yaw: float
    stable: bool
    cornering: bool
    load_agrees: bool
    combined_grip: float
    at_limit: bool


def axle_saturated(frames, wheels):
    # Lateral slip under ABS counts. Longitudinal wheelspin alone does not.
    count = 0
    for frame in frames:
        if all(abs(getattr(frame, 'combined_slip_' + w)) >= 1.
               and (abs(getattr(frame, 'slip_ratio_' + w)) < .5
                    or abs(getattr(frame, 'slip_angle_' + w, 0.)) >= .02)
               for w in wheels):
            count += 1
    return count >= .8 * len(frames)


def corner_motion(frames, drivetrain):
    speed = median(f.speed_mps for f in frames)
    elapsed = ((frames[-1].timestamp_ms - frames[0].timestamp_ms) & 0xffffffff) / 1000.
    accel = (frames[-1].speed_mps - frames[0].speed_mps) / elapsed / G
    longitudinal = median(f.az for f in frames) / G
    lateral = median(f.ax for f in frames) / G
    yaw = median(f.angvel_y for f in frames)
    stable = max(f.steer for f in frames) - min(f.steer for f in frames) < 18
    grip = max(abs(lateral), .01)
    cornering = (yaw * lateral > 0 and abs(yaw * speed / G - lateral) < .25 + .20 * grip
                 and max(abs(f.vel_x) / f.speed_mps for f in frames) < .14)
    load_agrees = abs(accel - longitudinal) < .22 and accel * longitudinal >= 0.
    corroborated = min(abs(accel), abs(longitudinal)) if accel*longitudinal>=0. else 0.
    combined = math.hypot(grip, corroborated)
    at_limit = (stable and cornering and load_agrees and grip >= .45
                and all(abs(f.steer) >= 126 for f in frames)
                and (axle_saturated(frames, ('fl', 'fr'))
                     or (drivetrain == 1 and axle_saturated(frames, ('rl', 'rr')))))
    return CornerMotion(speed, accel, longitudinal, grip, yaw, stable, cornering,
                        load_agrees, combined, at_limit)


def tick_delta(now, before):
    return (now - before) & 0xffffffff


class GripComparison:
    """Session diagnostics only. Predictions at entry are scored on the following window."""

    def __init__(self):
        self.errors = {}
        self.reset()

    def vehicle(self, key):
        self.errors.setdefault(key, [0, 0., 0.])
        self.reset()

    def reset(self):
        self.previous = None
        self.loads = deque()
        self.frames = []
        self.pending = deque()
        self.last_invalid = None

    def record(self, frame, baseline, row, *, clean):
        ts = frame.timestamp_ms
        left = (frame.susp_fl + frame.susp_rl) / 2.
        right = (frame.susp_fr + frame.susp_rr) / 2.
        row.update(pitch_rad=frame.pitch, roll_rad=frame.roll, vertical_acceleration_g=frame.ay / G,
                   suspension_mean=round((left + right) / 2., 5),
                   suspension_left_minus_right=round(left - right, 5))
        previous = self.previous
        continuous = previous is None or (
            (frame.car_ordinal, frame.car_pi, frame.drivetrain, frame.lap_no)
            == (previous.car_ordinal, previous.car_pi, previous.drivetrain, previous.lap_no)
            and tick_delta(ts, previous.timestamp_ms) <= 120
            and math.hypot(frame.pos_x - previous.pos_x, frame.pos_z - previous.pos_z)
            <= 3. + frame.speed_mps * tick_delta(ts, previous.timestamp_ms) * .0015)
        if not continuous:
            self.reset()
        self.previous = frame
        mechanical = row.get('mechanical_grip_g')
        if not (clean and frame.is_race_on and frame.race_position > 0 and frame.vel_z > 5.
                and 6. < frame.speed_mps < 150. and math.hypot(frame.ax, frame.az) < 4.5 * G
                and abs(frame.ay) < 1.5 * G and abs(frame.smashable_vel_diff) < 1.
                and max(frame.susp_fl, frame.susp_fr, frame.susp_rl, frame.susp_rr) > .02
                and math.isfinite(frame.pitch) and math.isfinite(frame.roll)
                and mechanical is not None and math.isfinite(mechanical) and mechanical > 0
                and math.isfinite(baseline) and baseline > 0):
            self.reset()
            self.last_invalid = ts
            return
        if self.last_invalid is not None and tick_delta(ts, self.last_invalid) < IMPACT_CONFIRM_MS:
            return
        if previous is not None and continuous and ts == previous.timestamp_ms:
            return

        # Body-normal acceleration plus gravity projected onto the body's up axis.
        # Apply the change to mechanical grip only: aero is already in the speed curve.
        load = math.cos(frame.pitch) * math.cos(frame.roll) + frame.ay / G
        self.loads.append((ts, load))
        while len(self.loads) > 1 and tick_delta(ts, self.loads[1][0]) >= WINDOW_MS:
            self.loads.popleft()
        if len(self.loads) < 4 or tick_delta(ts, self.loads[0][0]) < WINDOW_MS:
            return
        normal_load = median(value for _, value in self.loads)
        adjusted = max(0., baseline + mechanical * (normal_load - 1.))
        row.update(normal_load_proxy_g=round(normal_load, 5), load_adjusted_grip_g=round(adjusted, 5))

        confirmed = []
        while self.pending and tick_delta(ts, self.pending[0]['end_ms']) >= IMPACT_CONFIRM_MS:
            sample = self.pending.popleft()
            confirmed.append(sample)
            sums = self.errors.setdefault(sample['vehicle'], [0, 0., 0.])
            sums[0] += 1
            sums[1] += abs(sample['current_g'] - sample['observed_g'])
            sums[2] += abs(sample['load_adjusted_g'] - sample['observed_g'])
        if confirmed:
            row['grip_comparison_samples'] = json.dumps(confirmed, separators=(',', ':'))

        if abs(frame.steer) < 126:
            self.frames.clear()
            return
        if not self.frames:
            self.forecast = dict(start_ms=ts, lap=frame.lap_no, mini=row.get('logic_mini_sector'),
                                 vehicle=row['vehicle_model_key'], revision=row.get('learning_revision'),
                                 speed_kmh=round(frame.speed_mps * 3.6, 3),
                                 current_g=round(baseline, 5), load_adjusted_g=round(adjusted, 5))
        self.frames.append(frame)
        if len(self.frames) >= 4 and tick_delta(ts, self.frames[0].timestamp_ms) >= WINDOW_MS:
            motion = corner_motion(self.frames, frame.drivetrain)
            if motion.at_limit:
                self.pending.append(dict(self.forecast, end_ms=ts, observed_g=round(motion.combined_grip, 5)))
            front_test = motion.at_limit and axle_saturated(self.frames, ("fl", "fr"))
            self.frames.clear()
            if front_test:
                return self.forecast["start_ms"], motion

    def summary(self):
        return {key: dict(windows=n, current_mae_g=round(current/n, 5) if n else None,
                          load_adjusted_mae_g=round(adjusted/n, 5) if n else None)
                for key, (n, current, adjusted) in self.errors.items()}
