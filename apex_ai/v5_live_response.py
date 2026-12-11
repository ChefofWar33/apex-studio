"""Frame-local actuator response; no steering or brake calibration is learned."""
from pathlib import Path
from copy import deepcopy
import json

from .v5_control_types import G, clip

RETIRED_VALUES = frozenset(('Brk', 'Rsp', 'RspLow', 'RspMid', 'RspHigh',
                            'steering_bands', 'brake_response',
                            'Grp','Dwf','Trc','grip_curve','grip_limit_curve','grip_limit_fit',
                            'grip_limit_observations','outside_grip_ceilings','online_grip_ceilings',
                            'grip_discovery','grip_curve_raise_g','mini_sector_grip','mini_sector_speed',
                            'lap_speed_trial_mode','lap_speed_offset_kmh','grip_learning_lock',
                            'grip_observe_only','observed_grip_values'))
RETIRED_TITLES = frozenset(('Peak braking', 'Steering response', 'Low-speed steering',
                            'Mid-speed steering', 'High-speed steering'))


def retired_signal(name):
    return name in RETIRED_VALUES or name.partition('/')[0] in (
        'brake_straight','brake_loaded','grip','limit_grip','tested_grip','outside_grip','rear_grip','saturated')


def steering_gain(frame, course_rate, fallback=.70):
    """Assume the current input produced the current turn rate, without a lag model.

    Zero input and countersteer cannot establish a same-direction response.
    Start those frames with a fixed conversion scale, not a saved car value.
    """
    stick = -clip(float(getattr(frame, 'steer', 0))/127., -1., 1.)
    if frame.speed_mps > 1.5 and abs(stick) >= .05 and stick*course_rate > 0.:
        return clip(abs(course_rate/stick), .18, 3.)
    return fallback


def braking_capacity(profile):
    """Reference braking authority for the speed planner, never a live learned value."""
    value = (profile.get('anna_baseline') or {}).get('braking_g', profile.get('Brk', .9))
    return max(.3, float(value))*G


def brake_pressure(demand, frame, measured_rate, profile):
    """Direct deceleration-error feedback; no learned pressure response or delay model."""
    capacity=braking_capacity(profile)
    correction=.336*(demand+min(0.,float(measured_rate)))/capacity
    return clip(clip(demand/capacity,0.,1.)+correction,0.,1.)



def clean_response_data(value):
    """Remove retired calibrations/evidence while preserving the rest of a save."""
    if isinstance(value, list):
        return [clean_response_data(item) for item in value]
    if not isinstance(value, dict):
        return value
    result = {}
    for key, item in value.items():
        if key == 'anna_baseline':
            # Keep the vehicle's original grip seed and its recording provenance
            # intact when cleaning old profiles and named saves.
            result[key] = deepcopy(item)
            continue
        if retired_signal(key) or key in ('steering_response_window_limit',
                'full_brake_window_limit', 'brake_response_window_limit'):
            continue
        if key in RETIRED_TITLES or key.startswith('Braking · '):
            continue
        if key == 'changes' and isinstance(item, list):
            item = [row for row in item if not (isinstance(row, list) and row and
                    (row[0] in RETIRED_TITLES or str(row[0]).startswith('Braking · ')))]
        elif key in ('measured', 'provisional', 'signals') and isinstance(item, list):
            item = [name for name in item if not retired_signal(name) and name != 'peak braking limit']
        elif key == 'groups' and isinstance(item, list):
            item = ['grip' if name=='steering / grip' else name for name in item if name != 'braking']
        result[key] = clean_response_data(item)
    return result


def cleanup_response_storage(*roots):
    """One-time idle/startup migration, with atomic writes and no run-history deletion."""
    from .v5_vehicle import atomic_json
    changed = 0
    seen = set()
    for root in roots:
        for path in Path(root).rglob('*.json'):
            if 'saved_values' in path.parts:
                continue  # Explicit named saves are immutable; migrate on load.
            resolved = path.resolve()
            if resolved in seen:
                continue
            seen.add(resolved)
            try:
                old = json.loads(path.read_bytes())
            except (OSError, ValueError):
                continue
            new = clean_response_data(old)
            if new != old:
                atomic_json(path, new)
                changed += 1
    return changed
