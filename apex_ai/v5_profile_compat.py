"""Read older vehicle files as plain physics parameters and power-band tables."""
import math
from .v5_live_response import clean_response_data


def _power_band(legacy):
    if not isinstance(legacy, dict) or legacy.get('schema') != 1:
        return None

    def sample(curve, x):
        centres, weights, width = curve['centers'], curve['weights'], curve['width']
        if width <= 0 or len(centres) != len(weights):
            raise ValueError('Invalid legacy curve')
        return curve['bias'] + sum(
            weight * math.exp(-.5 * ((x - centre) / width) ** 2)
            for centre, weight in zip(centres, weights)
        )

    try:
        low, high = legacy['rpm_range']
        if not (math.isfinite(low) and math.isfinite(high) and low < high):
            return None
        powers = [sample(legacy['power'], low + (high - low) * i / 1024) for i in range(1025)]
        shifts = {str(int(g)): sample(legacy['upshift'], g) for g in legacy['trained_gears']}
        tolerance = legacy['power_rmse']
        if not all(math.isfinite(x) for x in [*powers, *shifts.values(), tolerance]):
            return None
    except (KeyError, TypeError, ValueError, OverflowError):
        return None
    return {'rpm_range': [low, high], 'relative_power': powers,
            'upshift_rpm_fraction': shifts, 'power_tolerance': max(.01, tolerance)}


def physics_profile(record):
    record=clean_response_data(record)
    shift = record.get('shift', {})
    if 'gear_network' not in shift and 'neural' not in record:
        return record
    result = dict(record)
    result.pop('neural', None)
    if 'gear_network' in shift:
        shift = dict(shift)
        legacy = shift.pop('gear_network')
        if 'power_band' not in shift:
            band = _power_band(legacy)
            if band is not None:
                shift['power_band'] = band
        result['shift'] = shift
    return result
