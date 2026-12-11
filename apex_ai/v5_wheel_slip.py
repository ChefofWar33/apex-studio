"""Vehicle-calibrated longitudinal wheel slip and legacy replay evidence."""
import csv
import hashlib
import math
import json
from pathlib import Path
from statistics import median
from types import SimpleNamespace


WHEELS = ('fl', 'fr', 'rl', 'rr')
LOG_FIELDS = tuple('derived_slip_' + wheel for wheel in WHEELS) + ('derived_slip_status',)
MIN_SAMPLES = 7
MIN_REAR_SAMPLES = 4
MAX_REAR_RADIUS_SPREAD = .0125
MIN_SPEED_MPS = 2.
VEHICLE_FILE = 'wheel_slip_calibration.json'
SESSION_FILE = 'wheel_slip_calibrations.json'


def _number(value):
    try:
        value = float(value)
        return value if math.isfinite(value) else None
    except (ValueError, TypeError, OverflowError):
        return None


def _identity(row):
    values = tuple(_number(row.get(key)) for key in ('car_ordinal', 'car_pi', 'drivetrain'))
    if any(value is None or value != int(value) for value in values):
        return None
    car, pi, drivetrain = map(int, values)
    return (car, pi, drivetrain) if car > 0 and pi > 0 and drivetrain in (0, 1, 2) else None


class ReferenceWheelSlip:
    """Freeze per-wheel effective radii from one Anna lap, using clean rolling samples.

    Native slip is only a calibration filter. Derived slip is a physical speed
    ratio, not Forza's normalized tyre-slip signal or a percentage of grip used.
    Tight-turn wheel-path differences and tyre deflection remain measurement error.
    """
    def __init__(self, reference):
        self.car = None
        self.radii = {}
        self.evidence = {
            'schema': 'APEX5_REFERENCE_WHEEL_SLIP_V1', 'reference_file': str(reference),
            'status': 'unavailable', 'wheels': {},
            'formula': '(abs(wheel_radps) * radius_m - speed_mps) / speed_mps',
            'speed_basis': 'Forza vehicle speed; forward driving only',
            'minimum_logging_speed_mps': MIN_SPEED_MPS,
            'cornering_compensation': False,
            'radius_type': 'effective rolling radius, not static tyre size',
            'filters': dict(minimum_speed_mps=10., maximum_brake=1./255.,
                            maximum_abs_yaw_rate_radps=.05, maximum_abs_lateral_g=.2,
                            maximum_abs_native_slip=.05, minimum_samples=MIN_SAMPLES,
                            minimum_consistent_rear_samples=MIN_REAR_SAMPLES,
                            maximum_relative_rear_radius_spread=MAX_REAR_RADIUS_SPREAD),
        }
        samples = {wheel: [] for wheel in WHEELS}
        try:
            path = Path(reference)
            self.evidence['reference_sha256'] = hashlib.sha256(path.read_bytes()).hexdigest()
            identities = set()
            with path.open(newline='', encoding='utf-8-sig') as source:
                for row in csv.DictReader(source):
                    identity = _identity(row)
                    if identity is None:
                        continue
                    identities.add(identity)
                    speed, brake, yaw, lateral, forward = (
                        _number(row.get(key)) for key in
                        ('speed_mps', 'brake_input', 'angvel_y', 'ax', 'vel_z'))
                    if (any(value is None for value in (speed, brake, yaw, lateral, forward))
                            or speed < 10. or not 0. <= brake <= 1./255.
                            or abs(yaw) > .05 or abs(lateral) > .2 * 9.81 or forward <= 0.):
                        continue
                    for wheel in WHEELS:
                        omega = _number(row.get('wheel_' + wheel))
                        slip = _number(row.get('slip_ratio_' + wheel))
                        if omega is not None and abs(omega) > 1.e-3 and slip is not None and abs(slip) <= .05:
                            radius = speed / abs(omega)
                            if math.isfinite(radius) and radius > 0.:
                                samples[wheel].append(radius)
            if len(identities) != 1:
                self.evidence['status'] = 'missing_or_mixed_reference_car'
                return
            self.car = identities.pop()
            self.evidence['car'] = dict(zip(('car_ordinal', 'car_pi', 'drivetrain'), self.car))
            for wheel, values in samples.items():
                radius = median(values) if len(values) >= MIN_SAMPLES else None
                if (radius is None and wheel in ('rl', 'rr') and 'fl' in self.radii and 'fr' in self.radii
                        and len(values) >= MIN_REAR_SAMPLES):
                    candidate = median(values)
                    if max(values)-min(values) <= candidate*MAX_REAR_RADIUS_SPREAD:
                        radius = candidate
                self.evidence['wheels'][wheel] = dict(
                    radius_m=radius, diameter_m=2.*radius if radius is not None else None,
                    samples=len(values),
                    median_absolute_deviation_m=median(abs(value-radius) for value in values)
                    if radius is not None else None)
                if radius is not None:
                    self.radii[wheel] = radius
            self.evidence['status'] = 'ready' if len(self.radii) == 4 else 'partial' if self.radii else 'insufficient_samples'
        except (OSError, csv.Error, UnicodeError, ValueError) as exc:
            self.car = None
            self.radii.clear()
            self.evidence.update(status='reference_unavailable', detail=str(exc))

    @classmethod
    def from_evidence(cls, evidence, reference=None):
        """Keep historical radii and fill rear gaps from the same verified recording."""
        result=cls.__new__(cls)
        result.evidence=dict(evidence)
        result.car=_identity(evidence.get('car',{}))
        result.radii={wheel:value for wheel in WHEELS
                      if (value:=_number(evidence.get('wheels',{}).get(wheel,{}).get('radius_m'))) is not None
                      and value>0.}
        if (reference is not None and result.car == reference.car
                and evidence.get('reference_sha256')
                and evidence['reference_sha256'] == reference.evidence.get('reference_sha256')):
            for wheel in ('rl', 'rr'):
                if wheel in reference.radii:
                    result.radii.setdefault(wheel, reference.radii[wheel])
        if result.car is None:result.radii.clear()
        result.evidence['status']='ready' if len(result.radii)==4 else 'partial' if result.radii else 'unavailable'
        return result

    def recorded(self, row):
        """Calculate replay slip from the same wheel channels as the live loop."""
        values={key:_number(row.get(key)) for key in
                ('car_ordinal','car_pi','drivetrain','speed_mps','vel_z',*('wheel_'+w for w in WHEELS))}
        values['is_race_on']=1
        return self.log(SimpleNamespace(**values))

    def log(self, frame):
        result = dict.fromkeys(LOG_FIELDS)
        status = self.evidence['status']
        if not self.radii:
            result['derived_slip_status'] = status
            return result
        identity = _identity(vars(frame))
        speed = _number(getattr(frame, 'speed_mps', None))
        forward = _number(getattr(frame, 'vel_z', None))
        if identity != self.car:
            status = 'car_mismatch'
        elif not getattr(frame, 'is_race_on', False):
            status = 'race_inactive'
        elif speed is None or forward is None:
            status = 'invalid_speed'
        elif speed < MIN_SPEED_MPS:
            status = 'low_speed'
        elif forward <= 0.:
            status = 'not_forward'
        else:
            available = 0
            for wheel, radius in self.radii.items():
                omega = _number(getattr(frame, 'wheel_' + wheel, None))
                if omega is None:
                    continue
                slip = (abs(omega)*radius - speed) / speed
                if math.isfinite(slip):
                    result['derived_slip_' + wheel] = slip
                    available += 1
            status = 'ready' if available == 4 else 'partial' if available else 'wheel_data_unavailable'
        result['derived_slip_status'] = status
        return result


def read_vehicle_evidence(folder):
    try:
        evidence = json.loads((folder/VEHICLE_FILE).read_bytes())
        return evidence if isinstance(evidence, dict) else {}
    except (OSError, ValueError):
        return {}


class VehicleWheelSlip:
    """Learn effective radii on the storage thread and publish snapshots to the map."""
    def __init__(self, session_folder):
        self.session_folder = session_folder
        self.calibrations = {}
        self.samples = {}
        self.dirty = set()
        self.last_tick = None

    def observe(self, frame):
        car = _identity(vars(frame))
        if car is None or not frame.is_race_on:
            return
        tick = (car, frame.timestamp_ms)
        if tick == self.last_tick:
            return
        self.last_tick = tick
        current = self.calibrations.get(car)
        if current is None:
            from .v5_vehicle import vehicle_dir
            evidence = read_vehicle_evidence(vehicle_dir(*car))
            if _identity(evidence.get('car', {})) != car:
                evidence = dict(schema='APEX5_VEHICLE_WHEEL_SLIP_V1',
                                car=dict(zip(('car_ordinal', 'car_pi', 'drivetrain'), car)), wheels={})
            current = ReferenceWheelSlip.from_evidence(evidence)
            self.calibrations[car] = current
            if current.radii:
                self._save_session()
        if (len(current.radii) == len(WHEELS) or frame.speed_mps < 10. or frame.vel_z <= 0.
                or frame.brake > 1 or abs(frame.angvel_y) > .05 or abs(frame.ax) > .2*9.81):
            return
        if not all(map(math.isfinite, (frame.speed_mps, frame.vel_z, frame.angvel_y, frame.ax))):
            return
        buffers = self.samples.setdefault(car, {wheel: [] for wheel in WHEELS})
        wheels = dict(current.evidence['wheels'])
        for wheel in WHEELS:
            if wheel in wheels:
                continue
            omega = _number(getattr(frame, 'wheel_'+wheel, None))
            slip = _number(getattr(frame, 'slip_ratio_'+wheel, None))
            if omega is None or abs(omega) < 1.e-3 or slip is None or abs(slip) > .05:
                continue
            radius = _number(frame.speed_mps / abs(omega))
            if radius is None or radius <= 0.:
                continue
            samples = buffers[wheel]
            samples.append(radius)
            del samples[:-MIN_SAMPLES]
            minimum = MIN_REAR_SAMPLES if wheel in ('rl', 'rr') else MIN_SAMPLES
            if len(samples) >= minimum:
                center = median(samples)
                if max(samples)-min(samples) <= center*MAX_REAR_RADIUS_SPREAD:
                    wheels[wheel] = dict(radius_m=center, diameter_m=2.*center, samples=len(samples))
        if wheels != current.evidence['wheels']:
            self.calibrations[car] = ReferenceWheelSlip.from_evidence({**current.evidence, 'wheels': wheels})
            self.dirty.add(car)
            self.save()

    def log(self, frame):
        current = self.calibrations.get(_identity(vars(frame)))
        if current is not None:
            return current.log(frame)
        return {**dict.fromkeys(LOG_FIELDS), 'derived_slip_status': 'calibrating_vehicle'}

    def _save_session(self):
        from .v5_vehicle import atomic_json, vehicle_key
        atomic_json(self.session_folder/SESSION_FILE, {
            vehicle_key(*car): calibration.evidence for car, calibration in self.calibrations.items()
            if calibration.radii
        })

    def save(self):
        if not self.dirty:
            return
        from .v5_vehicle import atomic_json, vehicle_dir
        for car in self.dirty:
            atomic_json(vehicle_dir(*car)/VEHICLE_FILE, self.calibrations[car].evidence)
        self._save_session()
        self.dirty.clear()
