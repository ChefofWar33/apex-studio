"""Observe braking response off the control thread before using it for control."""
from collections import deque
import json
import math
from statistics import median

from .v5_online_limits import writer_lock
from .v5_vehicle import atomic_json, utc_now


LOG_FIELDS = ('brake_response_samples', 'brake_response_pressure',
              'brake_response_speed_kmh', 'brake_response_lateral_g',
              'brake_response_decel_mps2', 'brake_response_front_slip',
              'brake_response_rear_slip', 'brake_response_pressure_span')
KEY = 'braking_response_observations'
LIMIT = 1280


class BrakingResponse:
    def __init__(self, folder, vehicle):
        self.folder = folder
        self.vehicle = vehicle
        try:
            document = json.loads((folder/'online_limits.json').read_bytes())
            samples = document.get(KEY, []) if document.get('vehicle') == vehicle else []
        except (OSError, ValueError):
            samples = []
        self.samples = deque((v for v in samples if isinstance(v, list) and len(v) == 7
                              and all(isinstance(x, (int, float)) and math.isfinite(x) for x in v)),
                             maxlen=LIMIT)
        self.frames = []
        self.pending = deque()
        self.dirty = False
        self.last_save = None

    def reset(self):
        self.frames.clear()
        self.pending.clear()

    def observe(self, frame, clean=True):
        result = dict.fromkeys(LOG_FIELDS, '')
        result['brake_response_samples'] = len(self.samples)
        values = (frame.speed_mps, frame.ax, frame.slip_ratio_fl, frame.slip_ratio_fr,
                  frame.slip_ratio_rl, frame.slip_ratio_rr)
        previous = self.frames[-1] if self.frames else None
        dt = ((frame.timestamp_ms-previous.timestamp_ms)&0xffffffff) if previous else 0
        if previous and dt == 0:
            return result
        if (not clean or not all(math.isfinite(v) for v in values) or frame.speed_mps < 5.
                or frame.accel > 5 or (previous and (dt > 60 or abs(frame.speed_mps-previous.speed_mps) > 1.+dt*.045))):
            self.reset()
            return result
        # Delay acceptance so an impact reported just after the window also
        # invalidates its apparent deceleration. Keep ABS/lock samples labelled.
        while self.pending and ((frame.timestamp_ms-self.pending[0][0])&0xffffffff) >= 300:
            _, sample = self.pending.popleft()
            self.samples.append(sample)
            self.dirty = True
        self.frames.append(frame)
        elapsed = ((frame.timestamp_ms-self.frames[0].timestamp_ms)&0xffffffff)/1000.
        if elapsed < .100 or len(self.frames) < 4:
            result['brake_response_samples'] = len(self.samples)
            return result
        frames = self.frames
        decel = (frames[0].speed_mps-frame.speed_mps)/elapsed
        pressure = [f.brake/255. for f in frames]
        mean = lambda values: sum(values)/len(values)
        sample = [mean([f.speed_mps*3.6 for f in frames]), mean(pressure),
                  mean([abs(f.ax)/9.80665 for f in frames]), decel,
                  mean([.5*(f.slip_ratio_fl+f.slip_ratio_fr) for f in frames]),
                  mean([.5*(f.slip_ratio_rl+f.slip_ratio_rr) for f in frames]),
                  max(pressure)-min(pressure)]
        self.frames = [frame]
        if not -5. <= decel <= 60.:
            self.reset()
            return result
        self.pending.append((frame.timestamp_ms, [round(v, 5) for v in sample]))
        result.update(zip(LOG_FIELDS[1:], (sample[1], sample[0], sample[2], sample[3],
                                           sample[4], sample[5], sample[6])))
        result['brake_response_samples'] = len(self.samples)
        return result

    def save(self, now, force=False):
        if not self.dirty or (not force and self.last_save is not None and now-self.last_save < 5.):
            return
        with writer_lock(self.folder):
            path = self.folder/'online_limits.json'
            try:
                document = json.loads(path.read_bytes())
            except FileNotFoundError:
                document = dict(schema=1, vehicle=self.vehicle, observations={}, capacity_estimates={},
                                revision=0, windows=0, updated=utc_now())
            if document.get('vehicle') != self.vehicle:
                raise ValueError('Braking evidence belongs to a different vehicle')
            document[KEY] = list(self.samples)
            atomic_json(path, document, compact=True)
        self.last_save = now
        self.dirty = False


def estimate(samples, pressure, speed_kmh, lateral_g):
    """Conservative local summary for offline validation, returning coverage too."""
    nearby = [v for v in samples if abs(v[1]-pressure) <= .10
              and abs(v[0]-speed_kmh) <= 20. and abs(v[2]-lateral_g) <= .35
              and v[6] <= .15]
    return (median(v[3] for v in nearby), len(nearby)) if len(nearby) >= 4 else (None, len(nearby))
