"""Out-of-sample speed-equivalent errors, one vote per front-limited corner pass."""
from collections import deque
import json
import math
from statistics import median

import numpy as np

from .v5_grip import grip_g
from .v5_grip_observation import IMPACT_CONFIRM_MS, tick_delta
from .v5_track import circuit_turns

# Earlier scores used a yaw-based estimate and cannot be mixed with these results.
FILE = 'grip_validation_v2.json'
HISTORY = 20
MIN_TESTS = 10
TOLERANCE = .02
READY_FRACTION = .90


def read_errors(folder):
    try:
        errors = json.loads((folder / FILE).read_bytes())
        return [float(x) for x in errors[-HISTORY:] if math.isfinite(x)]
    except (OSError, ValueError, TypeError):
        return []


def score(errors):
    if len(errors) < MIN_TESTS:
        return None
    return sum(abs(x) <= TOLERANCE + 1e-10 for x in errors) / len(errors)


class CornerValidation:
    def __init__(self, route, errors):
        self.errors = deque(errors, maxlen=HISTORY)
        self.turns = np.full(len(route.s), -1)
        for index, (entry, _, exit_) in enumerate(circuit_turns(
                route.s, route.source_curvature, route.length, route.closed)):
            after, before = route.s >= entry, route.s <= exit_
            self.turns[(after & before) if entry <= exit_ else (after | before)] = index
        self.reset()

    def reset(self):
        self.last = None
        self.turn = -1
        self.curve = None
        self.samples = []
        self.pending = deque()

    def observe(self, frame, fix, values, clean, sample, load):
        ts = frame.timestamp_ms
        turn = self.turns[fix.segment]
        continuous = self.last is not None and tick_delta(ts, self.last) <= 120
        if not clean or not continuous:
            self.reset()
            self.last, self.turn = ts, turn
            return False
        self.last = ts
        if turn != self.turn:
            if self.samples:
                self.pending.append((ts, median(abs(error) for error in self.samples)))
            self.turn, self.samples = turn, []
            # Published profiles are replaced on the worker. Holding this reference
            # preserves the curve that existed before the new corner supplied evidence.
            self.curve = values if turn >= 0 else None
            self.entry = ts
        if self.curve is not None and sample and load is not None:
            start, motion = sample
            if tick_delta(ts, start) <= tick_delta(ts, self.entry):
                error = self.error(motion, load)
                if error is not None:
                    self.samples.append(error)
        changed = False
        while self.pending and tick_delta(ts, self.pending[0][0]) >= IMPACT_CONFIRM_MS:
            self.errors.append(self.pending.popleft()[1])
            changed = True
        return changed

    def error(self, motion, load):
        if not math.isfinite(load) or load <= 0:
            return None
        flat = grip_g(motion.speed, self.curve)
        capacity = flat + min(flat, self.curve['Grp']) * (load - 1.)
        # Use the same measured combined load as the online grip learner.
        observed = motion.combined_grip
        if capacity <= 0 or not math.isfinite(observed) or observed <= 0:
            return None
        return math.sqrt(capacity / observed) - 1.
