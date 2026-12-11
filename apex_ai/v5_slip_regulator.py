"""Traction ceiling using physical wheel slip relative to its requested target."""
from .v5_control_types import clip


class SlipRegulator:
    def __init__(self):
        self.ceiling = 1.
        self.identity = None
        self.supported = 0.
        self.stable_s = 0.
        self.previous_slip = None

    def update(self, slip, target, request, observed, dt, *, can_recover=True, identity=None):
        if identity != self.identity:
            self.identity = identity
            self.supported = 0.
            self.stable_s = 0.
            self.previous_slip = None
        # A relative error keeps the cut/rebuild gains meaningful for actual
        # slip ratios (.12 = 12%) and different drivetrain targets.
        scale = max(.01, target)
        error = (slip-target)/scale
        previous = self.previous_slip
        self.previous_slip = slip
        slope = (slip-previous)/(dt*scale) if previous is not None and dt > 0. else 0.
        observed = clip(observed, 0., 1.)
        if error > 0.:
            self.stable_s = 0.
            ceiling = min(self.ceiling, request, observed)
            self.ceiling = max(0., ceiling-dt*min(8., 4.*error))
        elif can_recover:
            if observed > .05 and -.30 <= error <= 0. and abs(slope) <= 1. and previous is not None:
                self.stable_s += dt
                if self.stable_s >= .050:
                    self.supported = min(observed, request)
            else:
                self.stable_s = 0.
            if error < -.08 and (not self.supported or slope <= .75):
                rate = min(2., 3.*(-error-.08))
                reserve = clip(-error-.08, 0., 1.)
                if self.supported:
                    probe = min(rate, .35+.9*reserve)
                    distance = max(0., self.supported-self.ceiling)
                    time_to_supported = min(dt, distance/rate)
                    increase = time_to_supported*rate+(dt-time_to_supported)*probe
                else:
                    increase = dt*rate
                self.ceiling = min(1., self.ceiling+increase)
        else:
            self.stable_s = 0.
        return self.ceiling
