"""Direct pedal output; slip regulators govern available pedal authority."""
import math


class PedalSlewLimiter:
    RATE = 4.0  # Retained for legacy forecast callers; live pedals are direct.

    def __init__(self):
        self.reset()

    def reset(self):
        self.throttle = 0.
        self.brake = 0.
        self.last_time = None

    @classmethod
    def advance(cls, state, throttle, brake, dt):
        """Pass the pressure selected by the slip regulator straight through."""
        throttle=max(0.,min(1.,throttle))
        brake=max(0.,min(1.,brake))
        return throttle,brake

    @classmethod
    def brake_arrival_seconds(cls, current, requested):
        return 0.

    def snapshot(self, now):
        if self.last_time is None or not math.isfinite(now) or now < self.last_time:
            return 0., 0.
        return self.throttle, self.brake

    def predict(self, throttle, brake, dt):
        return self.advance((self.throttle,self.brake),throttle,brake,dt)

    def step(self, throttle, brake, now):
        if not all(math.isfinite(v) for v in (throttle, brake, now)):
            self.reset()
            return 0., 0.
        throttle = max(0., min(1., throttle))
        brake = max(0., min(1., brake))
        dt = now-self.last_time if self.last_time is not None else 0.
        if dt < 0.:
            self.reset()
            dt = 0.
        elif dt > .15:
            # The last gamepad report stayed applied throughout the stall.
            # Resume from that pressure with one fresh frame of ramp movement.
            dt = 1./60.
        self.last_time = now
        self.throttle,self.brake=self.advance((self.throttle,self.brake),throttle,brake,dt)
        return self.throttle, self.brake
