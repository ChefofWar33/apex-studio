"""Per-car speed-conditioned yaw response, trained only on recorded telemetry."""


BANDS = ('RspLow', 'RspMid', 'RspHigh')


def steering_response(profile, speed, target_yaw, baseline):
    """Evaluate the three speed units using plain arithmetic on the drive thread."""
    bands = profile.get('steering_bands')
    if not bands:
        return baseline
    gain = baseline
    for key, (left, center, right, yaw_lo, yaw_hi) in zip(BANDS, bands):
        if key not in profile or not left < speed < right:
            continue
        weight = ((speed-left)/(center-left) if speed < center
                  else (right-speed)/(right-center))
        # Fade outside the range of rotations evidenced at this speed.
        magnitude = abs(target_yaw)
        coverage = max(0., min(1., magnitude/max(.01, yaw_lo),
                                2.-magnitude/max(.01, yaw_hi)))
        gain += weight*coverage*(profile[key]-baseline)
    return gain
