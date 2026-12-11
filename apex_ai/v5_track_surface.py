"""Road geometry inferred from one reference pass. Crossfall is positive right-edge-up."""
import numpy as np
from scipy.ndimage import median_filter
from scipy.signal import savgol_filter
from .v5_suspension_geometry import axle_lean


def _numbers(rows, key):
    def number(row):
        try:
            value = float(row[key])
            return value if np.isfinite(value) else np.nan
        except (KeyError, TypeError, ValueError):
            return np.nan
    return np.fromiter((number(row) for row in rows), dtype=float, count=len(rows))


def _runs(valid):
    edges = np.diff(np.r_[False, valid, False].astype(int))
    return zip(np.flatnonzero(edges == 1), np.flatnonzero(edges == -1))


def _interpolate_bank(stations, bank, distances, breaks, axle_banks, period=None):
    """Fill short gaps between original estimates. Return the provenance of every fill."""
    filled = np.zeros(len(bank), dtype=bool)
    anchors = np.flatnonzero(np.isfinite(bank))
    if len(anchors) < 2:
        return filled
    if period is not None and (anchors[0] or anchors[-1] != len(bank)-1):
        anchors = np.r_[anchors, anchors[0]+len(bank)]
        stations = np.r_[stations, stations+period]
        distances = np.r_[distances, distances+period]
        breaks = np.r_[breaks, breaks+period]
        if axle_banks is not None:
            axle_banks = np.tile(axle_banks, (1,2))
    for gap in np.flatnonzero(np.diff(anchors)>1):
        left, right = anchors[gap:gap+2]
        start, end = stations[left], stations[right]
        span = end-start
        angles = bank[[left%len(bank), right%len(bank)]]
        # Limit the distance without a bank observation and the change implied
        # by the endpoints. Allow for uncertainty in closely spaced estimates.
        if not 0. < span <= 45. or abs(angles[1]-angles[0]) > min(3., .75+.18*span):
            continue
        if np.searchsorted(breaks,start) != np.searchsorted(breaks,end,side='right'):
            continue
        if axle_banks is not None:
            lo, hi = np.searchsorted(distances, (start,end))
            prediction = np.interp(distances[lo:hi], (start,end), angles)
            residual = axle_banks[:,lo:hi]-prediction
            # A visible bend in both independent axle estimates can contradict
            # a straight interpolation even when the two endpoint angles match.
            if np.any(np.all(residual>1.,axis=0) | np.all(residual< -1.,axis=0)):
                continue
        interior = np.arange(left+1,right)
        indices = interior%len(bank)
        bank[indices] = np.interp(stations[interior], (start,end), angles)
        filled[indices] = True
    return filled


def _recover_roll(t, elevation, yaw, gyro_z, vx, vy, vz, ax, ay, az):
    """Integrate body roll rate, then anchor its absolute angle to world vertical acceleration."""
    # Resample for derivatives. Timing discontinuities are split by the caller.
    step = np.median(np.diff(t))
    if not .004 <= step <= .065:
        return None
    grid = np.linspace(t[0], t[-1], round((t[-1]-t[0])/step)+1)
    dt = grid[1]-grid[0]
    window = max(7, 2*round(.17/dt)+1)
    def interp(a):
        return np.interp(grid, t, a)
    def smooth(a, derivative=0):
        return savgol_filter(a, window, 3, deriv=derivative, delta=dt)
    y, yaw, gyro, vx, vy, vz, ax, ay, az = map(interp, (
        elevation, np.unwrap(yaw), gyro_z, vx, vy, vz, ax, ay, az))
    world_vy, world_ay = smooth(y, 1), smooth(y, 2)
    yaw_rate = smooth(yaw, 1)
    roll = np.zeros_like(grid)
    for _ in range(2):
        up = vy*np.cos(roll) + vx*np.sin(roll)
        pitch = np.arctan2(up, vz) - np.arcsin(np.clip(
            world_vy / np.maximum(np.hypot(up, vz), .01), -1., 1.))
        rate = gyro + yaw_rate*np.sin(pitch)
        relative = np.r_[0., np.cumsum(.5*(rate[1:]+rate[:-1])*dt)]
        c = np.cos(pitch)
        prediction = smooth(c*(ax*np.sin(relative) + ay*np.cos(relative)) - az*np.sin(pitch))
        sensitivity = smooth(c*(ax*np.cos(relative) - ay*np.sin(relative)))
        usable = (abs(sensitivity) > 6.) & (abs(ay) < 8.) & (vz > 6.)
        usable[:window] = usable[-window:] = False
        # Independent time blocks must agree on the integration constant.
        anchors = []
        for indices in np.array_split(np.arange(len(grid)), 5):
            ix = indices[usable[indices]]
            if len(ix)*dt >= .35:
                anchors.append(np.median((world_ay[ix]-prediction[ix])/sensitivity[ix]))
        if len(anchors) < 3 or np.ptp(anchors) > np.deg2rad(3.):
            return None
        offset = np.median(anchors)
        residual = ((world_ay[usable]-prediction[usable])/sensitivity[usable] - offset)
        if abs(offset) > .65 or np.median(abs(residual)) > np.deg2rad(2.):
            return None
        roll = relative + offset
    return np.interp(t, grid, roll), np.interp(t, grid, pitch)


class TrackSurface:
    version = 3
    fields = ('elevation_m', 'grade_percent', 'vertical_curvature_m_inv', 'bank_right_up_deg',
              'bank_interpolated')

    def __init__(self, stations, columns, interpolated=None):
        self.stations = stations
        self.elevation, self.grade, self.vertical_curvature, self.bank = columns
        self.bank_interpolated = np.zeros(len(stations),dtype=bool) if interpolated is None else interpolated

    @classmethod
    def from_snapshot(cls, rows):
        return cls(_numbers(rows, 's_m'), [_numbers(rows, key) for key in cls.fields[:4]],
                   _numbers(rows, 'bank_interpolated') == 1)

    @classmethod
    def from_reference(cls, stations, distances, xyz, rows, *, closed=False):
        # A spatial window suppresses individual suspension movements and works at any speed.
        # One-sided windows at the timing line avoid inventing a ramp across a recording gap.
        length = distances[-1]
        count = max(25, round(length)+1)
        grid = np.linspace(0., length, count)
        step = grid[1]-grid[0]
        window = min(2*round(6./step)+1, (count-1)//2*2+1)
        measured_y = 'y' in rows[0] or 'pos_y' in rows[0]
        y = np.interp(grid, distances, xyz[:, 1])
        def fit(order):
            if not measured_y:
                return np.full_like(stations, np.nan)
            result = savgol_filter(y, window, 2, deriv=order, delta=step)
            return np.interp(stations, grid, result)
        elevation, slope, second = fit(0), fit(1), fit(2)
        bank = np.full_like(stations, np.nan)
        result = cls(stations, (elevation, 100*slope, second/(1+slope**2)**1.5, bank))
        if not measured_y or 'susp_fl' not in rows[0]:
            return result

        t = _numbers(rows, 'lap_t' if 'lap_t' in rows[0] else 'cur_lap_time')
        roll, pitch, yaw, gyro, vx, vy, vz, ax, ay, az = (
            _numbers(rows, k) for k in ('roll','pitch','yaw','angvel_z','vel_x','vel_y','vel_z','ax','ay','az'))
        suspension = np.array([_numbers(rows, 'susp_'+w) for w in ('fl','fr','rl','rr')])
        # Never integrate across a teleport, clock reset, missing packet sequence or missing channel.
        continuous = np.r_[True, (np.diff(t)>0) & (np.diff(t)<=.12) & (np.diff(distances)<12.)]
        observed = np.isfinite(roll) & np.isfinite(pitch)
        legacy = (continuous & ~observed & (vz>3.) & np.isfinite(
            t+yaw+gyro+vx+vy+vz+ax+ay+az) & (abs(ay)<15.))
        for lo, hi in _runs(legacy):
            if hi-lo < 40 or t[hi-1]-t[lo] < 3.:
                continue
            section = slice(lo, hi)
            recovered = _recover_roll(*(a[section] for a in
                (t, xyz[:,1], yaw, gyro, vx, vy, vz, ax, ay, az)))
            if recovered is not None:
                roll[section], pitch[section] = recovered

        fl, fr, rl, rr = suspension
        normal_g = np.cos(pitch)*np.cos(roll) + ay/9.80665
        heading = np.arctan2(np.gradient(xyz[:,0]), np.gradient(xyz[:,2]))
        # Project the body's plane across the direction of travel. Sideslip on
        # a steep grade otherwise mixes longitudinal slope into crossfall.
        delta = heading-yaw
        usable = (continuous & np.isfinite(roll) & (abs(roll)<np.deg2rad(60.))
                  & (abs(pitch)<np.deg2rad(60.)) & (vz>4.) & (np.cos(delta)>.95)
                  & (normal_g>.65) & (normal_g<1.4)
                  & np.all((suspension>.025) & (suspension<.975), axis=0))
        balanced = (abs(fl-fr)<.06) & (abs(rl-rr)<.06)
        lean = axle_lean(lambda key: _numbers(rows,key), distances, xyz[:,1], pitch, roll,
                         suspension, vz, usable)
        if lean is None:
            usable &= balanced
            road_roll = roll
            axle_banks = None
        else:
            front, rear = lean
            # A kerb or axle articulation can tilt one axle independently. Accept
            # loaded cornering when both provide the same signed road-bank estimate.
            agree = (abs(front-rear) <= np.deg2rad(.75)) & ((front*rear >= 0.) | balanced)
            road_roll = roll - np.where(agree, .5*(front+rear), 0.)
            usable &= agree | balanced
            axle_banks = np.degrees(np.arctan(np.tan(roll-lean)*np.cos(delta)/np.cos(pitch)
                                              + np.tan(pitch)*np.sin(delta)))
        cross_slope = (np.tan(road_roll)*np.cos(delta)/np.cos(pitch)
                       + np.tan(pitch)*np.sin(delta))
        for lo, hi in _runs(usable):
            if hi-lo<4 or t[hi-1]-t[lo]<.10:
                continue
            valid = (stations>=distances[lo]) & (stations<=distances[hi-1])
            angles = median_filter(np.degrees(np.arctan(cross_slope[lo:hi])), size=3, mode='nearest')
            bank[valid] = np.interp(stations[valid], distances[lo:hi], angles)
        breaks = .5*(distances[1:]+distances[:-1])[~continuous[1:]]
        period = None
        if closed:
            join = np.linalg.norm(xyz[0]-xyz[-1])
            if join <= 3. and np.cos(heading[-1]-heading[0]) > .98:
                period = length+np.linalg.norm(xyz[0,[0,2]]-xyz[-1,[0,2]])
        result.bank_interpolated = _interpolate_bank(stations, bank, distances, breaks, axle_banks, period)
        return result

    def height_at(self, station, left_offset_m=0.):
        """Local surface plane, at reference ride height. Unknown crossfall propagates."""
        center = np.interp(station, self.stations, self.elevation)
        if not left_offset_m:
            return float(center)
        bank = np.interp(station, self.stations, self.bank)
        return float(center - left_offset_m*np.tan(np.radians(bank)))

    def describe(self, station, curvature):
        i = int(np.clip(np.searchsorted(self.stations, station), 1, len(self.stations)-1))
        if station-self.stations[i-1] < self.stations[i]-station:
            i -= 1
        if not np.isfinite(self.elevation[i]):
            return 'Surface elevation unavailable'
        label = f'Elevation {self.elevation[i]:.1f} m  ·  Grade {self.grade[i]:+.1f}%'
        angle = self.bank[i]
        if not np.isfinite(angle):
            return label+'  ·  Bank unknown'
        side = 'right' if angle>0 else 'left'
        if abs(angle)<1.5:
            bank = 'near level'
        elif abs(curvature)<.003:
            bank = f'{side} edge high'
        else:
            bank = 'banked into turn' if curvature*angle>0 else 'off-camber'
        source = 'Interpolated bank' if self.bank_interpolated[i] else 'Est. bank'
        return label+f'  ·  {source} {abs(angle):.1f}° ({bank})'
