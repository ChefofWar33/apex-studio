"""Maximum observed engine power per whole RPM, with continuous interpolation."""
from bisect import bisect_left, bisect_right
from collections import deque
from heapq import nlargest
import math
import time
from scipy.interpolate import PchipInterpolator


class PowertrainDiscovery:
    def __init__(self, shift=None, *, shift_control=False):
        self.shift_control=shift_control
        shift=shift or {}
        self.curve={}
        for rpm,watts in shift.get('power_w_by_rpm',{}).items():
            key=str(round(float(rpm)))
            self.curve[key]=max(self.curve.get(key,0.),float(watts))
        self.rpms=sorted(float(k) for k in self.curve)
        self.watts=[self.curve[str(int(r))] for r in self.rpms]
        self.peak_watts=max(self.watts,default=0.)
        self.upper_rpm=float(shift.get('observed_upper_rpm') or 0.)
        self._direct_samples=shift.get('power_sample_mode') in ('first_rpm','max_rpm') or not shift.get('power_w_by_rpm')
        self._smooth_radius=1.25*max(75.,max(self.rpms,default=self.upper_rpm)*.01)
        self._fit_dirty=True
        self._fit=None
        self._fit_rpms=[]
        self._fit_watts=[]
        self._band_anchors=None
        self._dirty_bands=set()
        self.last_power_fit_ms=0.
        self.gear=None
        self.gear_since=None
        self.previous_ms=None
        self.recent=deque()
        self.cut=False
        self.last_brake_ms=None

    def interrupt(self):
        self.gear=None
        self.gear_since=None
        self.previous_ms=None
        self.recent.clear()
        self.cut=False

    def observe(self,frame,now_ms,*,learn=True):
        """Inspect every fresh tick; retain a new RPM or a higher power at that RPM."""
        now_ms=int(now_ms)&0xffffffff
        self.cut=False
        if self.previous_ms==now_ms:return None
        if self.previous_ms is not None and not 0<((now_ms-self.previous_ms)&0xffffffff)<=120:
            self.interrupt()
        self.previous_ms=now_ms
        if getattr(frame,'brake',0)>5:
            self.last_brake_ms=now_ms
        if self.gear!=frame.gear:
            self.gear=frame.gear;self.gear_since=now_ms;self.recent.clear()
        rpm=float(frame.rpm);maximum=float(frame.max_rpm)
        power=float(getattr(frame,'engine_power_w',float('nan')))
        powered=(1<=frame.gear<=10 and frame.speed_mps>3. and maximum>0.
                 and math.isfinite(rpm) and 700.<rpm<=maximum*1.02
                 and getattr(frame,'accel',0)>=250 and getattr(frame,'brake',0)<=5
                 and math.isfinite(power))
        # Gear changes and clutch torque cuts are not limiter observations.
        if not powered:
            self.recent.clear()
            return None
        if ((now_ms-self.gear_since)&0xffffffff)<200:return None
        while self.recent and ((now_ms-self.recent[0][0])&0xffffffff)>700:self.recent.popleft()
        if power<0. and rpm>.70*maximum:
            recent_braking=(self.last_brake_ms is not None and
                            ((now_ms-self.last_brake_ms)&0xffffffff)<350)
            if (recent_braking or getattr(frame,'az',0.) < -.5*9.80665
                    or self.upper_rpm>0. and rpm<.9*self.upper_rpm):
                return None
            self.cut=True
            ceiling=min(maximum,max([rpm]+[r for _,r in self.recent]))
            if learn:self.upper_rpm=max(self.upper_rpm,ceiling)
            return None
        if power<=0.:return None
        self.recent.append((now_ms,rpm))
        if not learn:return None
        key=str(round(rpm))
        previous=self.curve.get(key)
        if previous is not None and (self.shift_control or power<=previous):return None
        self.curve[key]=power
        at=bisect_left(self.rpms,float(key))
        if previous is None:
            self.rpms.insert(at,float(key));self.watts.insert(at,power)
        else:
            self.watts[at]=power
        self.peak_watts=max(self.peak_watts,power)
        if self._band_anchors is not None:
            self._dirty_bands.add(self._power_band(float(key)))
        self._fit_dirty=True
        return key,power

    def has_power_above(self,rpm,reported_limit):
        """Check for a span of measured power that contradicts a possible limiter."""
        if self.peak_watts<=0.:
            return False
        first=bisect_left(self.rpms,rpm+.02*reported_limit)
        stop=bisect_right(self.rpms,reported_limit)
        span=.01*reported_limit
        if stop-first<5 or self.rpms[stop-1]-self.rpms[first]<span:
            return False
        strong=.50*self.peak_watts
        highest=None
        count=0
        for index in range(stop-1,first-1,-1):
            if self.watts[index]<strong:
                continue
            speed=self.rpms[index]
            if highest is None:
                highest=speed
            count+=1
            if count>=5 and highest-speed>=span:
                return True
        return False

    def smoothed_power_at(self,rpm):
        """Fit the retained maxima with the previous smooth envelope, joining gaps."""
        if not self._direct_samples:
            return self.power_at(rpm)
        if not self.rpms or not self.rpms[0]<=rpm<=self.rpms[-1]:
            return None
        if self._fit_dirty:
            start=time.perf_counter_ns()
            self._build_power_fit()
            self.last_power_fit_ms+=(time.perf_counter_ns()-start)/1e6
        if self.shift_control:
            max_gap=8*self._smooth_radius
            at=bisect_left(self._fit_rpms,rpm)
            if (not self._fit_rpms
                    or (0<at<len(self._fit_rpms) and self._fit_rpms[at]-self._fit_rpms[at-1]>max_gap
                        and rpm!=self._fit_rpms[at])
                    or rpm<self._fit_rpms[0] or rpm>self._fit_rpms[-1]):
                # The smoother needs five points per band. Sparse but nearby
                # measurements can still support a bounded shift comparison.
                sample=bisect_left(self.rpms,rpm)
                if self.rpms[sample]==rpm:
                    return self.watts[sample]
                if self.rpms[sample]-self.rpms[sample-1]<=max_gap:
                    return self.power_at(rpm)
                return None
        if not self._fit_rpms:
            return None
        rpm=max(self._fit_rpms[0],min(rpm,self._fit_rpms[-1]))
        watts=float(self._fit(rpm)) if self._fit is not None else self._fit_watts[0]
        return max(0.,watts)

    def _power_band(self,rpm):
        return math.floor(rpm/(2*self._smooth_radius))

    def _build_power_fit(self):
        if self._band_anchors is None:
            self._band_anchors={}
            self._dirty_bands.update(map(self._power_band,self.rpms))
        # A new maximum or RPM can only change its own band's ten highest points.
        for band in self._dirty_bands:
            lo=bisect_left(self.rpms,band,key=self._power_band)
            hi=bisect_right(self.rpms,band,lo=lo,key=self._power_band)
            if hi-lo>=5:
                highest=nlargest(10,zip(self.watts[lo:hi],self.rpms[lo:hi]))
                self._band_anchors[band]=(sum(rpm for _,rpm in highest)/len(highest),
                                          sum(watts for watts,_ in highest)/len(highest))
        self._dirty_bands.clear()
        anchors=[self._band_anchors[band] for band in sorted(self._band_anchors)]
        if len(anchors)>1:
            if self.rpms[0]<anchors[0][0]:
                anchors.insert(0,(self.rpms[0],self.watts[0]))
            if self.rpms[-1]>anchors[-1][0]:
                anchors.append((self.rpms[-1],self.watts[-1]))
        elif not anchors and not self.shift_control:
            # Sparse observations still form one connected curve. Dense
            # regions keep the existing smoothing instead of joining every dot.
            anchors=list(zip(self.rpms,self.watts))
        elif len(self.rpms)>1 and not self.shift_control:
            centre=anchors[0]
            anchors=[(self.rpms[0],self.watts[0]),centre,
                     (self.rpms[-1],self.watts[-1])]
            anchors=sorted(set(anchors))

        rpms=[rpm for rpm,_ in anchors]
        watts=[watts for _,watts in anchors]
        self._fit_dirty=False
        if rpms==self._fit_rpms and watts==self._fit_watts:
            return
        self._fit_rpms=rpms
        self._fit_watts=watts
        self._fit=None
        if len(anchors)>1:
            # Preserve the prior smooth fitting style, but interpolate across
            # every gap instead of splitting the curve into separate lines.
            self._fit=PchipInterpolator(self._fit_rpms,self._fit_watts,extrapolate=False)

    def power_at(self,rpm):
        """No per-frame sorting or repeated sample accumulation."""
        if not self.rpms:return None
        at=bisect_left(self.rpms,rpm)
        if at==0:return self.watts[0]
        if at==len(self.rpms):return self.watts[-1]
        a,b=self.rpms[at-1:at+1];ga,gb=self.watts[at-1:at+1]
        return ga+(gb-ga)*(rpm-a)/(b-a)
