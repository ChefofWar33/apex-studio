"""Qualify complete, clean mini-sectors before raising the vehicle grip curve."""
from bisect import bisect_right
from collections import deque

from .v5_sector_grip import CLOSE_MEAN_M, CLOSE_MAX_M, CONFIRM_MS


class GripCurveTrials:
    def __init__(self,gates):
        self.gates=gates
        self.reset()

    def reset(self):
        self.previous=None
        self.duration=self.error_sum=self.maximum=0.
        self.complete=False
        self.pending=deque()

    def observe(self,frame,station,error,clean):
        tick=frame.timestamp_ms
        lap=int(frame.lap_no)
        mini=min(len(self.gates)-1,max(1,bisect_right(self.gates,station)))
        old=self.previous
        dt=((tick-old[3])&0xffffffff)/1000. if old else 0.
        if not clean or old is None or not 0<dt<=.12:
            if old is not None and tick==old[3] and clean:return []
            self.reset()
            self.previous=(lap,mini,station,tick,abs(error))
            return []
        old_lap,old_mini,old_station,_,old_error=old
        error=abs(error)
        same=lap==old_lap and mini==old_mini and station>=old_station
        following=(lap==old_lap and mini==old_mini+1 or
                   lap==old_lap+1 and mini==1 and old_mini==len(self.gates)-1)
        if same:
            self.duration+=dt
            self.error_sum+=dt*(old_error+error)/2
            self.maximum=max(self.maximum,old_error,error)
        elif following:
            end=station+(self.gates[-1] if lap!=old_lap else 0.)
            fraction=(self.gates[old_mini]-old_station)/max(1e-9,end-old_station)
            fraction=max(0.,min(1.,fraction))
            crossing_error=old_error+fraction*(error-old_error)
            self.duration+=dt*fraction
            self.error_sum+=dt*fraction*(old_error+crossing_error)/2
            self.maximum=max(self.maximum,old_error,crossing_error)
            if (self.complete and self.duration>0 and self.error_sum/self.duration<=CLOSE_MEAN_M
                    and self.maximum<=CLOSE_MAX_M):
                self.pending.append((tick,old_mini))
            self.duration=dt*(1-fraction)
            self.error_sum=self.duration*(crossing_error+error)/2
            self.maximum=max(crossing_error,error)
            self.complete=True
        else:
            self.reset()
        self.previous=(lap,mini,station,tick,error)
        qualified=[]
        while self.pending and ((tick-self.pending[0][0])&0xffffffff)>=CONFIRM_MS:
            qualified.append(self.pending.popleft()[1])
        return qualified
