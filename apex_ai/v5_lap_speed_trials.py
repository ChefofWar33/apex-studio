"""Session-local speed-plan experiments, scored over complete laps."""
from statistics import median


class LapSpeedTrials:
    def __init__(self,length):
        self.length=length
        self.best_kmh=0.
        self.offset_kmh=0.
        self.step_kmh=1.
        self.best_seconds=None
        self.samples=[]
        self.previous=None
        self.valid=False
        self.context=None
        self.message='Collecting two baseline laps'

    def interrupt(self):
        self.previous=None
        self.valid=False

    def result(self,seconds,clean=True):
        if not clean:
            self.samples=[]
            self.offset_kmh=self.best_kmh
            self.step_kmh=max(.25,self.step_kmh/2.)
            self.message='Incident: restored best plan; collecting a clean lap'
            return
        self.samples.append(seconds)
        if len(self.samples)<2:
            self.message='Confirming speed plan with a second lap'
            return
        measured=median(self.samples)
        repeatable=self.best_seconds is None or max(self.samples)<=self.best_seconds+.017
        self.samples=[]
        if self.best_seconds is None or (repeatable and measured<=self.best_seconds+.017):
            self.best_seconds=min(self.best_seconds or measured,measured)
            self.best_kmh=self.offset_kmh
            self.offset_kmh=round(self.best_kmh+self.step_kmh,3)
            self.message='Kept speed plan; testing the next increase'
        else:
            self.offset_kmh=self.best_kmh
            self.step_kmh=max(.25,self.step_kmh/2.)
            self.message='Slower: restored best plan; collecting a clean lap'
        # After rollback, reconfirm the restored plan before another trial.

    def observe(self,frame,*,clean,enabled,context):
        if context!=self.context:
            self.__init__(self.length)
            self.context=context
        if not enabled:
            self.interrupt()
            self.samples=[]
            return None
        old=self.previous
        lap=int(frame.lap_no)
        timer=frame.cur_lap_time
        tick=frame.timestamp_ms
        event=None
        if old:
            old_lap,old_timer,old_tick=old
            dt=((tick-old_tick)&0xffffffff)/1000.
            if lap==old_lap+1 and 0<dt<=.12 and timer<=.5:
                if self.valid:
                    seconds=old_timer+dt-timer
                    self.result(seconds)
                    event=dict(lap=old_lap,seconds=round(seconds,6),average_kmh=self.length/seconds*3.6,
                               **self.snapshot())
                self.valid=clean
            elif lap!=old_lap or not 0<=dt<=.12 or timer<old_timer:
                self.valid=False
                self.samples=[]
            if not clean and self.valid:
                self.valid=False
                self.result(0.,False)
                event=dict(lap=lap,incident=True,**self.snapshot())
        else:
            self.valid=clean and timer<=.12
        self.previous=(lap,timer,tick)
        return event

    def snapshot(self):
        return dict(offset_kmh=self.offset_kmh,best_offset_kmh=self.best_kmh,step_kmh=self.step_kmh,
                    best_average_kmh=(self.length/self.best_seconds*3.6 if self.best_seconds else None),
                    confirming_laps=len(self.samples),message=self.message)
