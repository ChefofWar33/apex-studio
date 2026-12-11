"""Physical-input priority for APEX's autonomous driving mode.

No F7, manual latching or reliance on the game's own virtual-controller
telemetry. Before APEX creates its ViGEm virtual Xbox device, we enumerate
existing physical XInput and WinMM joystick slots. Slots that only appear
*after* the virtual device is created are never treated as human input.

This module does not issue any gamepad commands or require
internet access. Call the existing neutral_pad once on human takeover and
stop pad.update() calls until the human controls become neutral again.
"""
from __future__ import annotations
from dataclasses import dataclass, field
from pathlib import Path
import csv
import ctypes
import json
import os
import sys
import time
from datetime import datetime, timezone


# XInput constants from Microsoft XInput 1.x.
class XINPUT_GAMEPAD(ctypes.Structure):
    _fields_=[('wButtons',ctypes.c_ushort),('bLeftTrigger',ctypes.c_ubyte),
             ('bRightTrigger',ctypes.c_ubyte),('sThumbLX',ctypes.c_short),
             ('sThumbLY',ctypes.c_short),('sThumbRX',ctypes.c_short),
             ('sThumbRY',ctypes.c_short)]

class XINPUT_STATE(ctypes.Structure):
    _fields_=[('dwPacketNumber',ctypes.c_uint32),('Gamepad',XINPUT_GAMEPAD)]

class JOYINFOEX(ctypes.Structure):
    _fields_=[('dwSize',ctypes.c_uint32),('dwFlags',ctypes.c_uint32),
             ('dwXpos',ctypes.c_uint32),('dwYpos',ctypes.c_uint32),
             ('dwZpos',ctypes.c_uint32),('dwRpos',ctypes.c_uint32),
             ('dwUpos',ctypes.c_uint32),('dwVpos',ctypes.c_uint32),
             ('dwButtons',ctypes.c_uint32),('dwButtonNumber',ctypes.c_uint32),
             ('dwPOV',ctypes.c_uint32),('dwReserved1',ctypes.c_uint32),
             ('dwReserved2',ctypes.c_uint32)]


@dataclass(frozen=True)
class HumanSample:
    source:str='none'
    steer:float=0.0
    throttle:float=0.0
    brake:float=0.0
    buttons:int=0
    active:bool=False
    held_keys:tuple=field(default_factory=tuple)
    magnitude:float=0.0


class WindowsPhysicalDevices:
    """Enumerate only slots present before our virtual pad is registered.

    XInput devices: Xbox pads or pads translated by Steam Input / DS4Windows.
    WinMM: additional DirectInput-compatible controllers (including some
    PlayStation HID devices). Keyboard: WASD and the up/left/right arrows while focused.
    Native DualSense/other HID devices not exposed to XInput or WinMM will be
    reported as undetected rather than silently mixing virtual and human input.
    """
    def __init__(self, xinput=None, winmm=None, keyboard=None):
        self._xinput=xinput if xinput is not None else self._load_xinput()
        self._winmm=winmm if winmm is not None else self._load_winmm()
        self._keyboard=keyboard if keyboard is not None else self._load_keyboard()
        self.physical_xinput={slot for slot in range(4) if self._read_xinput(slot) is not None}
        self.physical_winmm={slot for slot in range(16) if self._read_winmm(slot) is not None}
        self.virtual_xinput=set();self.virtual_winmm=set()
        self.passthrough=(0,0,0,0)  # buttons, left Y, right X/Y
        self.virtual_known=False
        self._winmm_baseline={slot:self._read_winmm(slot) for slot in self.physical_winmm}

    @staticmethod
    def _load_xinput():
        if sys.platform!='win32':return None
        for library in ('xinput1_4.dll','xinput1_3.dll','xinput9_1_0.dll'):
            try:
                dll=ctypes.WinDLL(library)
                fn=dll.XInputGetState
                fn.argtypes=[ctypes.c_uint32,ctypes.POINTER(XINPUT_STATE)]
                fn.restype=ctypes.c_uint32
                return fn
            except (OSError,AttributeError):continue
        return None

    @staticmethod
    def _load_winmm():
        if sys.platform!='win32':return None
        try:
            dll=ctypes.WinDLL('winmm.dll')
            fn=dll.joyGetPosEx
            fn.argtypes=[ctypes.c_uint32,ctypes.POINTER(JOYINFOEX)]
            fn.restype=ctypes.c_uint32
            return fn
        except (OSError,AttributeError):return None

    @staticmethod
    def _load_keyboard():
        if sys.platform!='win32':return None
        try:
            # These queries return immediately. Keeping the GIL avoids seven
            # reacquisition waits behind the learning worker on each frame.
            # Win64 shares one calling convention. Keep stdcall on Win32.
            library=(ctypes.PyDLL('user32.dll') if ctypes.sizeof(ctypes.c_void_p)==8
                     else ctypes.windll.user32)
            fn=library.GetAsyncKeyState
            fn.argtypes=[ctypes.c_int]
            fn.restype=ctypes.c_short
            return fn
        except (OSError,AttributeError):return None

    def _read_xinput(self,slot):
        if self._xinput is None:return None
        state=XINPUT_STATE()
        try:
            err=self._xinput(slot,ctypes.byref(state))
            if err:return None
            g=state.Gamepad
            return (int(g.sThumbLX),int(g.sThumbLY),int(g.bRightTrigger),
                    int(g.bLeftTrigger),int(g.wButtons),int(g.sThumbRX),int(g.sThumbRY))
        except Exception:return None

    def _read_winmm(self,slot):
        if self._winmm is None:return None
        state=JOYINFOEX()
        state.dwSize=ctypes.sizeof(JOYINFOEX)
        state.dwFlags=0xFF # JOY_RETURNALL
        try:
            if self._winmm(slot,ctypes.byref(state))!=0:return None
            return (int(state.dwXpos),int(state.dwYpos),int(state.dwZpos),
                    int(state.dwRpos),int(state.dwUpos),int(state.dwVpos),
                    int(state.dwButtons))
        except Exception:return None

    def virtual_created(self):
        self.virtual_xinput={slot for slot in range(4)
                              if self._read_xinput(slot) is not None and slot not in self.physical_xinput}
        self.virtual_winmm={slot for slot in range(16)
                            if self._read_winmm(slot) is not None and slot not in self.physical_winmm}
        self.virtual_known=True

    def description(self):
        return (f'physical XInput slots={sorted(self.physical_xinput)}; '
                f'physical WinMM slots={sorted(self.physical_winmm)}; '
                f'virtual XInput slots={sorted(self.virtual_xinput)}; '
                f'virtual WinMM slots={sorted(self.virtual_winmm)}; '
                'keyboard driving keys enabled')

    @staticmethod
    def _xinput_sample(slot,value):
        lx,ly,rt,lt,buttons,rx,ry=value
        steer=max(-1.,min(1.,lx/32767.))
        throttle=max(0.,min(1.,rt/255.))
        brake=max(0.,min(1.,lt/255.))
        active=abs(lx)>5400 or rt>24 or lt>24
        return HumanSample(f'XInput physical #{slot}',steer,throttle,brake,
                           buttons,active,(),max(abs(steer),throttle,brake))

    @staticmethod
    def _winmm_sample(slot,value,base):
        # Legacy joystick layout: X steering and Z combined pedals, measured
        # against the neutral sample taken before the virtual pad exists.
        steer=max(-1.,min(1.,(value[0]-base[0])/32767.))
        pedal=max(-1.,min(1.,(value[2]-base[2])/32767.))
        active=abs(value[0]-base[0])>.17*65535 or abs(value[2]-base[2])>.17*65535
        return HumanSample(f'WinMM physical #{slot}',steer,max(0.,-pedal),max(0.,pedal),
                           value[6],active,(),max(abs(steer),abs(pedal)))

    def _keyboard_sample(self):
        if self._keyboard is None:return HumanSample()
        keys={'W':0x57,'A':0x41,'S':0x53,'D':0x44,'LEFT':0x25,
              'RIGHT':0x27,'UP':0x26}
        held=tuple(name for name,key in keys.items()
                   if self._keyboard(key)&0x8000)
        if not held:return HumanSample()
        left='A' in held or 'LEFT' in held
        right='D' in held or 'RIGHT' in held
        steer=float(right)-float(left)
        throttle=float('W' in held or 'UP' in held)
        brake=float('S' in held)
        return HumanSample('keyboard',steer,throttle,brake,0,True,held,1.)

    def poll(self,focused=True):
        self.poll_timing=dict(manual_keyboard_ms=0.,manual_xinput_ms=0.,manual_winmm_ms=0.)
        self.passthrough=(0,0,0,0)
        if not focused:return HumanSample()
        start=time.perf_counter_ns()
        keyboard=self._keyboard_sample()
        self.poll_timing["manual_keyboard_ms"]=(time.perf_counter_ns()-start)/1e6
        if keyboard.active:return keyboard
        start=time.perf_counter_ns()
        try:
            for slot in sorted(self.physical_xinput):
                if slot in self.virtual_xinput:continue
                raw=self._read_xinput(slot)
                if raw is None:continue
                sample=self._xinput_sample(slot,raw)
                if sample.active:return sample
                _,ly,_,_,buttons,rx,ry=raw
                held,old_y,old_rx,old_ry=self.passthrough
                self.passthrough=(held|buttons,ly or old_y,rx or old_rx,ry or old_ry)
        finally:
            self.poll_timing["manual_xinput_ms"]=(time.perf_counter_ns()-start)/1e6
        start=time.perf_counter_ns()
        try:
            for slot in sorted(self.physical_winmm):
                if slot in self.virtual_winmm:continue
                current=self._read_winmm(slot)
                if current is None:continue
                sample=self._winmm_sample(slot,current,self._winmm_baseline[slot])
                if sample.active:return sample
        finally:
            self.poll_timing["manual_winmm_ms"]=(time.perf_counter_ns()-start)/1e6
        return HumanSample()


class SeamlessHumanPriority:
    """Automatic ownership handoff; 70ms neutral debounce to suppress drift."""
    def __init__(self,device=None,release_delay_s=.07,*,idle_poll_frames=1):
        self.devices=device if device is not None else WindowsPhysicalDevices()
        self.release_delay_s=float(release_delay_s)
        self.active=False;self.last_input_at=None
        self.entered=False;self.exited=False
        self.sample=HumanSample()
        self.last_active_sample=HumanSample()
        self.idle_poll_frames=max(1,int(idle_poll_frames))
        self._idle_frame=0
        self.polled_this_frame=False

    def virtual_created(self):self.devices.virtual_created()

    def poll(self,now,focused=True):
        self.entered=self.exited=False
        self.polled_this_frame=False
        if not self.active:
            due=self._idle_frame==0
            self._idle_frame=(self._idle_frame+1)%self.idle_poll_frames
            if not due and focused:
                self.devices.poll_timing=dict(manual_keyboard_ms=0.,manual_xinput_ms=0.,manual_winmm_ms=0.)
                return False
        self.polled_this_frame=True
        current=self.devices.poll(focused)
        self.sample=current
        if current.active:
            self.last_input_at=float(now)
            self.last_active_sample=current
            if not self.active:self.entered=True
            self.active=True
        elif self.active and self.last_input_at is not None and float(now)-self.last_input_at>=self.release_delay_s:
            self.active=False;self.exited=True
            self._idle_frame=0
        return self.active


class ManualTelemetry:
    """Separate physical-input audit stream; original UDP remains uninterrupted."""
    COLUMNS=('monotonic_s','utc','lap_no','lap_time_s','speed_kmh','pos_x','pos_z',
             'yaw','yaw_rate','gear','model_generation','reference_deviation_m',
             'physical_source','physical_steer','physical_throttle','physical_brake',
             'physical_buttons','held_keys','physical_input_active',
             'game_steer','game_throttle','game_brake')
    def __init__(self,folder):
        path=Path(folder);path.mkdir(parents=True,exist_ok=True)
        self.csv_file=(path/'human_override_telemetry.csv').open('a',newline='',encoding='utf-8')
        self.writer=csv.DictWriter(self.csv_file,fieldnames=self.COLUMNS)
        if self.csv_file.tell()==0:self.writer.writeheader()
        self.events=(path/'human_override_events.jsonl').open('a',encoding='utf-8')
        self.counter=0

    def event(self,kind,now,sample=None,reason=''):
        sample=sample or HumanSample()
        item={'event':kind,'monotonic_s':float(now),
              'utc':datetime.now(timezone.utc).isoformat(),
              'source':sample.source,'reason':str(reason),
              'manual_input':sample.__dict__}
        self.events.write(json.dumps(item,default=list)+'\n');self.events.flush()

    def record(self,now,frame,sample,model_id='',distance=0.):
        self.writer.writerow({
            'monotonic_s':round(float(now),5),
            'utc':datetime.now(timezone.utc).isoformat(),
            'lap_no':frame.lap_no,'lap_time_s':frame.cur_lap_time,
            'speed_kmh':frame.speed_kmh,'pos_x':frame.pos_x,'pos_z':frame.pos_z,
            'yaw':frame.yaw,'yaw_rate':frame.angvel_y,'gear':frame.gear,
            'model_generation':model_id,'reference_deviation_m':distance,
            'physical_source':sample.source,'physical_steer':sample.steer,
            'physical_throttle':sample.throttle,'physical_brake':sample.brake,
            'physical_buttons':sample.buttons,'held_keys':'+'.join(sample.held_keys),
            'physical_input_active':sample.active,
            'game_steer':frame.steer/127.,'game_throttle':frame.accel/255.,
            'game_brake':frame.brake/255.})
        self.counter+=1
        if self.counter%15==0:self.csv_file.flush()

    def close(self):
        self.csv_file.flush();self.csv_file.close();self.events.flush();self.events.close()
