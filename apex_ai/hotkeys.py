"""Global Windows hotkeys for the map, driving, recording and calibration."""
from __future__ import annotations
import sys,threading
KEYS={f'F{i}':0x70+i-1 for i in range(6,12)}
class GlobalHotkeys:
    def __init__(self,notify):
        self.notify=notify;self.stop=None;self.worker=None;self.calibration_key='F6'
    def start(self,toggle='F8',record='F9'):
        self.close()
        if toggle==record or any(v not in KEYS for v in (toggle,record)):
            raise ValueError('Use two distinct hotkeys from F6–F11')
        self.calibration_key=next(k for k in ('F6','F10','F11') if k not in (toggle,record,'F7'))
        if sys.platform!='win32':return
        self.stop=threading.Event();self.worker=threading.Thread(target=self._run,
            args=(toggle,record,self.stop),daemon=True,name='APEX-Hotkeys');self.worker.start()
    def close(self):
        if self.stop:self.stop.set()
        if self.worker and self.worker.is_alive():self.worker.join(timeout=.5)
        self.stop=None;self.worker=None
    def _run(self,toggle,record,stop):
        import ctypes
        from ctypes import wintypes
        u=ctypes.windll.user32;msg=wintypes.MSG();PM_REMOVE=1;WM_HOTKEY=0x0312
        u.PeekMessageW(ctypes.byref(msg),None,0,0,PM_REMOVE)
        binds=((1,toggle,'toggle'),(2,record,'record_toggle'),(3,'F7','toggle_map'),
               (4,self.calibration_key,'calibration_toggle'))
        registered=[]
        try:
            for ident,key,kind in binds:
                if u.RegisterHotKey(None,ident,0x4000,KEYS[key]):registered.append(ident)
                else:self.notify('log',key+' could not register (already in use)')
            while not stop.is_set():
                while u.PeekMessageW(ctypes.byref(msg),None,0,0,PM_REMOVE):
                    if msg.message==WM_HOTKEY and int(msg.wParam) in registered:
                        self.notify(binds[int(msg.wParam)-1][2],None)
                stop.wait(.010)
        finally:
            for ident in registered:u.UnregisterHotKey(None,ident)
