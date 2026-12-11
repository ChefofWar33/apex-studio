"""Windows supervisor for the APEX 5 closed-loop driving process."""
from __future__ import annotations
from datetime import datetime
from pathlib import Path
import json,subprocess,sys,threading
from .paths import DATA,ROOT,RUNS,ensure_dirs
from .v5_track import ReferencePath
from .live_frames import open_receiver

class ControllerRunner:
    def __init__(self,notify):
        self.notify=notify;self.proc=None;self.stop_file=None;self.run_dir=None
        self.live_status={}
        self.frame_receiver=None
        self._lock=threading.RLock()
    def is_running(self):return self.proc is not None and self.proc.poll() is None
    def start(self,config,*,calibration=False):
        with self._lock:
            if self.is_running():return False,'APEX already active'
            ensure_dirs()
            if not calibration:
                file=Path(config.get('demonstration_file',''))
                if not file.is_absolute():file=ROOT/file
                try:ReferencePath(file)
                except Exception as exc:return False,'Reference lap invalid: '+str(exc)
            directory=DATA/'steering_calibration'/'runs' if calibration else RUNS
            run=directory/datetime.now().strftime('%Y%m%d_%H%M%S_%f');run.mkdir(parents=True,exist_ok=True)
            stop=run/'STOP.signal'
            args=[sys.executable,'-u',str(ROOT/'apex_ai'/'runtime.py'),'--stop-file',str(stop),'--',
                  str(ROOT/'apex_ai'/('v5_steering_calibration_run.py' if calibration else 'v5_driver.py')),
                  '--port',str(config['telemetry_port']),'--log',str(run/'drive.csv')]
            args.extend(['--output',str(run/'candidate.json')] if calibration else ['--reference',str(file)])
            if self.frame_receiver:self.frame_receiver.close()
            try:self.frame_receiver=None if calibration else open_receiver()
            except OSError:self.frame_receiver=None
            if self.frame_receiver:args.extend(['--display-port',str(self.frame_receiver.getsockname()[1])])
            try:
                self.proc=subprocess.Popen(args,cwd=str(ROOT),stdout=subprocess.PIPE,
                     stderr=subprocess.STDOUT,stdin=subprocess.DEVNULL,text=True,bufsize=1,
                     encoding='utf-8',errors='replace',creationflags=getattr(subprocess,'CREATE_NO_WINDOW',0))
            except Exception as e:
                if self.frame_receiver:self.frame_receiver.close();self.frame_receiver=None
                return False,str(e)
            self.live_status={}
            self.run_dir=run;self.stop_file=stop
            threading.Thread(target=self._read,args=(self.proc,run,calibration),daemon=True,name='APEX-Control-Output').start()
            self.notify('started',str(run));return True,'APEX 5 started'
    def _read(self,process,run,calibration=False):
        try:
            with (run/'console.log').open('w',encoding='utf8') as f:
                for line in process.stdout:
                    prefix='[APEX5 CALIBRATION] ' if calibration else '[APEX5 LIVE] '
                    if line.startswith(prefix):
                        status=json.loads(line.removeprefix(prefix))
                        with self._lock:
                            if self.proc is process:self.live_status=status
                        if calibration:
                            f.write(line);f.flush()
                        continue
                    f.write(line);f.flush();self.notify('log',line.rstrip()[-800:])
        except Exception as e:self.notify('log','Controller output error: '+str(e))
        finally:
            result=process.wait()
            with self._lock:
                if self.proc is process and self.frame_receiver:
                    self.frame_receiver.close()
                    self.frame_receiver=None
            self.notify('exited',{'exit_code':result,'run_dir':str(run)} if calibration else result)
    def stop(self,emergency=False):
        with self._lock:
            if not self.is_running():return False
            proc=self.proc
            if emergency:proc.terminate()
            else:
                try:self.stop_file.touch()
                except OSError:proc.terminate()
                def watchdog():
                    try:proc.wait(timeout=8)
                    except subprocess.TimeoutExpired:
                        if proc.poll() is None:proc.terminate()
                threading.Thread(target=watchdog,daemon=True).start()
            return True
