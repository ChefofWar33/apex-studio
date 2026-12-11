"""Minimal APEX 5 GUI backend. No legacy neural studio or driving-policy UI."""
from __future__ import annotations
from collections import deque
from pathlib import Path
import socket,threading,time,json
from .fh6_telemetry import parse_packet
from .v5_control import SteeringController
from .settings import load as load_settings,save as save_settings
from .runner import ControllerRunner
from .hotkeys import GlobalHotkeys
from .v5_laps import LapRecorder
from .v5_library import laps,sessions,reference_tracks,delete_lap_files,delete_sessions
from .v5_vehicle import load_profile,list_vehicles,vehicle_key
from .v5_track import ReferencePath
from .v5_portability import export_bundle,import_bundle
from .v5_vehicle_saves import learning_workspace, save_values, load_values, reset_values

class ApexBackend:
    def __init__(self,notify):
        self._learning_workspace=learning_workspace(owner=True)
        self._learning_workspace.__enter__()
        self.notify=notify;self.settings=load_settings();self.runner=ControllerRunner(self._event)
        self.calibration_runner=ControllerRunner(self._calibration_event)
        self.recorder=None;self.hotkeys=GlobalHotkeys(self._event)
        self.last_run=None
        self._telemetry_lock=threading.RLock()
        self._monitor=None
        self.manual_session_enabled=False
        self._monitor_retry=0.
        self._monitor_error=None
        self._closed=False
        selected=Path(self.settings.get('demonstration_file') or '')
        if selected.is_file():
            try:
                route=ReferencePath(selected)
                if route.meta.get('anna_baseline'):
                    from .v5_anna_baseline import ensure_reference_baseline
                    car=tuple(route.meta[k] for k in ('car_ordinal','car_pi','drivetrain'))
                    ensure_reference_baseline(selected,car)
            except (OSError,ValueError,KeyError,TypeError) as error:
                self.notify('log',f'Reference baseline unavailable: {error}')
        self.hotkeys.start(self.settings['toggle_hotkey'],self.settings['record_hotkey'])
    def _event(self,kind,value):
        # A disengage hotkey must not wait for Tk to finish drawing or reading.
        if kind=='toggle' and self.driving():
            self.stop_drive()
            self.notify('drive_stop_requested',None)
            return
        self.notify(kind,value)
    def shutdown(self):
        with self._telemetry_lock:
            self._closed=True
            self._close_monitor()
        self.hotkeys.close()
        if self.recorder and self.recorder.running:self.recorder.stop()
        self.runner.stop(emergency=True)
        self.calibration_runner.stop()
        for runner in (self.runner,self.calibration_runner):
            if runner.proc:
                try:runner.proc.wait(timeout=10)
                except Exception:pass
        self._learning_workspace.__exit__(None,None,None)
    def driving(self):return self.runner.is_running()
    def calibrating(self):return self.calibration_runner.is_running()
    def _calibration_event(self,kind,value):
        if kind=='exited' and value['exit_code']==0:
            from .v5_steering_calibration import CANDIDATE
            from .v5_track_awareness import atomic_json
            import json
            try:
                report=json.loads((Path(value['run_dir'])/'candidate.json').read_text(encoding='utf8'))
                atomic_json(CANDIDATE,report)
            except (OSError,ValueError) as exc:
                self.notify('log',f'Calibration result remains in its run folder: {exc}')
        self.notify('calibration_'+kind,value)
    def toggle_calibration(self):
        if self.calibrating():
            self.calibration_runner.stop()
            return 'Stopping steering calibration'
        return self.start_calibration()
    def start_calibration(self):
        with self._telemetry_lock:
            if self.driving() or self.recording():
                raise RuntimeError('Finish driving and recording before measuring steering.')
            self._close_monitor()
            result,msg=self.calibration_runner.start(self.settings,calibration=True)
            if not result:raise RuntimeError(msg)
            return 'Steering calibration started'
    def recording(self):return self.recorder is not None and self.recorder.running
    def save_vehicle_values(self,car,name):
        with self._telemetry_lock:return save_values(car,name)
    def reset_vehicle_values(self,car):
        with self._telemetry_lock:
            if self.driving() or self.recording() or self.calibrating():
                raise RuntimeError('Disengage Apex and finish steering calibration before resetting learned values.')
            anna=self.anna_reference_for(car)
            if anna:
                from .v5_anna_baseline import initialize
                from .v5_sector_records import reset_records
                reset_records(car)
                return initialize(anna,car)
            return reset_values(car)
    def anna_reference_for(self,car):
        path=Path(self.settings.get('demonstration_file') or '')
        if not path.is_file():return None
        route=ReferencePath(path)
        if (route.meta.get('anna_baseline') or {}).get('vehicle')==vehicle_key(*car):return path
        return None
    def load_vehicle_values(self,car,identifier):
        with self._telemetry_lock:
            if self.driving() or self.calibrating():
                raise RuntimeError('Disengage Apex and finish steering calibration before loading saved values.')
            return load_values(car,identifier)
    def initialize_reference_baseline(self,path,car):
        from .v5_anna_baseline import initialize
        with self._telemetry_lock:
            if self.driving() or self.recording() or self.calibrating():
                raise RuntimeError('Finish driving, recording and calibration before initializing an Anna baseline.')
            profile=initialize(path,car)
            self.settings=save_settings({**self.settings,'vehicle_model':list(car)})
            self.notify('vehicles_changed',None)
            return profile
    def _close_monitor(self):
        if self._monitor:
            self._monitor.close()
            self._monitor=None
        self._monitor_retry=0.

    def _open_monitor(self):
        if self.calibrating():return
        if self._monitor or time.monotonic()<self._monitor_retry:return
        sock=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
        try:
            sock.bind(('127.0.0.1',self.settings['telemetry_port']))
            sock.setblocking(False)
        except OSError as exc:
            sock.close()
            self._monitor_retry=time.monotonic()+1.
            if str(exc)!=self._monitor_error:self.notify('log',f'Telemetry listener retrying: {exc}')
            self._monitor_error=str(exc)
            return
        self._monitor=sock
        self._monitor_error=None

    def enable_manual_session(self,enabled):
        with self._telemetry_lock:
            self.manual_session_enabled=enabled
            if not enabled:self._close_monitor()
            elif not self.driving() and not self.recording():self._open_monitor()

    def manual_display_frame(self):
        # The driver keeps its direct UDP path. Yield the port before starting
        # either consumer, and reclaim it after it exits, including failures.
        if not self._telemetry_lock.acquire(blocking=False):return None
        try:
            if self._closed or not self.manual_session_enabled or self.driving() or self.calibrating():return None
            if self.recording():
                sample=self.recorder.latest_sample
                if sample is None:return None
                stamp,frame=sample
            else:
                self._open_monitor()
                if not self._monitor:return None
                packet=None
                for _ in range(256):
                    try:packet=self._monitor.recv(2048)
                    except BlockingIOError:break
                    except OSError:
                        self._close_monitor()
                        return None
                if not packet:return None
                stamp=time.perf_counter_ns()
                frame=parse_packet(packet)
            if frame is None or not frame.is_race_on:return None
            return stamp,frame
        finally:self._telemetry_lock.release()

    def save_setting(self,key,value):
        if key not in self.settings:raise ValueError('Unknown setting')
        next_config={**self.settings,key:value};self.settings=save_settings(next_config)
        if key=='telemetry_port':
            with self._telemetry_lock:self._close_monitor()
        if key.endswith('_hotkey'):
            self.hotkeys.start(self.settings['toggle_hotkey'],self.settings['record_hotkey'])
        return dict(self.settings)

    def apply_live_update(self):
        if not self.driving():return 'Current code will load when Apex starts driving.'
        from .live_update import stage_update
        request=stage_update(self.runner.run_dir)
        return f"Code {request['version']} staged; Apex will validate it and switch at a lap boundary."
    def delete_library_laps(self,track,selection=None):
        if self.driving() or self.recording() or self.manual_session_enabled:
            raise RuntimeError('Finish the active drive, recording or map session before deleting laps.')
        selected=track['laps'] if selection is None else selection
        paths={Path(item['path']).resolve() for item in selected}
        cfg=dict(self.settings)
        cfg['reference_history']=[p for p in cfg['reference_history'] if Path(p).resolve() not in paths]
        if cfg['demonstration_file'] and Path(cfg['demonstration_file']).resolve() in paths:
            cfg['demonstration_file']=''
        refs=dict(cfg['removed_reference_tracks'])
        names=dict(cfg['track_names'])
        if selection is None:
            for key in track.get('name_keys',[]):names.pop(key,None)
            for item in selected:refs.pop(item['meta'].get('reference_id'),None)
        else:
            survivors=[r for r in track['laps'] if Path(r['path']).resolve() not in paths]
            peers=[r['id'] for r in survivors if r['kind']=='Reference Lap' and r['complete']]
            linked={r['meta'].get('reference_id') for r in survivors}
            removed=[r['id'] for r in selected if r['kind']=='Reference Lap']
            if removed:
                identity=next((refs[k].get('identity',k) for k in linked if k in refs),removed[0])
                for k in linked:
                    if k in refs or k in removed:
                        refs[k]={'identity':identity,'refs':peers,'name':track['name']}
                for k in removed:names.pop('lap:'+k,None)
        cfg.update(track_names=names,removed_reference_tracks=refs)
        def commit():
            self.settings=save_settings(cfg)
        delete_lap_files(selected,self.lap_list(),selection is None,commit)

    def set_reference(self,path,*,automatic=False,reset=False):
        from .v5_anna_baseline import ensure_reference_baseline
        from .v5_vehicle_saves import _snapshot,_restore
        with self._telemetry_lock:
            if self.driving() or self.recording() or self.calibrating():
                raise RuntimeError('Finish driving, recording and calibration before changing the reference')
            route=ReferencePath(path)
            if not route.meta.get('anna_baseline'):
                raise ValueError('Reference initialization requires a completed valid lap with vehicle identity')
            selected=str(route.file.resolve())
            old=self.settings.get('demonstration_file')
            car=tuple(route.meta[k] for k in ('car_ordinal','car_pi','drivetrain'))
            history=list(self.settings['reference_history'])
            if old and old not in history:history.append(old)
            if not automatic:history=[selected,*(p for p in history if p!=selected)]
            # Ordinary selection keeps the vehicle and its history. Only the
            # separately confirmed reset needs a rollback copy of that state.
            previous=None
            if reset:
                previous=_snapshot(car)
                previous['profile']['reset_to_defaults']=load_profile(*car).get('reset_to_defaults',False)
            settings=save_settings({**self.settings,'demonstration_file':selected,'reference_history':history})
            try:
                ensure_reference_baseline(path,car,force=reset)
            except Exception:
                try:
                    if previous is not None:_restore(car,previous)
                finally:
                    save_settings(self.settings)
                raise
            self.settings=settings
            self.notify('vehicles_changed',None)
            self.notify('log','Reference selected: '+str(route.meta.get('id') or route.file.stem))
    def toggle_drive(self):
        if self.calibrating():
            self.calibration_runner.stop()
            return 'Stopping steering calibration'
        if self.driving():return self.stop_drive()
        return self.start_drive()
    def start_drive(self):
        with self._telemetry_lock:
            if self.calibrating():raise RuntimeError('Finish steering calibration before driving.')
            if self.recording():raise RuntimeError('Stop recording a Reference Lap before driving')
            self._close_monitor()
            result,msg=self.runner.start(self.settings)
        if not result:raise RuntimeError(msg)
        return msg
    def stop_drive(self):
        self.runner.stop();return 'Stopping APEX...'
    def toggle_reference_capture(self):
        if self.recording():return self.stop_reference_capture()
        return self.start_reference_capture()
    def start_reference_capture(self):
        with self._telemetry_lock:
            if self.calibrating():raise RuntimeError('Finish steering calibration before recording.')
            if self.driving():raise RuntimeError('Reference recording requires manual driving: disengage APEX first')
            if self.recording():raise RuntimeError('Already recording reference laps')
            self._close_monitor()
            self.recorder=LapRecorder(self.settings['telemetry_port'],self._event,mode='reference')
            if not self.recorder.start():raise RuntimeError(self.recorder.error or 'Reference recorder failed')
        return 'Recording Reference Laps (press F9 again to stop)'
    def stop_reference_capture(self):
        if self.recorder and self.recorder.running:self.recorder.stop()
        return 'Reference capture stopped; completed laps preserved'
    def live(self):
        return self.runner.live_status if self.driving() else {}
    def lap_list(self):return laps()
    def session_list(self):
        logs=sessions()
        if not logs:return logs
        names=self.settings['track_names']
        tracks=reference_tracks(self.lap_list(),names)
        by_ref={lap['id']:track['name'] for track in tracks for lap in track['laps']}
        for log in logs:
            ref=log['reference']
            former=self.settings['removed_reference_tracks'].get(ref,{})
            log['track_name']=(by_ref.get(ref) or names.get('track:'+str(log['track_key']))
                               or names.get('lap:'+ref) or former.get('name') or log['track_name'] or 'Unknown track')
        return logs
    def delete_sessions(self,session_ids):
        delete_sessions(session_ids,self.runner.run_dir if self.driving() else None)
    def vehicle_list(self):
        profiles={m['key']:m for m in list_vehicles()}
        for lap in laps():
            if not lap['complete'] or not lap['car']:continue
            if lap['car'] in self.settings.get('deleted_vehicle_ids',[]):continue
            drive=lap['meta'].get('drivetrain')
            key=vehicle_key(lap['car'],lap['pi'],drive)
            if key not in profiles and not (drive is None and any(k.startswith(key+'_dt_') for k in profiles)):
                p=load_profile(lap['car'],lap['pi'],drive)
                profiles[key]=p
        return sorted(profiles.values(),key=lambda x:x.get('trained_at') or '',reverse=True)
    def export(self,category,path,selected_ids=None):
        if category=='telemetry' and self.driving():
            raise RuntimeError('Stop APEX driving before exporting telemetry so the telemetry log and model snapshot are complete')
        return export_bundle(category,path,selected_ids)
    def import_data(self,category,path,replace=False):
        if self.driving() or self.recording():
            raise RuntimeError('Stop recording and driving before import')
        result=import_bundle(category,path,replace=replace)
        self.notify('log',f"Imported {result['added_or_replaced']} {category} files")
        return result
