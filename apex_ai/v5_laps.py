"""APEX 5 lap recorder: exactly Reference and APEX AI laps.

One CSV + one timestamped JSON per lap; no raw-UDP duplicate, ANNA mode,
reference speed targets or historical lap-store migration/copying. Existing
old laps remain available via the read-only v5_library catalogue.
"""
from __future__ import annotations
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime,timezone
from pathlib import Path
import csv,math,socket,struct,threading,time,uuid
from .paths import DATA
from .fh6_telemetry import parse_packet,_dash_base
from .v5_vehicle import atomic_json

LAP_DIR=DATA/'laps'
COLUMNS=('lap_t','received_ns','wall_ns','x','y','z','s_m','speed_mps','speed_kmh','yaw',
         'vel_x','vel_y','vel_z','angvel_x','angvel_y','angvel_z',
         'ax','ay','az','rpm','max_rpm','gear','car_ordinal','car_pi','drivetrain',
         'steering_input','throttle_input','brake_input','steer','throttle','brake',
         'susp_fl','susp_fr','susp_rl','susp_rr','wheel_fl','wheel_fr','wheel_rl','wheel_rr',
         'slip_ratio_fl','slip_ratio_fr','slip_ratio_rl','slip_ratio_rr',
         'slip_angle_fl','slip_angle_fr','slip_angle_rl','slip_angle_rr',
         'combined_slip_fl','combined_slip_fr','combined_slip_rl','combined_slip_rr',
         'engine_power_w','engine_torque_nm','smashable_vel_diff',
         'command_steer','command_throttle','command_brake','command_state','decision_reason',
         'shift_event','reference_progress_m','reference_offset_m','command_monotonic_ns',
         'packet_received_ns','controller_start_ns','controller_end_ns',
         'output_start_ns','output_end_ns','game_timestamp_ms','pitch','roll',
         'susp_m_fl','susp_m_fr','susp_m_rl','susp_m_rr',
         'mini_sector_grip_offset_g','mini_sector_grip_target_g','mini_sector_speed_base_percent','mini_sector_speed_percent','mini_sector_speed_best_percent','mini_sector_speed_effective_percent','mini_sector_speed_revision','speed_baseline_generation','speed_baseline_record_id','target_kmh')


def utc_now():return datetime.now(timezone.utc).isoformat(timespec='milliseconds')

class LapRecorder:
    def __init__(self,port,notify,mode='reference'):
        if mode not in ('reference','apex'):raise ValueError('Only Reference or APEX laps are supported')
        self.port=int(port);self.notify=notify;self.mode=mode
        self.root=LAP_DIR/mode
        self.running=False;self.error=None;self._current=None
        self.latest_sample=None
        self._stop=threading.Event();self._ready=threading.Event();self.thread=None
        self.session_id=uuid.uuid4().hex;self.reference_id=None
        from collections import deque
        self._collision_history=deque(maxlen=32)

    def begin(self,frame,*,crossed_start=False):
        self._collision_history.clear()
        self.root.mkdir(parents=True,exist_ok=True)
        ident=f'{self.mode}_{datetime.now().strftime("%Y%m%d_%H%M%S_%f")}_{uuid.uuid4().hex[:6]}'
        file=self.root/(ident+'.csv')
        fh=file.open('w',newline='',encoding='utf8')
        writer=csv.DictWriter(fh,fieldnames=COLUMNS,extrasaction='ignore');writer.writeheader()
        self._current={'id':ident,'file':file,'fh':fh,'writer':writer,'lap_no':frame.lap_no,
          'started_utc':utc_now(),'started_lap_time':frame.cur_lap_time,'last_t':frame.cur_lap_time,
          'started_partway':not crossed_start and frame.cur_lap_time>0.,
          'ordinal':frame.car_ordinal,'pi':frame.car_pi,'dt':frame.drivetrain,
          'length':0.,'frames':0,'gaps':0,'last':None,'has_manual':False,'incident_stations':[]}

    def append(self,frame,packet=None,decision=None):
        c=self._current
        if c is None:return
        from .v5_track_awareness import collision_impulse
        now=frame.timestamp_ms/1000.
        if self._collision_history and not 0<=now-self._collision_history[-1][0]<=.5:
            self._collision_history.clear()
        progress=(decision or {}).get('reference_progress_m')
        impulse=collision_impulse(frame,self._collision_history,now)
        if impulse is not None:
            old,_=impulse
            onset=next((station for _,sample,station in self._collision_history if sample is old),progress)
            c.setdefault('incident_stations',[]).append(dict(reason='collision',start_m=onset,end_m=progress,time_s=frame.cur_lap_time))
            c['incident']=True
            c.setdefault('incident_reasons',set()).add('collision detected')
        self._collision_history.append((now,frame,progress))
        if self.mode=='apex' and decision is not None:
            signature=decision.get('margin_signature')
            if not c['frames']:
                c['margin_signature']=signature if decision.get('crossed_start') else None
            elif c.get('margin_signature')!=signature:
                c['margin_signature']=None
        last=c['last'];dt=frame.cur_lap_time-c['last_t']
        if last is not None:
            jump=math.hypot(frame.pos_x-last[0],frame.pos_z-last[1])
            if dt<0 or dt>.5 or jump>35.:c['gaps']+=1
            if .0<jump<35.:c['length']+=jump
        c['last']=(frame.pos_x,frame.pos_z);c['last_t']=frame.cur_lap_time
        power=torque=0.
        travel_m=()
        if packet is not None:
            base=_dash_base(len(packet),None)
            if base is not None and len(packet)>=base+24:
                power,torque=struct.unpack_from('<ff',packet,base+16)
                travel_m=struct.unpack_from('<ffff',packet,196)
        row={'lap_t':frame.cur_lap_time,'received_ns':(decision or {}).get('command_monotonic_ns',time.perf_counter_ns()),
            'wall_ns':(decision or {}).get('wall_ns',time.time_ns()),'x':frame.pos_x,'y':frame.pos_y,'z':frame.pos_z,
            's_m':round(c['length'],5),'speed_mps':frame.speed_mps,
            'speed_kmh':frame.speed_kmh,'yaw':frame.yaw,'rpm':frame.rpm,'max_rpm':frame.max_rpm,
            'gear':frame.gear,'car_ordinal':frame.car_ordinal,'car_pi':frame.car_pi,
            'drivetrain':frame.drivetrain,'steering_input':frame.steer/127.,
            'throttle_input':frame.accel/255.,'brake_input':frame.brake/255.,
            'steer':frame.steer/127.,'throttle':frame.accel/255.,'brake':frame.brake/255.,
            'engine_power_w':power,'engine_torque_nm':torque,'smashable_vel_diff':frame.smashable_vel_diff}
        row.update(zip(('susp_m_fl','susp_m_fr','susp_m_rl','susp_m_rr'),travel_m))
        for key in COLUMNS:
            if key in row:continue
            if hasattr(frame,key):row[key]=getattr(frame,key)
        if decision:
            row.update({name:decision.get(name,'') for name in (
                'command_steer','command_throttle','command_brake','command_state','decision_reason',
                'shift_event','reference_progress_m','reference_offset_m','command_monotonic_ns',
         'packet_received_ns','controller_start_ns','controller_end_ns',
         'output_start_ns','output_end_ns','game_timestamp_ms',
         'mini_sector_grip_offset_g','mini_sector_grip_target_g','mini_sector_speed_base_percent','mini_sector_speed_percent','mini_sector_speed_best_percent','mini_sector_speed_effective_percent','mini_sector_speed_revision','speed_baseline_generation','speed_baseline_record_id','target_kmh')})
            if decision.get('command_state')=='HUMAN_OVERRIDE':c['has_manual']=True
        c['writer'].writerow(row);c['frames']+=1
        if c['frames']%120==0:c['fh'].flush()

    def finish_async(self,executor,completed=False,reason='stopped'):
        c=self._current
        if c is None:return None
        self._current=None;c['fh'].close()
        return executor.submit(self._finalize,c,completed,reason)

    def _finalize(self,c,completed,reason):
        reasons=[]
        if not completed:reasons.append('incomplete: '+reason)
        if c.get('started_partway',c['started_lap_time']>1.5):reasons.append('started partway into lap')
        if c['length']<120 or c['frames']<100:reasons.append('insufficient recording')
        if c['gaps']>max(5,c['frames']//100):reasons.append('telemetry gaps')
        if c['has_manual'] and self.mode=='apex':reasons.append('manual intervention')
        if c.get('incident'):
            reasons.extend(sorted(c.get('incident_reasons') or {'collision detected'}))
        meta={'schema':5,'id':c['id'],'csv':c['file'].name,
              'source':'APEX_AI' if self.mode=='apex' else 'REFERENCE',
              'recording_session':self.session_id,'reference_id':self.reference_id,
              'started':c['started_utc'],'ended':utc_now(),'car_ordinal':c['ordinal'],
              'car_pi':c['pi'],'drivetrain':c['dt'],'lap_no':c['lap_no'],
              'elapsed':round(c['last_t']-c['started_lap_time'],3),
              'frames':c['frames'],'distance_m':round(c['length'],2),
              'complete':bool(completed),'valid':not reasons,'reasons':reasons,
              'incident_stations':c.get('incident_stations',[]),
              'data_type':'geometry_reference' if self.mode=='reference' else 'apex_autonomous'}
        if self.mode=='apex':
            meta['margin_signature']=c.get('margin_signature') if not reasons and not c.get('incident') else None
            if meta['margin_signature']:meta['margin_lap_ms']=round(c['last_t']*1000)
        atomic_json(c['file'].with_suffix('.json'),meta)
        self.notify('lap_saved',meta)
        return {**meta,'csv_path':str(c['file'])}

    def start(self):
        if self.mode!='reference':raise RuntimeError('Only reference recorder has passive start')
        if self.running:return False
        self.error=None;self._stop.clear();self._ready.clear();self.running=True
        self.thread=threading.Thread(target=self._capture,daemon=True,name='APEX5-Reference-Capture')
        self.thread.start();self._ready.wait(3.0)
        return self.error is None

    def stop(self):
        if not self.running:return True
        self._stop.set()
        if self.thread:self.thread.join(timeout=4.)
        return not self.running

    def _capture(self):
        sock=None;executor=ThreadPoolExecutor(max_workers=1,thread_name_prefix='APEX5-Lap-Finalize')
        pending=[]
        try:
            sock=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
            sock.setsockopt(socket.SOL_SOCKET,socket.SO_RCVBUF,4*1024*1024)
            sock.bind(('127.0.0.1',self.port));sock.settimeout(.25)
            self._ready.set();self.notify('log','[APEX5] Reference capture active')
            while not self._stop.is_set():
                try:packet,_=sock.recvfrom(2048)
                except socket.timeout:continue
                frame=parse_packet(packet)
                if frame is None:continue
                self.latest_sample=(time.perf_counter_ns(),frame)
                if not frame.is_race_on or frame.race_position<1:
                    if self._current:pending.append(self.finish_async(executor,False,'race ended'))
                    continue
                if self._current is None:self.begin(frame)
                elif (frame.lap_no!=self._current['lap_no'] or frame.cur_lap_time<self._current['last_t']-.5):
                    complete=frame.lap_no>self._current['lap_no']
                    crossed_start=frame.lap_no==self._current['lap_no']+1 and frame.cur_lap_time<=.5
                    pending.append(self.finish_async(executor,complete,'lap transition'))
                    self.begin(frame,crossed_start=crossed_start)
                self.append(frame,packet)
        except Exception as e:
            self.error=str(e);self.notify('log','[APEX5] Reference capture error: '+str(e))
        finally:
            if self._current:pending.append(self.finish_async(executor,False,'recording stopped'))
            executor.shutdown(wait=True)
            for job in pending:
                if job:
                    try:job.result()
                    except Exception as e:self.notify('log','[APEX5] Finalise failed: '+str(e))
            if sock:sock.close()
            self.running=False;self._ready.set()
            self.notify('log','[APEX5] Reference recording stopped')
