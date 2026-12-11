"""APEX 5.0 real-time Forza driver.



Steering is closed-loop at telemetry rate. Speed is independently grip-paced.

Shift strategy uses reference-only gear speed ranges; no clutch. File

imports never run in this control process. F8/physical takeover retains priority.

"""

from __future__ import annotations

from pathlib import Path

import argparse,ctypes,math,socket,sys,time

from bisect import bisect_right

from .fh6_telemetry import parse_packet

from .human_priority import SeamlessHumanPriority

from .v5_track import ReferencePath

from .v5_control import ApexController,Tune,REFERENCE_SPEED_LEAD_S

from .v5_vehicle import load_profile,vehicle_key,driving_profile
from .v5_grip import grip_g, discovery_range, MAX_GRIP_G
from .v5_sector_grip import local_grip_offset

from .v5_speed_promotion import baseline_generation,may_adopt_profile
from .v5_pedal_learning import LOG_FIELDS as PEDAL_LEARNING_FIELDS
from .v5_shift import LearnedShiftStrategy
from .v5_pedal_slew import PedalSlewLimiter

from .v5_vehicle import atomic_json,utc_now

from .v5_session_evidence import capture_reference

from .v5_track_awareness import planar_distance,position_teleport

from .v5_drive_worker import DriveWorker

from .settings import load as load_settings

from .v5_steering_calibration import load_active,command_for

from .live_frames import LATERAL_SLIP_FRAME
from .live_update import migrate_runtime,fallback_control



RESPAWN_LAUNCH_M=5.





def read_latest_packet(sock, previous_tick):
    """Drain the receive queue and measure game tick gaps between received packets."""
    packet,_=sock.recvfrom(2048)
    received_ns=time.perf_counter_ns()
    skipped=0
    max_gap=None
    sock.setblocking(False)
    try:
        while True:
            if len(packet)>=8:
                tick=int.from_bytes(packet[4:8],'little')
                if previous_tick is not None:
                    gap=(tick-previous_tick)&0xffffffff
                    # An out-of-order tick or game restart is a clock discontinuity.
                    if gap<0x80000000:
                        max_gap=gap if max_gap is None else max(max_gap,gap)
                previous_tick=tick
            if skipped==256:break
            try:
                packet,_=sock.recvfrom(2048)
            except (BlockingIOError,InterruptedError):
                break
            received_ns=time.perf_counter_ns()
            skipped+=1
    finally:
        sock.settimeout(.035)
    return packet,received_ns,skipped,max_gap


def forza_focused():

    if sys.platform!='win32':return False

    hwnd=ctypes.windll.user32.GetForegroundWindow()

    buf=ctypes.create_unicode_buffer(256)

    ctypes.windll.user32.GetWindowTextW(hwnd,buf,256)

    return 'forza' in buf.value.casefold()





def release_pad(pad):

    pad.reset()

    pad.update()





def tap_resume(pad,button):

    pad.reset()

    pad.press_button(button=button)

    try:

        pad.update()

        time.sleep(.060)

    finally:

        release_pad(pad)





def compose_drive_report(pad,steer,throttle,brake,shift_buttons,passthrough):

    # Forza receives one complete Xbox report even while the physical pad

    # is operating telemetry or camera controls. Rebuild held state each tick.

    buttons,ly,rx,ry=passthrough

    pad.reset()

    pad.left_joystick(x_value=round(32767*steer),y_value=ly)

    pad.right_joystick(x_value=rx,y_value=ry)

    pad.right_trigger_float(value_float=throttle)

    pad.left_trigger_float(value_float=brake)

    pad.press_button(button=buttons|shift_buttons)





def publish_live_status(path, status, previously_available):

    """Keep driving through a filesystem error and retry on the next dashboard tick."""

    try:

        atomic_json(path, status)

    except OSError as exc:

        if previously_available:

            print(f'[APEX5] Live dashboard update failed; driving continues: {exc}', flush=True)

        return False

    if not previously_available:

        print('[APEX5] Live dashboard updates resumed', flush=True)

    return True





def _drive_main():

    ap=argparse.ArgumentParser()

    ap.add_argument('--reference',required=True)

    ap.add_argument('--port',type=int,default=7777)

    ap.add_argument('--log',required=True)

    ap.add_argument('--display-port',type=int)

    args=ap.parse_args()

    import vgamepad as vg

    track=ReferencePath(args.reference)


    folder=Path(args.log).resolve().parent;folder.mkdir(parents=True,exist_ok=True)

    settings=load_settings()

    # Retain five completed runs and expire older files before control starts.
    # Current profile observations and explicitly named learning saves stay.
    from .session_retention import begin_session
    cleanup=begin_session(folder,reference=track.file)
    if cleanup.get('completed'):
        print('[APEX5 STORAGE] Keeping '+str(len(cleanup.get('retained_sessions',[])))+
              ' completed sessions; older unsaved history expired',flush=True)

    tune=Tune.from_settings(settings)

    steering_calibration=load_active()

    manual=SeamlessHumanPriority(idle_poll_frames=10)  # Enumerate BEFORE virtual pad creation.

    pad=vg.VX360Gamepad();manual.virtual_created()

    up=vg.XUSB_BUTTON.XUSB_GAMEPAD_A;down=vg.XUSB_BUTTON.XUSB_GAMEPAD_X

    sock=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)

    sock.setsockopt(socket.SOL_SOCKET,socket.SO_RCVBUF,4*1024*1024)

    sock.bind(('127.0.0.1',args.port));sock.settimeout(.035)

    display=None

    if args.display_port:

        try:

            display=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)

            display.connect(('127.0.0.1',args.display_port))

            display.setblocking(False)

        except OSError:

            if display:display.close()

            display=None

    input_delay=steering_calibration['delay_ms']/1000. if steering_calibration else None

    controller=ApexController(steering_input_delay_s=input_delay);shifter=LearnedShiftStrategy()
    pedal_slew=PedalSlewLimiter()

    reference_id=track.meta.get('id',track.file.stem)

    adopted_plan=None
    applied_runtime=None;blocked_runtime=None;fallback_state=None

    profile=None;vehicle=None;last_lap=None;last_t=None;progress=None

    recording=False

    event_prev=None;event_time=None;last_respawn_at=-math.inf

    respawn_origin=None

    driving=False;last_status=0.;last_notice=0.;last_focus=True

    resume_buttons=(vg.XUSB_BUTTON.XUSB_GAMEPAD_B,vg.XUSB_BUTTON.XUSB_GAMEPAD_A,vg.XUSB_BUTTON.XUSB_GAMEPAD_B)

    resume_step=0

    resume_after=0.

    last_game_tick=None

    session={'schema':5,'started_utc':utc_now(),'ended_utc':None,

        'reference_file':str(track.file),'reference_id':reference_id,

        'controller':'closed_loop_grip_paced','laps':[],'last_car':None}

    session['track_key']=track.meta.get('track_key')

    names=settings.get('track_names',{})

    session['track_name']=(names.get('track:'+str(session['track_key'])) or names.get('lap:'+reference_id)

                           or track.meta.get('original_track_name') or track.meta.get('track_name'))

    session['steering_calibration_id']=steering_calibration['id'] if steering_calibration else None

    if steering_calibration:atomic_json(folder/'steering_calibration.json',steering_calibration)

    # Record the exact path geometry and initial user tuning once. This stays

    # with the session, even if the source reference lap is later replaced.

    capture_reference(folder,track,tune)

    session['reference_snapshot']='reference_context.json'

    session['reference_geometry']='reference_geometry.csv'


    session['vehicle_snapshots']={}

    # Track checkpoint recoveries against the selected reference.

    session['track_awareness']='track_awareness.json'

    session['track_events']='track_events.jsonl'

    session['track_event_count']=0



    fields=(
        'utc','monotonic_ns','game_timestamp_ms','packet_received_ns','parse_completed_ns','controller_start_ns','controller_end_ns','output_start_ns',
        'output_end_ns','input_to_output_ms','controller_ms','output_submit_ms','display_publish_ms','game_tick_delta_ms','event_worker_ms','io_queue_depth',
        'focus_check_ms','track_lookup_ms','manual_poll_ms','learning_explain_ms','learning_history_write_ms','steering_ms','speed_planning_ms','pedal_control_ms',
        'learning_save_start_ns','learning_profile_saved_ns','learning_publish_end_ns',
        'shift_evaluation_ms','shift_power_fit_ms','output_preparation_ms','gamepad_report_ms',
        'requested_throttle','requested_brake','throttle_ramp_arrival_ms','brake_ramp_arrival_ms',
        'ramp_forecast_ms','ramp_predicted_speed_kmh','throttle_ramp_credit_kmh','manual_keyboard_ms','manual_xinput_ms','manual_winmm_ms','manual_polled','tune_vehicle_learning_enabled','tune_grip_offsets_enabled',
        'tune_grip_offset_learning_enabled','logic_version','udp_packets_skipped','max_received_tick_gap_ms','steering_preview_m','steering_response_check','steering_response_yaw_gap','steering_response_rear_growth','long_preview_m','long_preview_steer','linked_bend_yaw_radps','preview_yaw_reduction_radps',
        'steering_target_yaw_radps','steering_rotation_goal_radps','steering_rotation_actual_radps','steering_rotation_error_radps','steering_rotation_predicted_radps','steering_rotation_response','steering_rotation_integral','steering_rotation_rear_weight','steering_projected_line_error_m','steering_projected_heading_error_rad','steering_prediction_horizon_ms','steering_rotation_slip_rate_radps','steering_rotation_anticipation_radps','crossing_station_m','crossing_course_angle_rad','crossing_steer','crossing_yaw_build_radps','crossing_slip_rate_radps','initial_steering_response','speed_plan_build_ms',
        'learning_push_percent','corner_probe_percent','brake_probe_percent','grip_margin','grip_budget_g','grip_discovery_phase','grip_discovery_target_g','grip_discovery_advance_m',
        'front_grip_scale','rear_grip_scale','live_corner_budget_g','mechanical_grip_g',
        'observed_game_steer','observed_game_throttle','observed_game_brake','observed_gear','target_rate_mps2','anticipated_speed_error_mps','trajectory_ms',
        'speed_bonus_reference_front_lateral_slip','speed_bonus_front_lateral_slip','speed_bonus_rear_lateral_slip',
        'speed_bonus_reference_fraction','speed_bonus_live_fraction','speed_bonus_lateral_evidence_ms',
        'speed_bonus_requested_rotation_radps','speed_bonus_actual_rotation_radps','speed_bonus_outward_mps','speed_bonus_applied_kmh',
        'forecast_end_m','forecast_minimum_kmh','forecast_required_decel_mps2','brake_arrival_station_m','brake_arrival_speed_kmh','brake_arrival_limit_kmh','brake_coast_rate_mps2','brake_release_rate_mps2',
        'throttle_target_kmh','throttle_pickup_credit_kmh','line_pickup_throttle','speed_error_throttle','corner_brake_lead_s','planned_decel_mps2','trail_brake_reduction','exit_brake_reduction',
        'exit_decel_needed_mps2','driven_slip','slip_target','traction_slip_source','traction_slip_status','throttle_request','understeer_lift','front_axle_lateral_slip','rear_axle_lateral_slip','understeer_throttle_cut','traction_cut','required_decel_mps2','full_brake_demand',
        'full_brake_retained','brake_hold_frames_remaining','calibrated_brake','actual_speed_rate_mps2','plan_floor_kmh','forecast_target_kmh','brake_decel_credit_kmh','brake_wheel_forecast_loss',
        'brake_wheel_pressure_reduction','brake_abs_phase','brake_abs_target_slip','brake_abs_pulse','brake_abs_source','brake_abs_front_slip_rate_per_s','brake_abs_front_slip_forecast','brake_abs_pending_pressure',
        'brake_abs_pressure_per_slip','brake_event_deadline_m','brake_abs_working_pressure','brake_abs_restored_pressure','brake_response_pressure','brake_response_rate_mps2','brake_response_window_ms','brake_near_gate_decel_mps2',
        'brake_arrival_gate_override','brake_planner_active','brake_planner_reason','brake_timing_capacity_mps2','brake_onset_decel_mps2','brake_release_excess_kmh','measured_lateral_g','measured_longitudinal_g',
        'line_demand_g','front_combined_slip','rear_combined_slip','vehicle_model_key','vehicle_model_generation','learning_revision','tune_speed_adjustment_percent','tune_grip_limit_margin_percent',
        'tune_self_learning_speed','tune_turn_anticipation','tune_brake_force','tune_high_margin','tune_lateral_margin','tune_traction_margin','tune_oscillation','tune_brake_margin',
        'yaw_rad','yaw_rate_radps','road_curvature','lap_no','lap_t','car_ordinal','car_pi','speed_kmh',
        'speed_plan_mode','speed_plan_reference','speed_plan_vehicle','anna_reference_kmh','reconstructed_kmh','reconstruction_delta_kmh','reconstruction_constraint',
        'mini_sector_speed_base_percent','mini_sector_speed_percent','mini_sector_speed_best_percent','mini_sector_speed_effective_percent','mini_sector_speed_revision','speed_baseline_generation','speed_baseline_record_id',
        'target_kmh','requested_corner_kmh','shift_range_min_kmh','shift_range_max_kmh','shift_reference','gear','rpm','max_rpm','shift_reason','lower_gear_rpm_at_speed','x',
        'y','z','progress_m','lateral_error_m','heading_error_rad','steer','steering_request','inside_steer_release',
        'rotation_gap_steer','oversteer_weight','oversteer_steer','steering_calibration_id','throttle','brake','shift','estimated_grip_g',
        'grip_utilisation','logic_mini_sector','feedback_peak_lead','peak_steer','tracking_trim','shift_lead_rpm','rotation_trim','pickup_speed_credit',
        'release_trim','controller_state','manual_override','physical_xbox_buttons','track_event_type','track_event_id','track_event_details','impact_g',
        'forward_velocity_mps','teleport_or_respawn','mapped_checkpoint_count',
    )

    fields=(*fields,*PEDAL_LEARNING_FIELDS,'pedal_response_horizon_ms','pedal_predicted_error_kmh',
            'pedal_response_rate_mps2','pedal_response_throttle','pedal_response_brake',
            'speed_reference_lead_ms','unled_target_kmh')
    worker=DriveWorker(track,folder,fields,session,args.port,publish_live_status,log_file=args.log,tune=tune)

    track=worker.route

    print('[APEX5] 60Hz feedback steering + independent grip speed planning enabled',flush=True)

    print('[APEX5] November 20 driving logic with reference geometry and per-car dynamics',flush=True)



    def finish(reason,complete):

        nonlocal recording

        if recording:

            worker.finish(reason,complete)

            recording=False



    try:

        while True:

            try:

                packet,packet_received_ns,udp_packets_skipped,max_tick_gap=read_latest_packet(sock,last_game_tick)

            except socket.timeout:

                if manual.poll(time.perf_counter(),focused=forza_focused()) and manual.entered:

                    release_pad(pad);driving=False;controller.reset();shifter.reset()

                    finish('manual override',False);worker.reset_events()

                    event_prev=None;event_time=None

                continue

            now=packet_received_ns/1e9

            frame=parse_packet(packet)

            parse_completed_ns=time.perf_counter_ns()

            if frame is None:continue

            game_tick_delta_ms=((frame.timestamp_ms-last_game_tick)&0xffffffff) if last_game_tick is not None else ''

            last_game_tick=frame.timestamp_ms

            focus_start_ns=time.perf_counter_ns()
            focused=forza_focused()
            focus_check_ms=(time.perf_counter_ns()-focus_start_ns)/1e6

            if focused and frame.is_race_on==0 and resume_step<len(resume_buttons) and now>=resume_after:

                tap_resume(pad,resume_buttons[resume_step])

                button_name='A' if resume_step==1 else 'B'

                resume_after=time.perf_counter()+(2. if resume_step==0 else 1.)

                resume_step+=1

                worker.message(f'[APEX5] Pause recovery {resume_step}/3: pressed Xbox {button_name}; waiting for race telemetry')

            if not focused or not frame.is_race_on or frame.race_position<1:

                respawn_origin=None

                if driving:release_pad(pad);driving=False

                if recording:

                    finish('race/focus interrupted',False);worker.reset_events()

                if not focused and last_focus:worker.message('[APEX5] Forza lost focus; controls released')

                last_focus=focused;progress=None;last_lap=None;last_t=None

                event_prev=None;event_time=None

                continue

            last_focus=True

            if resume_step:

                resume_step=0

                resume_after=0.

                worker.message('[APEX5] Resume confirmed by active race telemetry')

            car=(int(frame.car_ordinal),int(frame.car_pi),int(frame.drivetrain))

            if car!=vehicle:

                respawn_origin=None

                finish('vehicle changed',False)

                vehicle=car;profile=load_profile(*car);adopted_plan=None
                pedal_slew.reset()

                # The controllers consume this in-memory profile. Snapshot

                # its values and model evidence on the storage worker.

                worker.vehicle(profile,car)
                profile=driving_profile(profile,getattr(track,'meta',{}).get('anna_baseline') or {})

                controller.reset();shifter.reset();progress=None;last_lap=None;last_t=None

                event_prev=None;event_time=None

                worker.message('[APEX5] Vehicle '+profile['key']+' | vehicle dynamics loaded')

            crossed_start=last_lap is not None and frame.lap_no==last_lap+1 and frame.cur_lap_time<=.5

            if last_lap is not None and (frame.lap_no!=last_lap or (last_t is not None and frame.cur_lap_time<last_t-.5)):

                finished=frame.lap_no>last_lap

                finish('lap completed' if finished else 'lap timer reset',finished)

                controller.reset();progress=None

            if crossed_start:worker.activate_live_update()

            last_lap=frame.lap_no;last_t=frame.cur_lap_time

            # All localisation is geometry-only; no reference speed or yaw inputs.

            # Geometry is published by replacement, once an event update is complete.

            track=worker.route

            lookup_start_ns=time.perf_counter_ns()
            fix=track.locate(frame.pos_x,frame.pos_y,frame.pos_z,progress,

                             window_m=max(24.,frame.speed_mps*.75))

            track_lookup_ms=(time.perf_counter_ns()-lookup_start_ns)/1e6
            progress=fix.s

            manual_start_ns=time.perf_counter_ns()
            override=manual.poll(now,focused=True)
            manual_poll_ms=(time.perf_counter_ns()-manual_start_ns)/1e6

            if manual.entered:

                release_pad(pad);driving=False;controller.reset();shifter.reset()

                worker.message('[APEX5] Physical control has priority; virtual input released')

            if override:

                respawn_origin=None

                # Never attribute human-driven motion to autonomous control.

                if recording:

                    finish('manual override',False);worker.reset_events()

                event_prev=None;event_time=None

                continue

            if manual.exited:

                respawn_origin=None

                controller.reset();shifter.reset()

                worker.message('[APEX5] Resuming autonomous feedback steering')

            # Reset control immediately on a checkpoint respawn, independently

            # of the queued event processing and persistence.

            if (event_prev is not None and position_teleport(event_prev,frame,now-event_time)

                    and frame.speed_mps<4. and event_prev.speed_mps>4.

                    and now-last_respawn_at>2.):

                controller.reset();shifter.reset()

                lookup_start_ns=time.perf_counter_ns()
                fix=track.locate(frame.pos_x,frame.pos_y,frame.pos_z)
                track_lookup_ms+=(time.perf_counter_ns()-lookup_start_ns)/1e6

                progress=fix.s;last_respawn_at=now

                respawn_origin=frame
                pedal_slew.reset()

            event_prev=frame;event_time=now

            # One physical slip sample feeds control, display and storage.
            # Radii are published by the storage worker; this performs no I/O.
            frame.derived_wheel_slip=worker.wheel_slip.log(frame)

            controller_start_ns=time.perf_counter_ns()

            if respawn_origin is not None and planar_distance(respawn_origin,frame)>=RESPAWN_LAUNCH_M:

                respawn_origin=None

                controller.reset()  # Re-enter line tracking from the centered stick.

            control_state,runtime=worker.runtime_state
            if runtime is blocked_runtime and blocked_runtime is not None:
                control_state=fallback_state;runtime=applied_runtime
            elif runtime is not applied_runtime:
                try:
                    migrate_runtime(controller,runtime);migrate_runtime(shifter,runtime)
                    applied_runtime=runtime;adopted_plan=None
                except Exception as exc:
                    if runtime is None:raise
                    applied_runtime=fallback_control(worker,controller,shifter,runtime,frame,track,fix,profile,control_state[0],now,exc)
                    blocked_runtime=runtime
                    fallback_state=(control_state[0],(profile,controller.speed))
                    control_state=fallback_state;adopted_plan=controller.speed
            else:blocked_runtime=None
            tune,learned=control_state

            if (learned and learned[1] is not adopted_plan and learned[0]['key']==profile['key']

                    and learned[0].get('learning_revision',0)>=profile.get('learning_revision',0)
                    and may_adopt_profile(profile,learned[0],adopted_plan is None,crossed_start)):

                profile,adopted_plan=learned

                controller.speed.adopt_envelope(adopted_plan)
            elif learned and not may_adopt_profile(profile,learned[0],False,crossed_start):
                interim=worker.speed_profile_interim
                if (interim and interim[1] is not adopted_plan and interim[0]['key']==profile['key']
                        and may_adopt_profile(profile,interim[0],False,False)):
                    profile,adopted_plan=interim
                    controller.speed.adopt_envelope(adopted_plan)

            for attempt in range(2):
                try:
                    controller.speed.pedal_state=pedal_slew.snapshot(now) if driving else (0.,0.)
                    decision=controller.step(frame,track,fix,profile['values'],tune,now)

                    if respawn_origin is not None:

                        decision.steer=0.

                        decision.throttle=0. if controller.speed.traction.understeer_lift else 1.

                        decision.brake=0.

                        decision.state='RESPAWN_LAUNCH'

                        decision.reason=f'Straight launch for {RESPAWN_LAUNCH_M:g} m after checkpoint respawn'

                    controller_end_ns=time.perf_counter_ns()

                    # Gear strategy uses only the prepared reference gear speed ranges.

                    shift=shifter.step(now,frame,profile,decision.throttle,decision.brake,

                                       fix.curvature,decision.heading_error_rad,controller.speed.plan_floor,
                                       learn=False)
                    shift_end_ns=time.perf_counter_ns()
                    if applied_runtime and (not all(math.isfinite(v) for v in (decision.steer,decision.throttle,decision.brake))
                            or not -1<=decision.steer<=1 or not 0<=decision.throttle<=1 or not 0<=decision.brake<=1
                            or shift.up and shift.down):
                        raise ValueError('Live code produced invalid controls')
                    break
                except Exception as exc:
                    if attempt or applied_runtime is None:raise
                    failed_runtime=applied_runtime
                    applied_runtime=fallback_control(worker,controller,shifter,failed_runtime,frame,track,fix,profile,tune,now,exc)
                    blocked_runtime=failed_runtime
                    fallback_state=(tune,(profile,controller.speed))
                    adopted_plan=controller.speed
            worker.live_case(controller,shifter,frame,track,fix,profile,tune,now)

            steer=command_for(decision.steer,steering_calibration)

            throttle=max(0.,min(1.,decision.throttle));brake=max(0.,min(1.,decision.brake))
            requested_throttle,requested_brake=throttle,brake
            if not driving:pedal_slew.reset()
            _,previous_brake=pedal_slew.snapshot(now)
            understeer_lift=controller.speed.traction.understeer_lift
            brake_arrival=pedal_slew.brake_arrival_seconds(previous_brake,brake)
            throttle,brake=pedal_slew.step(throttle,brake,now)

            shift_buttons=(up if shift.up else 0)|(down if shift.down else 0)

            report_start_ns=time.perf_counter_ns()
            compose_drive_report(pad,steer,throttle,brake,shift_buttons,manual.devices.passthrough)

            output_start_ns=time.perf_counter_ns()

            pad.update()

            output_end_ns=time.perf_counter_ns()

            display_publish_ms=''

            if display:

                try:

                    slip_display=frame.derived_wheel_slip
                    display.send(LATERAL_SLIP_FRAME.pack(packet_received_ns,frame.pos_x,frame.pos_z,

                        controller.steering.world_course(frame),frame.speed_kmh,

                        decision.target_speed_mps*3.6,fix.lateral_m,frame.gear,
                        frame.steer/127.,frame.accel/255.,frame.brake/255.,
                        *(slip_display.get("derived_slip_"+w) if slip_display.get("derived_slip_"+w) is not None else float("nan")
                          for w in ("fl","fr","rl","rr")),
                        frame.slip_angle_fl,frame.slip_angle_fr,frame.slip_angle_rl,frame.slip_angle_rr))

                except OSError:pass

                display_publish_ms=round((time.perf_counter_ns()-output_end_ns)/1e6,4)

            driving=True

            if shift.event:worker.message('[APEX5 SHIFT] '+shift.event)

            issued={'command_steer':steer,'command_throttle':throttle,'command_brake':brake,

                'margin_signature':track.margin_signature,

                'crossed_start':(crossed_start or frame.cur_lap_time==0.) and not manual.exited,

                'command_state':'APEX5','decision_reason':decision.reason,
                'mini_sector_speed_base_percent':controller.speed.mini_speed_base_percent if decision.state=='TRACK' else None,
                'mini_sector_speed_percent':controller.speed.mini_speed_percent if decision.state=='TRACK' else None,
                'mini_sector_speed_best_percent':controller.speed.mini_speed_best_percent if decision.state=='TRACK' else None,
                'mini_sector_speed_effective_percent':controller.speed.mini_speed_effective_percent if decision.state=='TRACK' else None,
                'mini_sector_speed_revision':controller.speed.mini_speed_revision,
                'speed_baseline_generation':baseline_generation(profile),
                'speed_baseline_record_id':(profile['values'].get('_promoted_speed_profile') or {}).get('record_id',''),
                'target_kmh':round(decision.target_speed_mps*3.6,2) if decision.state=='TRACK' else '',
                'shift_event':shift.event,'reference_progress_m':fix.s,
                'limiter_road_rpm':shift.limiter_road_rpm,

                'reference_offset_m':fix.distance_m,

                'command_monotonic_ns':output_end_ns,

                'wall_ns':time.time_ns(),

                'packet_received_ns':packet_received_ns,

                'controller_start_ns':controller_start_ns,

                'controller_end_ns':controller_end_ns,

                'output_start_ns':output_start_ns,'output_end_ns':output_end_ns,

                'game_timestamp_ms':frame.timestamp_ms}

            sector_offset=local_grip_offset(fix.s,profile['values'])
            sector_target=max(.35,min(MAX_GRIP_G,grip_g(frame.speed_mps,profile['values'])+sector_offset))
            issued.update(mini_sector_grip_offset_g=round(sector_offset,5),mini_sector_grip_target_g=round(sector_target,5))
            row={'utc':utc_now(),'monotonic_ns':time.perf_counter_ns(),
                'mini_sector_grip_revision':profile.get('mini_sector_grip_revision',0),
                'mini_sector_grip_offset_g':round(sector_offset,5),
                'mini_sector_grip_target_g':round(sector_target,5),

                'game_timestamp_ms':frame.timestamp_ms,'packet_received_ns':packet_received_ns,

                'parse_completed_ns':parse_completed_ns,

                'controller_start_ns':controller_start_ns,'controller_end_ns':controller_end_ns,

                'output_start_ns':output_start_ns,'output_end_ns':output_end_ns,

                'input_to_output_ms':round((output_end_ns-packet_received_ns)/1e6,4),

                'io_queue_depth':worker.queue.qsize(),
                'focus_check_ms':round(focus_check_ms,4),
                'track_lookup_ms':round(track_lookup_ms,4),
                'manual_poll_ms':round(manual_poll_ms,4),
                'manual_polled':int(manual.polled_this_frame),
                'logic_version':applied_runtime.version if applied_runtime else worker.initial_code_version,
                'tune_vehicle_learning_enabled':tune.vehicle_learning_enabled,
                'tune_grip_offsets_enabled':tune.grip_offsets_enabled,
                'tune_grip_offset_learning_enabled':tune.grip_offset_learning_enabled,
                **{key:round(value,4) for key,value in controller.stage_timing.items()},
                **{key:round(value,4) for key,value in getattr(manual.devices,'poll_timing',{}).items()},

                'udp_packets_skipped':udp_packets_skipped,
                'max_received_tick_gap_ms':max_tick_gap,
                'requested_throttle':round(requested_throttle,5),
                'requested_brake':round(requested_brake,5),
                'throttle_ramp_arrival_ms':0.,
                'brake_ramp_arrival_ms':round(brake_arrival*1000.,3),
                'ramp_forecast_ms':round(controller.speed.ramp_forecast.compute_ms,4),
                'throttle_ramp_credit_kmh':0.,
                'ramp_predicted_speed_kmh':(round(controller.speed.ramp_forecast.predicted_speed*3.6,3)
                    if controller.speed.ramp_forecast.predicted_speed is not None else ''),

                'steering_preview_m':round(controller.steering.preview_m,3),

                'long_preview_m':round(controller.steering.long_preview_m,3),

                'long_preview_steer':round(controller.steering.long_preview_steer,6),

                'linked_bend_yaw_radps':round(controller.steering.linked_bend_yaw,6),

                'preview_yaw_reduction_radps':round(controller.steering.preview_yaw_reduction,6),

                'steering_target_yaw_radps':round(controller.steering.target_yaw_rate,5),
                'steering_rotation_goal_radps':round(controller.steering.rotation_goal,5),
                'steering_rotation_actual_radps':round(-float(frame.angvel_y),5),
                'steering_rotation_error_radps':round(controller.steering.rotation_error,5),
                'steering_rotation_predicted_radps':round(controller.steering.rotation_predicted,5),
                'steering_rotation_response':round(controller.steering.rotation_response,5),
                'steering_rotation_integral':round(controller.steering.rotation_integral,5),
                'steering_rotation_rear_weight':round(controller.steering.rotation_rear_weight,5),
                'steering_projected_line_error_m':round(controller.steering.rotation_projected_offset,5),
                'steering_projected_heading_error_rad':round(controller.steering.rotation_projected_heading,5),
                'steering_prediction_horizon_ms':round(controller.steering.rotation_prediction_horizon*1000.,3),

                'initial_steering_response':round(controller.steering.initial_steering_response,5),
                'steering_response_check':controller.steering.response_check,
                'steering_response_yaw_gap':round(controller.steering.response_yaw_gap,5),
                'steering_response_rear_growth':round(controller.steering.response_rear_growth,5),

                'crossing_station_m':controller.steering.crossing_station,

                'crossing_course_angle_rad':controller.steering.crossing_angle,

                'crossing_yaw_build_radps':round(controller.steering.crossing_yaw_build,5),

                'crossing_slip_rate_radps':round(controller.steering.slip_rate,5),
                'steering_rotation_slip_rate_radps':round(controller.steering.rotation_slip_rate,5),
                'steering_rotation_anticipation_radps':round(controller.steering.rotation_anticipation,5),

                'crossing_steer':round(controller.steering.crossing_steer,5),

                'speed_plan_build_ms':round(controller.speed.cache_build_ms,3),

                'learning_push_percent':round(100*controller.speed.learning_push,3),

                'corner_probe_percent':round(100*controller.speed.corner_probe,3),

                'brake_probe_percent':round(100*controller.speed.brake_probe,3),

                'grip_margin':tune.grip_limit_margin,
                'grip_discovery_phase':discovery_range(profile['values'].get('grip_discovery',{}),frame.speed_mps).get('phase',''),
                'grip_discovery_target_g':discovery_range(profile['values'].get('grip_discovery',{}),frame.speed_mps).get('target_g',''),
                'grip_discovery_advance_m':discovery_range(profile['values'].get('grip_discovery',{}),frame.speed_mps).get('advance_m',''),

                'mechanical_grip_g':profile['values']['Grp'],


                'front_grip_scale':round(controller.speed.front_grip_scale,5),

                'rear_grip_scale':round(controller.speed.rear_grip_scale,5),

                'live_corner_budget_g':round(controller.speed.grip_g(frame.speed_mps,profile['values'])

                    *min(controller.speed.front_grip_scale,controller.speed.rear_grip_scale)

                    *(1.-controller.speed.corner_reserve(frame.speed_mps,tune))

                    *(1.+controller.speed.corner_probe),4),

                'grip_budget_g':round((1.-tune.grip_limit_margin) *

                        sector_target

                        *(1.+controller.speed.corner_probe),5),

                'controller_ms':round((controller_end_ns-controller_start_ns)/1e6,4),
                'shift_evaluation_ms':round((shift_end_ns-controller_end_ns)/1e6,4),
                'shift_power_fit_ms':round(getattr(shifter._engine,'last_power_fit_ms',0.),4),
                'output_preparation_ms':round((report_start_ns-shift_end_ns)/1e6,4),
                'gamepad_report_ms':round((output_start_ns-report_start_ns)/1e6,4),

                'output_submit_ms':round((output_end_ns-output_start_ns)/1e6,4),

                'display_publish_ms':display_publish_ms,

                'game_tick_delta_ms':game_tick_delta_ms,

                'observed_game_steer':round(frame.steer/127.,4),

                'observed_game_throttle':round(frame.accel/255.,4),

                'observed_game_brake':round(frame.brake/255.,4),

                'observed_gear':frame.gear,

                'vehicle_model_key':profile['key'],'vehicle_model_generation':profile['generation'],

                'learning_revision':profile.get('learning_revision',0),

                'tune_speed_adjustment_percent':round(100*tune.speed_adjustment,1),
                'tune_grip_limit_margin_percent':round(100*tune.grip_limit_margin),'tune_self_learning_speed':tune.self_learning_speed,

                'tune_turn_anticipation':0.,'tune_brake_force':0.,

                'tune_high_margin':tune.high_margin,'tune_lateral_margin':tune.lateral_margin,'tune_traction_margin':tune.traction_margin,

                'tune_oscillation':0.,'tune_brake_margin':tune.brake_margin,

                'target_rate_mps2':round(controller.speed.target_speed_rate,3),

                'actual_speed_rate_mps2':round(controller.speed.actual_speed_rate,3),

                'trail_brake_reduction':round(controller.speed.braking.trail_brake_reduction,4),

                'exit_brake_reduction':round(controller.speed.braking.exit_brake_reduction,4),

                'exit_decel_needed_mps2':controller.speed.exit_decel_needed,

                'driven_slip':round(controller.speed.traction.driven_slip,4) if controller.speed.traction.slip_ready else '',

                'slip_target':round(controller.speed.traction.slip_target,4),
                'traction_slip_source':'derived',
                'traction_slip_status':controller.speed.traction.slip_status,

                'pedal_learning_context':(profile['values'].get('_pedal_corrections') or {}).get('key',''),
                'pedal_correction_revision':(profile['values'].get('_pedal_corrections') or {}).get('revision',0),
                'pedal_learning_active':int(tune.pedal_correction_learning_enabled and not tune.mini_sector_learning_enabled
                    and profile['values'].get('_reference_speed_tracking',False)),
                'learned_throttle_correction':round(getattr(controller.speed,'learned_throttle_correction',0.),5),
                'learned_brake_correction':round(getattr(controller.speed,'learned_brake_correction',0.),5),
                'throttle_request':round(controller.speed.traction.throttle_request,4),
                'pedal_response_horizon_ms':round(controller.speed.pedal_response_horizon_s*1000.,3),
                'pedal_predicted_error_kmh':round(controller.speed.pedal_predicted_error*3.6,3),
                'pedal_response_rate_mps2':controller.speed.pedal_response_rate,
                'pedal_response_throttle':controller.speed.pedal_response_throttle,
                'pedal_response_brake':controller.speed.pedal_response_brake,
                'speed_reference_lead_ms':REFERENCE_SPEED_LEAD_S*1000.,
                'unled_target_kmh':controller.speed.unled_target_kmh,

                'understeer_lift':int(understeer_lift),
                'front_axle_lateral_slip':round(controller.speed.traction.front_lateral_slip,5),
                'rear_axle_lateral_slip':round(controller.speed.traction.rear_lateral_slip,5),
                'understeer_throttle_cut':round(controller.speed.traction.understeer_throttle_cut,4),

                'traction_cut':round(controller.speed.traction.traction_cut,4),

                'required_decel_mps2':round(controller.speed.braking.required_decel,3),

                'full_brake_demand':int(controller.speed.braking.full_brake_demand),

                'full_brake_retained':int(controller.speed.braking.full_brake_retained),

                'brake_hold_frames_remaining':controller.speed.braking.brake_hold_frames,

                'calibrated_brake':round(controller.speed.braking.calibrated_brake,4),

                'plan_floor_kmh':(round(controller.speed.plan_floor*3.6,3)
                    if controller.speed.plan_floor is not None else ''),

                'forecast_target_kmh':round(controller.speed.forecast_target*3.6,3),

                'trajectory_ms':round(controller.speed.trajectory.compute_ms,4),

                'forecast_end_m':round(controller.speed.trajectory.end_station,3),

                'forecast_minimum_kmh':round(controller.speed.trajectory.minimum_speed*3.6,3),

                'forecast_required_decel_mps2':round(controller.speed.trajectory.required_decel,4),

                'brake_decel_credit_kmh':round(controller.speed.decel_credit*3.6,3),

                'measured_lateral_g':round(frame.ax/9.80665,4),

                'measured_longitudinal_g':round(frame.az/9.80665,4),

                'line_demand_g':round(frame.speed_mps**2*abs(fix.curvature)/9.80665,4),

                'front_combined_slip':round(max(abs(frame.combined_slip_fl),abs(frame.combined_slip_fr)),4),

                'rear_combined_slip':round(max(abs(frame.combined_slip_rl),abs(frame.combined_slip_rr)),4),

                'anticipated_speed_error_mps':round(controller.speed.pedal_error,3),

                'throttle_target_kmh':round((controller.speed.throttle_target if controller.speed.throttle_target is not None else controller.speed.forecast_target)*3.6,3),

                'throttle_pickup_credit_kmh':round(controller.speed.throttle_pickup_credit*3.6,3),

                'line_pickup_throttle':round(controller.speed.traction.line_pickup_throttle,4),
                'speed_error_throttle':round(controller.speed.traction.speed_error_throttle,4),

                'corner_brake_lead_s':round(controller.speed.corner_brake_lead_s,4),

                'planned_decel_mps2':round(controller.speed.planned_decel,3),



                'yaw_rad':round(frame.yaw,5),'yaw_rate_radps':round(frame.angvel_y,5),

                'road_curvature':round(fix.curvature,6),

                'lap_no':frame.lap_no,'lap_t':frame.cur_lap_time,'car_ordinal':frame.car_ordinal,

                'car_pi':frame.car_pi,'speed_kmh':round(frame.speed_kmh,2),

                'mini_sector_speed_base_percent':controller.speed.mini_speed_base_percent if decision.state=='TRACK' else None,
                'mini_sector_speed_percent':controller.speed.mini_speed_percent if decision.state=='TRACK' else None,
                'mini_sector_speed_best_percent':controller.speed.mini_speed_best_percent if decision.state=='TRACK' else None,
                'mini_sector_speed_effective_percent':controller.speed.mini_speed_effective_percent if decision.state=='TRACK' else None,
                'mini_sector_speed_revision':controller.speed.mini_speed_revision,
                'speed_baseline_generation':baseline_generation(profile),
                'speed_baseline_record_id':(profile['values'].get('_promoted_speed_profile') or {}).get('record_id',''),
                'target_kmh':round(decision.target_speed_mps*3.6,2),
                'speed_plan_mode':getattr(controller.speed,'baseline_mode',''),
                'speed_plan_reference':(getattr(controller.speed,'_reconstruction',None) or {}).get('source_reference',''),
                'speed_plan_vehicle':(getattr(controller.speed,'_reconstruction',None) or {}).get('model_vehicle',''),
                'anna_reference_kmh':getattr(controller.speed,'anna_reference_kmh',None) if decision.state=='TRACK' else None,
                'reconstructed_kmh':getattr(controller.speed,'reconstructed_kmh',None) if decision.state=='TRACK' else None,
                'reconstruction_delta_kmh':(controller.speed.reconstructed_kmh-controller.speed.anna_reference_kmh)
                    if decision.state=='TRACK' and getattr(controller.speed,'reconstructed_kmh',None) is not None
                    and getattr(controller.speed,'anna_reference_kmh',None) is not None else None,
                'reconstruction_constraint':getattr(controller.speed,'reconstruction_constraint','') if decision.state=='TRACK' else '',
                'requested_corner_kmh':getattr(controller.speed,'requested_corner_kmh',None) if decision.state=='TRACK' else None,
                'mini_sector_speed_offset_kmh':getattr(controller.speed,'trial_delta_kmh',0.) if decision.state=='TRACK' else None,

                'shift_range_min_kmh':shifter.range_min_kmh,'shift_range_max_kmh':shifter.range_max_kmh,
                'shift_reference':(profile['values'].get('reference_shift_ranges') or {}).get('reference_file',''),
                'gear':frame.gear,'rpm':round(frame.rpm,1),

                'max_rpm':round(frame.max_rpm,1),'shift_reason':shift.reason,

                'lower_gear_rpm_at_speed':round(shifter.lower_gear_rpm) if shifter.lower_gear_rpm is not None else '',

                'x':frame.pos_x,'y':frame.pos_y,'z':frame.pos_z,

                'progress_m':round(fix.s,3),'lateral_error_m':round(fix.lateral_m,4),

                'heading_error_rad':round(decision.heading_error_rad,5),

                'steer':round(steer,4),'steering_request':round(decision.steer,4),

                'inside_steer_release':round(controller.steering.inside_steer_release,5),
                'oversteer_weight':round(controller.steering.oversteer_weight,5),
                'oversteer_steer':round(controller.steering.oversteer_steer,5),


                'rotation_gap_steer':round(controller.steering.rotation_gap_steer,5),

                'steering_calibration_id':session['steering_calibration_id'],

                'throttle':round(throttle,4),'brake':round(brake,4),

                'shift':shift.event,'estimated_grip_g':round(grip_g(frame.speed_mps,profile['values']),3),

                'grip_utilisation':round(math.hypot(frame.ax,frame.az)/(9.80665*controller.speed.grip_g(frame.speed_mps,profile['values'])),3),

                'logic_mini_sector':min(len(worker.gates)-1,max(1,bisect_right(worker.gates,fix.s))),

                'feedback_peak_lead':controller.steering.logic.peak_lead,

                'peak_steer':round(controller.steering.peak_steer,5),

                'tracking_trim':round(controller.steering.tracking_trim,5),

                'shift_lead_rpm':round(shifter.shift_lead_rpm,2),

                'rotation_trim':round(controller.steering.rotation_trim,5),'pickup_speed_credit':round(controller.speed.traction.pickup_trim,5),

                'release_trim':round(controller.speed.braking.release_trim,5),

                'controller_state':decision.state,'manual_override':False,'physical_xbox_buttons':manual.devices.passthrough[0],

                'impact_g':round(math.hypot(frame.ax,frame.az)/9.80665,3),

                'forward_velocity_mps':round(frame.vel_z,3)}

            status=None

            if now-last_status>.20:

                status={'speed_plan_mode':getattr(controller.speed,'baseline_mode','Reference speed baseline'),
                    'utc':utc_now(),'speed_kmh':round(frame.speed_kmh,1),

                    'target_kmh':round(decision.target_speed_mps*3.6,1),'line_error_m':round(fix.lateral_m,3),

                    'steer':round(steer,3),'throttle':round(throttle,3),'brake':round(brake,3),

                    'car':vehicle_key(*car),'vehicle_model_key':profile['key'],'vehicle_model_generation':profile['generation'],

                    'learning_push_percent':round(100*controller.speed.learning_push,2),

                    'corner_probe_percent':round(100*controller.speed.corner_probe,2),

                    'brake_probe_percent':round(100*controller.speed.brake_probe,2),

                    'learning_revision':profile.get('learning_revision',0),'gear':frame.gear,'rpm':round(frame.rpm,0),

                    'shift':shift.reason,'state':decision.state,

                    'x':round(frame.pos_x,3),'y':round(frame.pos_y,3),'z':round(frame.pos_z,3),

                    'heading_rad':round(controller.steering.world_course(frame),6),

                    'reference_progress_m':round(fix.s,3)}

                last_status=now

            worker.record(frame,packet,now,grip_g(frame.speed_mps,profile['values']),

                          row,issued,status)

            recording=True

            if now-last_notice>6.:

                worker.message(f'[APEX5] line={fix.lateral_m:+.2f}m speed={frame.speed_kmh:.0f}/{decision.target_speed_mps*3.6:.0f}kmh steer={steer:+.2f} shift={shift.reason}')

                last_notice=now

    except KeyboardInterrupt:

        print('[APEX5] Explicit disengagement',flush=True)

    finally:

        try:release_pad(pad)

        except Exception:pass

        if display:display.close()

        try:sock.close()

        except Exception:pass

        worker.close()



def main():
    from .v5_vehicle_saves import learning_workspace
    with learning_workspace():return _drive_main()


if __name__=='__main__':main()

