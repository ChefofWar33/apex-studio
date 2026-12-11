"""A parked, brake-held steering sweep for measuring the game's input curve."""
import argparse
import csv
import json
import socket
import time
from pathlib import Path

from apex_ai.fh6_telemetry import parse_packet
from apex_ai.human_priority import SeamlessHumanPriority
from apex_ai.v5_driver import forza_focused, compose_drive_report, release_pad
from apex_ai.v5_steering_calibration import fit_logs


def publish(phase, percent=0, **values):
    print('[APEX5 CALIBRATION] '+json.dumps(dict(phase=phase,percent=percent,**values)),flush=True)


def waiting_reason(frame,focused,human):
    if not focused:return 'Return focus to Forza'
    if not frame.is_race_on:return 'Resume Forza to send active telemetry'
    if frame.speed_mps>.5:return f'Waiting for the car to stop ({frame.speed_kmh:.1f} km/h)'
    if human:return 'Release physical steering, throttle and brake'
    return ''


def sweep_commands():
    levels=[0.,.1,.2,.25,*[i/20 for i in range(6,21)]]
    sweep=levels+levels[-2::-1]+[-v for v in levels[1:]]+[-v for v in levels[-2::-1]]
    return sweep*3


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port',type=int,required=True)
    parser.add_argument('--log',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    import vgamepad as vg

    manual=SeamlessHumanPriority()
    pad=vg.VX360Gamepad()
    manual.virtual_created()
    commands=sweep_commands()
    stage=0
    started=False
    deadline=time.perf_counter()+120.
    last_packet=time.perf_counter()
    last_wait=''
    last_notice=0.
    try:
        with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as sock:
            sock.bind(('127.0.0.1',args.port))
            sock.settimeout(.05)
            with args.log.open('w',newline='',encoding='utf8') as stream:
                writer=csv.DictWriter(stream,fieldnames=('packet_received_ns','game_timestamp_ms',
                    'steer','observed_game_steer','speed_kmh','stage'))
                writer.writeheader()
                publish(f'Waiting for Forza telemetry on UDP {args.port}')
                while stage<len(commands):
                    now=time.perf_counter()
                    try:
                        packet=sock.recv(2048)
                        received=time.perf_counter_ns()
                    except socket.timeout:
                        if started and now-last_packet>.5:
                            raise RuntimeError('Telemetry stopped. Measurement stopped and steering released.')
                        if now>deadline:
                            raise RuntimeError('Measurement timed out waiting for a parked car and Forza focus.')
                        if not started and now-last_notice>=1.:
                            publish(f'Waiting for telemetry on UDP {args.port}; resume Forza with Data Out enabled')
                            last_notice=now
                        continue
                    frame=parse_packet(packet)
                    if frame is None:continue
                    focused=forza_focused()
                    human=manual.poll(now,focused=focused)
                    reason=waiting_reason(frame,focused,human)
                    if reason:
                        if started:
                            raise RuntimeError('Measurement stopped: '+reason)
                        if reason!=last_wait or now-last_notice>=1.:
                            publish(reason,speed_kmh=frame.speed_kmh,focused=focused,physical_input=bool(human))
                            last_wait=reason;last_notice=now
                        if now>deadline:raise RuntimeError('Measurement timed out waiting for a parked car.')
                        continue
                    last_packet=now
                    if not started:
                        started=True
                        stage_started=now
                    elif now-stage_started>=.22:
                        stage+=1
                        stage_started=now
                        if stage==len(commands):break
                    command=commands[stage]
                    compose_drive_report(pad,command,0.,1.,0,(0,0,0,0))
                    pad.update()
                    writer.writerow(dict(packet_received_ns=received,game_timestamp_ms=frame.timestamp_ms,
                        steer=command,observed_game_steer=frame.steer/127.,
                        speed_kmh=frame.speed_kmh,stage=stage))
                    if now-stage_started<.05:
                        publish('Measuring steering',round(100*stage/len(commands)),
                                issued=command,observed=frame.steer/127.)
        release_pad(pad)
        publish('Validating independent sweep samples',100)
        report=fit_logs([args.log],args.output)
        publish('Calibration ready' if report['accepted'] else 'Validation failed; repeat measurement',100)
        return 0 if report['accepted'] else 1
    except Exception as exc:
        publish(str(exc),0,error=True)
        print(str(exc),flush=True)
        return 1
    finally:
        release_pad(pad)


if __name__=='__main__':
    raise SystemExit(main())
