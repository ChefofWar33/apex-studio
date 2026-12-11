"""APEX 5 application settings: race control and recording preferences."""
from __future__ import annotations
import json
from .paths import CONFIG,ensure_dirs
from .v5_vehicle import atomic_json

DEFAULTS={'toggle_hotkey':'F8','record_hotkey':'F9',
          'telemetry_port':7777,'demonstration_file':'','grip_limit_margin_percent':20,'speed_adjustment_percent':0.,'self_learning_speed':100,
          'grip_offsets_enabled':False,
          'vehicle_learning_enabled':True,'grip_offset_learning_enabled':False,
          'mini_sector_speed_learning_enabled':False,'mini_sector_speed_reset':0,
          'pedal_correction_learning_enabled':True,
          'map_overlay_position':None,'reference_history':[],
          'vehicle_model':None,'track_names':{},'removed_reference_tracks':{},'vehicle_names':{},'deleted_vehicle_ids':[]}

def validate(settings):
    for key in ('grip_offsets_enabled','vehicle_learning_enabled','grip_offset_learning_enabled','mini_sector_speed_learning_enabled','pedal_correction_learning_enabled'):
        if type(settings[key]) is not bool:
            raise ValueError(f'{key} must be true or false')
    for key,maximum in (('grip_limit_margin_percent',40),('self_learning_speed',100)):
        if type(settings[key]) is not int or not 0<=settings[key]<=maximum:
            raise ValueError(f'{key} must be a whole percentage from 0 to {maximum}')
    if type(settings['mini_sector_speed_reset']) is not int or settings['mini_sector_speed_reset']<0:raise ValueError('Invalid mini-sector speed reset')
    speed=settings['speed_adjustment_percent']
    if type(speed) not in (int,float) or not -20.<=speed<=40. or abs(speed*10-round(speed*10))>1e-8:
        raise ValueError('Speed adjustment must be -20.0% to +40.0% in 0.1% steps')
    model=settings.get('vehicle_model')
    if model is not None and not (isinstance(model,list) and len(model)==3
            and all(type(v) is int and v>=0 for v in model[:2])
            and (model[2] is None or type(model[2]) is int and model[2]>=0)):
        raise ValueError('Invalid vehicle model selection')
    if not isinstance(settings['reference_history'],list) or not all(isinstance(p,str) for p in settings['reference_history']):
        raise ValueError('Invalid reference lap history')
    position=settings.get('map_overlay_position')
    if position is not None and not (isinstance(position,list) and len(position)==2 and all(type(v) is int for v in position)):
        raise ValueError('Map overlay position must contain two screen coordinates')
    if not isinstance(settings.get('demonstration_file'),str):raise ValueError('Reference must be a path')
    if settings['toggle_hotkey']==settings['record_hotkey']:
        raise ValueError('Hotkeys must differ')
    if any(settings[k] not in [f'F{i}' for i in range(6,12)] for k in ('toggle_hotkey','record_hotkey')):
        raise ValueError('Use F6–F11 shortcuts')
    if type(settings['telemetry_port']) is not int or not 1<=settings['telemetry_port']<=65535:
        raise ValueError('Invalid UDP telemetry port')

def with_defaults(data):
    cfg={**DEFAULTS,**{k:data[k] for k in DEFAULTS if k in data}}
    cfg['grip_offsets_enabled']=False
    cfg['grip_offset_learning_enabled']=False
    cfg['self_learning_speed']=100  # Legacy log field; grip trial is fixed at 10%.
    if 'grip_limit_margin_percent' not in data and 'pace_percent' in data:
        pace=data['pace_percent']
        if type(pace) is not int or not 0<=pace<=100:raise ValueError('Invalid saved pace')
        cfg['grip_limit_margin_percent']=round(.4*(100-pace))
    validate(cfg)
    return cfg


def load():
    ensure_dirs()
    if not CONFIG.is_file():return dict(DEFAULTS)
    data=json.loads(CONFIG.read_text(encoding='utf8'))
    if not isinstance(data,dict):raise ValueError('Invalid settings JSON')
    return with_defaults(data)

def save(config):
    cfg=with_defaults(config)
    ensure_dirs();atomic_json(CONFIG,cfg)
    return cfg
