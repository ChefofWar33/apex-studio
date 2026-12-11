"""Attribution of checkpoint and collision adjustments sharing the same automatic margin."""
import json
from collections import defaultdict
from functools import lru_cache


def signed_margin(point):
    return point['margin_m'] * (1 if point['direction']=='left' else -1)


def _anchor(point):
    return point.get('mini'),point.get('s_m'),point.get('boundary')


@lru_cache(maxsize=8)
def _legacy_events(sessions,route_key):
    groups=defaultdict(list)
    for log in sorted(sessions.glob('*/track_events.jsonl')):
        try:
            context=json.loads(log.with_name('reference_context.json').read_text(encoding='utf8'))
            if context['source_file_sha256'][:20]!=route_key:continue
            for line in log.read_text(encoding='utf8').splitlines():
                step=json.loads(line).get('line_correction')
                if step and 'change_m' in step and 'direction' in step:
                    groups[_anchor(step)].append(step)
        except (OSError,ValueError,KeyError):continue
    return groups


def recover_marker_steps(track,sessions,route_key):
    for auto in track.get('auto_margins',{}).values():
        for point in auto.get('points',[auto]):
            missing={kind for kind in point.get('sources',[point.get('cause','checkpoint')])
                     if kind in ('checkpoint','collision') and kind+'_steps' not in point}
            if not missing:continue
            events=_legacy_events(sessions,route_key).get(_anchor(point),[])
            fields=('waypoint_id','lap_start_ms','lap_no','direction','margin_m','change_m','cause')
            end=next((i for i in reversed(range(len(events))) if all(
                point.get(k)==events[i].get(k) for k in fields)),None)
            history=events[:end+1] if end is not None else [point]
            expected=signed_margin(point)
            steps={kind:defaultdict(list) for kind in missing}
            for step in reversed(history):
                if abs(signed_margin(step)-expected)>.005 or 'change_m' not in step:break
                kind=step.get('cause','checkpoint')
                if kind in missing and step.get('waypoint_id'):
                    steps[kind][step['waypoint_id']].append(step['change_m'])
                expected=round(expected-step['change_m'],2)
                if expected==0:break
            for kind,group in steps.items():
                point[kind+'_steps']={wid:list(reversed(values)) for wid,values in group.items()}
            if expected:point['partial_history']=True


def effective_point(point,reverted):
    removed=sum(sum(point.get(field,{}).get(wid,())) for wid in reverted
                for field in ('collision_steps','checkpoint_steps'))
    if not removed:return point
    value=max(-3.,min(3.,round(signed_margin(point)-removed,2)))
    return dict(point,margin_m=abs(value),direction='left' if value>=0 else 'right')
