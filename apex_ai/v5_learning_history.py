"""Displayable measurements and revision history for a vehicle configuration."""
import json
import math
from collections import Counter, deque
from pathlib import Path
from statistics import median

from .v5_control_types import G
from .v5_live_response import clean_response_data

HISTORY_WINDOW_LIMIT = 1280

SCALARS = {
    'Grp': ('Lateral grip', 'g'), 'Trc': ('Acceleration grip', 'g'),
    'Pwr': ('Peak power', 'kW'),
}


def observations_by_strategy(pending):
    groups = set()
    for name, samples in pending.items():
        if not samples:
            continue
        kind = name.split('/')[0]
        if kind == 'Trc':
            groups.add('traction')
        elif kind == 'Brk' or kind.startswith('brake_'):
            groups.add('braking')
        elif kind in ('power', 'ratio'):
            groups.add('shifting')
        else:
            groups.add('grip')
    return [g for g in ('grip', 'traction', 'braking', 'shifting') if g in groups]


def observed_signals(pending):
    labels = {'corner_limit':'widening front-grip limit by speed', 'corner_limit_1kmh':'front-grip limit per km/h', 'tested_grip':'verified grip trials by speed', 'limit_grip':'full-lock lateral grip by speed',
              'outside_grip':'full-lock rotation shortfall', 'rear_grip':'rear slip, upward evidence',
              'grip': 'cornering grip', 'saturated': 'front grip ceiling',
              'Trc': 'acceleration grip', 'Brk': 'peak braking',
              'brake_straight': 'straight-line brake response', 'brake_loaded': 'cornering brake response',
              'ratio': 'gear ratios', 'power': 'power by RPM'}
    signals = {key.split('/')[0] for key, values in pending.items() if values}
    names = [label for key, label in labels.items() if key in signals]
    if any(key.startswith('Rsp') for key in signals):names.insert(0, 'steering response')
    return names


def measurements(profile, *, include_power_bins=True):
    values = profile['values']
    result = {title: (unit, values[key] / (1000 if key == 'Pwr' else 1))
              for key, (title, unit) in SCALARS.items() if key in values}
    for speed, entry in values.get('grip_curve', {}).items():
        result[f'Lateral grip at {float(speed)*3.6:g} km/h'] = ('g', entry['observed_g'])
    for speed, value in values.get('online_grip_ceilings', {}).items():
        result[f'Grip ceiling at {float(speed)*3.6:g} km/h'] = ('g', value)
    for speed, value in values.get('outside_grip_ceilings', {}).items():
        result[f'Outward drift ceiling at {float(speed)*3.6:g} km/h'] = ('g', value)
    for speed,g in values.get('grip_limit_curve',()):
        result[f'Lateral grip limit at {speed*3.6:g} km/h']=('g',g)
    for kmh,reduction in values.get('corner_grip_reduction_pct',{}).items():
        result[f'Corner grip reduction at {kmh} km/h']=('%',reduction)
    for kmh,reduction in values.get('corner_grip_1kmh_pct',{}).items():
        result[f'Corner grip reduction at {kmh} km/h']=('%',reduction)
    shift = profile.get('shift', {})
    for gear, ratio in shift.get('rpm_per_mps_by_gear', {}).items():
        result[f'Gear {gear} ratio'] = ('RPM per m/s', ratio)
    if include_power_bins:
        for rpm, watts in shift.get('power_w_by_rpm', {}).items():
            result[f'Power at {rpm} RPM'] = ('kW', watts/1000)
    limiter=shift.get('confirmed_limiter_rpm') or shift.get('observed_upper_rpm')
    if limiter:
        result['Usable RPM ceiling']=('RPM',limiter)
    if values.get('grip_curve_raise_g',0.):
        result['Legacy grip curve increase']=('g',values['grip_curve_raise_g'])
    return result


def significant_change(old,new):
    if old is None or new is None:return old!=new
    return abs(new-old)>=.01-1e-12


def revision_entry(previous, current, windows, pending):
    count_power_samples=current.get('shift',{}).get('power_sample_mode') in ('first_rpm','max_rpm')
    before=measurements(previous,include_power_bins=not count_power_samples)
    after=measurements(current,include_power_bins=not count_power_samples)
    changes = []
    for title in dict.fromkeys((*after, *before)):
        unit, old = before.get(title, ('', None))
        unit, new = after.get(title, (unit, None))
        if significant_change(old,new):
            changes.append([title, unit, old, new])
    if count_power_samples:
        old=len(previous.get('shift',{}).get('power_w_by_rpm',{}))
        new=len(current.get('shift',{}).get('power_w_by_rpm',{}))
        if new!=old:changes.append(['Power band samples','RPM points',old,new])
    return dict(revision=current['learning_revision'], saved=current['learning_updated'],
                windows=windows, groups=observations_by_strategy(pending), changes=changes)


def explain_revision(entry, prior, document, pending, origins, limit, evaluate):
    """Replay this save without each new signal or sector span on the storage worker.

    Earlier car evidence stays in every trial. Omitting a window that spans a
    timing gate removes it as a unit, since it produced only one measurement.
    """
    locations = []
    ids = {}
    samples = {}
    spans = set()
    for name, values in pending.items():
        rows = []
        sources = list(origins.get(name, ()))
        for i, value in enumerate(values):
            origin = sources[i] if i < len(sources) else None
            if origin is not None and origin not in ids:
                lap, start, end, minis = origin
                ids[origin] = len(locations)
                locations.append(dict(lap=lap, start_ms=start, end_ms=end, minis=list(minis)))
                if minis:spans.add(minis)
            rows.append([value, ids.get(origin)])
        samples[name] = rows

    entry.update(locations=locations, samples=samples, reasons={})
    if not entry['changes']:
        return

    need_power_bins=any(title.startswith('Power at ') for title,_,_,_ in entry['changes'])
    def trial(evidence, added=None):
        if added is None:
            added={name:list(pending[name]) for name in pending
                   if evidence.get(name)!=prior.get(name)}
        profile = evaluate({**document, 'observations': evidence, '_admitted':added})
        return {key:value for key,(_,value) in measurements(profile,include_power_bins=need_power_bins).items()}

    full = document['observations']
    start = trial(prior)
    after = {key: value for key, _, _, value in entry['changes']}
    reasons = entry['reasons']
    for title in after:
        reasons[title] = {'signals': [], 'sectors': []}

    for name in samples:
        without = dict(full)
        if name in prior:without[name] = prior[name]
        else:without.pop(name)
        omitted = trial(without)
        # Including the signal alone also detects equally strong evidence
        # from two sources when either would produce the same maximum.
        alone = trial({**prior, name: full[name]})
        for title, value in after.items():
            if omitted.get(title) != value or alone.get(title) != start.get(title):
                reasons[title]['signals'].append(name)

    for span in sorted(spans):
        evidence = dict(prior)
        added = {}
        for name, rows in samples.items():
            kept = [value for value, idx in rows if idx is None or tuple(locations[idx]['minis']) != span]
            if kept:
                evidence[name] = (prior.get(name, []) + kept)[-limit:]
                added[name]=kept
        omitted = trial(evidence, added)
        for title, value in after.items():
            signals = reasons[title]['signals']
            used = {idx for name in signals for _, idx in samples[name]
                    if idx is not None and tuple(locations[idx]['minis']) == span}
            if used:
                reasons[title]['sectors'].append(dict(minis=list(span), windows=len(used),
                                                       without=omitted.get(title)))
    for reason in reasons.values():
        reason['support'] = {name:len(full[name]) for name in reason['signals']}


def _signal_summary(name, samples, grip_source=None):
    kind, _, bucket = name.partition('/')
    value = median(row[0] for row in samples)
    if kind.startswith('Rsp'):
        return f'{SCALARS[kind][0]} measured {value:.2f} rad/s per unit stick during steady steering.'
    if kind=='corner_limit_1kmh' and grip_source=='understeer_lift':
        return f'Front slip during understeer correction indicated a {value:.2f}% grip reduction near {bucket} km/h.'
    if kind in ('corner_limit','corner_limit_1kmh'):
        return f'Front slip and widening line error indicated a {value:.2f}% grip reduction near {bucket} km/h.'
    if kind == 'tested_grip':
        return f'A full-lock saturated trial measured {value:.2f} g near {float(bucket)*3.6:.2f} km/h while tracking the line.'
    if kind == 'outside_grip':
        return f'Full lock with sustained front slip, increasing outside error and rotation below the delayed request measured {value:.2f} g near {float(bucket)*3.6:.2f} km/h. This evidence can only lower the grip estimate.'
    if kind == 'rear_grip':
        return f'Rear slip during rotation measured {value:.2f} g near {float(bucket)*3.6:.2f} km/h. This evidence can only raise the grip estimate.'
    if kind == 'limit_grip':
        return f'Full steering and sustained axle slip supported {value:.2f} g combined tyre capacity near {float(bucket)*3.6:.2f} km/h, accounting for lateral load and corroborated acceleration or braking.'
    if kind == 'grip':
        return f'Yaw and lateral acceleration supported {value:.2f} g near {float(bucket)*3.6:.2f} km/h.'
    if kind == 'saturated':
        return f'At sustained front grip limitation the car delivered {value:.2f} g near {float(bucket)*3.6:.2f} km/h.'
    if kind == 'Brk':
        return f'At near-full brake, telemetry and speed loss agreed on {value:.2f} g of deceleration.'
    if kind == 'Trc':
        return f'At high throttle with limited wheelspin, speed gain confirmed {value:.2f} g of acceleration.'
    if kind.startswith('brake_'):
        load = 'under corner load' if kind == 'brake_loaded' else 'in a straight-line braking window'
        return f'Steady braking near {int(bucket)*25}% pedal produced {value/G:.2f} g {load}.'
    if kind == 'ratio':
        return f'In gear {bucket}, RPM divided by road speed held near {value:.2f} RPM per m/s.'
    if kind == 'power':
        return f'Under sustained high throttle, engine power measured {value/1000:.2f} kW near {bucket} RPM.'
    return 'New telemetry entered the estimate.'


def _reading(value, unit):
    return '—' if value is None else f'{value:.2f} {unit}'.strip()


def _change_reason(brief, old, new):
    """Describe the actual stored change, including derived and historical estimates."""
    if old is None:
        descriptor = 'New stored value'
    elif new is None:
        descriptor = 'Stored value removed'
    else:
        descriptor = 'Raised stored value' if new > old else 'Lowered stored value'
    return f'{descriptor} · {brief}'


def _measurement_comparison(title, unit, old, signals, samples):
    """Compare like-for-like observations, without confusing a fitted value with a sample."""
    if old is None:
        return None
    values = []
    for signal in signals:
        kind, _, bucket = signal.partition('/')
        matching = (kind in SCALARS and SCALARS[kind][0] == title
                    or kind == 'ratio' and title == f'Gear {bucket} ratio'
                    or kind == 'power' and title == f'Power at {bucket} RPM'
                    or kind.startswith('brake_') and title.startswith('Braking ·'))
        if matching:
            scale = 1000 if kind in ('Pwr', 'power') else G if kind.startswith('brake_') else 1
            values.extend(row[0]/scale for row in samples.get(signal, ()))
    if not values:
        return None
    measured = median(values)
    relation = 'above' if measured > old else 'below' if measured < old else 'equal to'
    return f'Measured median {_reading(measured,unit)} was {relation} stored {_reading(old,unit)}.'


def event_rows(entry):
    """Build the visible event and the selectable evidence detail from the same record."""
    entry=clean_response_data(entry)
    locations = entry.get('locations', [])
    samples = entry.get('samples', {})
    context = entry.get('context', {})
    grip_source=context.get('corner_grip_source')
    track = context.get('track') or context.get('reference') or context.get('track_key')
    header = f"Revision {entry['revision']}" + (f' · {track}' if track else '')
    if entry.get('grip_published'):
        yield ('Whole track','Measured grip published','Speed plan settled','Qualified tyre-limit evidence',
               'Published the grip observations collected during speed optimization. Track speed offsets are rebased separately to avoid adding the same corner-speed gain twice.')
    if entry.get('curve_raise_mini') is not None:
        yield (str(entry['curve_raise_mini']),'Legacy grip curve increase','+0.01 g',
               'Clean mini-sector, close tracking',
               'Historical grip-raising system: completed a clean mini-sector and raised the fitted grip curve by 0.01 g. This is not a speed-plan trial.')
    if entry.get('grip_curve_locked'):
        yield ('Whole lap','Vehicle grip curve locked','Legacy sector tuning','Close tracking, lap time regressed',
               'The learned vehicle grip curve is fixed. Timed mini-sector grip targets now tune local pace; other vehicle strategies continue learning.')
    failure=entry.get('grip_trial_failure')
    if failure:
        speeds=', '.join(map(str,failure['approach_kmh']))
        yield (str(failure.get('mini') or 'Unrecorded'),'Discovery trial withdrawn',speeds+' km/h',
               'Front slip while drifting outside',
               f"Unconfirmed trial allowances withdrawn for {speeds} km/h, including the approach. "
               "Measured grip values remain subject to front-slip confirmation.")
    discovery=entry.get('initial_grip_discovery')
    if discovery:
        where=' → '.join(map(str,discovery.get('mini') or [])) or 'Unrecorded'
        yield (where,'Initial grip confirmed',f"{discovery['observed_g']:.2f} g",
               'Full lock and front slip',
               f"Reference-line ramp stopped after {discovery['advance_m']:.2f} m. "
               f"Sustained front slip measured {discovery['observed_g']:.2f} g at "
               f"{discovery['speed_mps']*3.6:.2f} km/h.")
    if entry.get('event') == 'profile_restore':
        lap = entry['lap']
        detail = f"Restored the saved vehicle values from the finish of lap {lap}, revision {entry['source_revision']}. New evidence starts here."
        yield (f'Lap {lap}', 'Vehicle calibration restored', '—', 'Saved lap calibration', detail)
        return
    if entry.get('event')=='lap_no_changes':
        lap=entry['lap']
        yield (f'Lap {lap}','No changes made','—','',f'Lap {lap}: No changes made')
        return
    changes=[row for row in entry['changes'] if significant_change(row[2],row[3])]
    if not changes:return
    for title, unit, old, new in changes:
        if title=='Legacy grip curve increase' and entry.get('curve_raise_mini') is not None:continue
        direct=entry.get('direct_power')
        if direct and title in ('Power band samples','Usable RPM ceiling','Peak power'):
            where=', '.join(map(str,direct['minis'])) or 'Unrecorded'
            brief='First full-throttle sample per RPM' if title!='Usable RPM ceiling' else 'Negative power under throttle at high RPM'
            detail=(f"Stored {direct['count']} new whole-RPM power samples; existing samples stay unchanged. "
                    f"Observed usable ceiling {direct['upper_rpm']:.0f} RPM." if title!='Usable RPM ceiling' else
                    'A single negative-power frame under throttle at high RPM triggered limiter protection. The preceding powered RPM peak sets the usable ceiling.')
            brief = _change_reason(brief, old, new)
            yield(where,title,f'{_reading(old,"")} → {_reading(new,unit)}',brief,brief+'\n'+detail)
            continue
        reason = entry.get('reasons', {}).get(title, {})
        signals = reason.get('signals', [])
        sectors = reason.get('sectors', [])
        if not entry['changes']:
            counts = Counter(tuple(loc['minis']) for loc in locations if loc['minis'])
            sectors = [dict(minis=list(span), windows=n) for span, n in counts.items()]
        def span_label(span):
            return '→'.join(str(mini) for mini in span)
        where = ', '.join(span_label(s['minis']) for s in sectors) or 'Unrecorded'
        change = (f'{_reading(old,"")} → {_reading(new,unit)}'
                  if entry['changes'] else 'Estimates held')
        lines = []
        for signal in signals:
            rows = samples.get(signal, [])
            if rows:
                summary = _signal_summary(signal, rows, grip_source)
                unit_name='frames' if signal.startswith('corner_limit_1kmh/') and grip_source=='understeer_lift' else 'windows'
                lines.append(f"{summary} Median of {len(rows)} new {unit_name}, {reason['support'][signal]} retained for this signal.")
        if lines:
            brief = _signal_summary(signals[0], samples[signals[0]], grip_source)
        elif 'reasons' not in entry:
            brief = 'Sector and reasoning were not recorded for this revision.'
        elif not entry['changes']:
            brief = 'The accepted windows left the saved estimates unchanged.'
        else:
            brief = 'Recalculating the saved profile changed this derived value. No individual new signal was isolated.'
        if not lines:lines.append(brief)
        if signals:
            if 'Brk' in signals and entry.get('full_brake_window_limit'):
                lines.append(f"Peak braking uses the median of up to the last {entry['full_brake_window_limit']} qualified full-brake windows, blended with the car baseline.")
            elif any(s.startswith('rear_grip/') for s in signals):
                lines.append('Rear-slip observations can increase a speed point and preserve every existing front-slip ceiling.')
            elif not any(s.startswith('outside_grip/') for s in signals) and any(signal.split('/')[0] in ('limit_grip','tested_grip','grip','saturated','Trc','Brk','brake_straight','brake_loaded') for signal in signals):
                lines.append('Capacity uses the median of newly accepted observations. Speed points feed a parabolic grip fit with local front-slip restrictions.')
            elif title=='Peak power':
                lines.append('Peak power is the highest value across the updated RPM bins.')
            elif title.startswith('Grip ceiling'):
                lines.append('The ceiling uses the upper range of sustained front-limited samples and respects demonstrated clean cornering grip.')
            elif title.startswith('Lateral grip at'):
                lines.append('The speed bin uses the 90th percentile of retained grip observations, with the measured baseline as a lower bound.')
            elif title=='Lateral grip':
                lines.append('The base grip estimate uses the strongest supported low-speed grip bin.')
            elif title.startswith('Braking ·'):
                lines.append('The brake response curve uses steady pedal observations at this load and preserves increasing pressure with deceleration.')
            elif title.startswith('Corner grip reduction at'):
                lines.append('The grip reduction for this speed uses the median of the last five observations.')
            else:
                statistic=('90th percentile' if title in ('Acceleration grip','Peak braking') else
                           '80th percentile' if title.startswith('Power at ') else 'median')
                lines.append(f'The learner blends the retained {statistic} with the baseline. Its weight grows with the number of retained windows.')
        # Use one line per sector span, whether or not removing it alone
        # changes the estimate. Never number the save location as the cause.
        if new is not None and sectors:
            required = [s for s in sectors if s.get('without') is None]
            if required:
                leads = ', '.join(span_label(s['minis']) for s in required)
                lines.insert(0, f'The estimate required the observed windows from mini {leads}.')
            else:
                ranked = sorted(sectors, key=lambda s: abs(new-s['without']), reverse=True)
                biggest = abs(new-ranked[0]['without'])
                leaders = [s for s in ranked if math.isclose(abs(new-s['without']), biggest, abs_tol=1e-10)]
                if biggest > 1e-10 and len(leaders) == 1:
                    primary = span_label(ranked[0]['minis'])
                    omitted = ranked[0]['without']
                    direction = 'raised' if new > omitted else 'lowered'
                    lines.insert(0, f'Mini {primary} had the largest effect. Its windows {direction} the estimate by {_reading(biggest,unit)} compared with {_reading(omitted,unit)} when omitted.')
                    where = primary + (f' (+{len(sectors)-1})' if len(sectors)>1 else '')
        ids = {idx for name in signals for _,idx in samples.get(name, ()) if idx is not None}
        for sector in sectors:
            span = sector['minis']
            laps = sorted({loc['lap'] for idx,loc in enumerate(locations)
                           if loc['minis']==span and (idx in ids or not entry['changes'])})
            where_lap = ' · lap ' + ', '.join(map(str,laps)) if laps else ''
            info = f"Mini {span_label(span)}{where_lap} · {sector['windows']} contributing windows"
            if 'without' in sector:
                value = sector['without']
                info += (' · same result without these windows' if value == new else
                         f' · omitting these windows gives {_reading(value,unit)}')
            lines.append(info)
        if signals:
            kind=signals[0].split('/')[0]
            brief=('Understeer correction' if kind=='corner_limit_1kmh' and grip_source=='understeer_lift' else
                   'Measured yaw response' if kind.startswith('Rsp') else
                   {'limit_grip':'Full-lock front slip','tested_grip':'Trial load achieved','outside_grip':'Front slip, rotation shortfall','rear_grip':'Rear rotation, upward only',
                    'grip':'Cornering load','saturated':'Front tyre saturation',
                    'Trc':'Clean acceleration','Brk':'Measured deceleration',
                    'brake_straight':'Straight-line braking','brake_loaded':'Corner braking',
                    'ratio':'Stable gear / speed','power':'Full-throttle sample'}.get(kind,'Updated estimate'))
        elif not entry['changes']:brief='Evidence retained'
        elif 'reasons' not in entry:brief='Historical estimate'
        else:brief='Derived estimate'
        brief = _change_reason(brief, old, new)
        lines.insert(0, f'{brief}: {_reading(old,unit)} → {_reading(new,unit)}.')
        comparison = _measurement_comparison(title, unit, old, signals, samples)
        if comparison:
            lines.insert(1, comparison)
        yield (where,title,change,brief,header+'\n'+'\n'.join(lines))


def history_file(folder, revision):
    return Path(folder)/'learning_history'/f'{revision:08d}.json'


def begin_history_session(folder, session):
    """Clear change records once per driving session, under the vehicle writer lock."""
    if not session:
        return
    marker=Path(folder)/'learning_history'/'session.json'
    try:
        if json.loads(marker.read_bytes()).get('session')==session:
            return
    except (OSError,ValueError,AttributeError):
        pass
    for path in marker.parent.glob('*.json'):
        if path.stem.isdecimal():
            path.unlink()
    from .v5_vehicle import atomic_json
    atomic_json(marker,{'session':session})


class HistoryRetention:
    """Read retained weights once, then expire only the oldest necessary files."""
    def __init__(self):
        self.rows=None
        self.total=0
        self.revision=None
        self.expired=deque()

    def retain(self, folder, entry, limit=HISTORY_WINDOW_LIMIT):
        revision=entry['revision']
        if self.rows is None or (self.revision is not None and revision not in
                                 (self.revision,self.revision+1)):
            self.rows=deque()
            self.total=0
            for path in sorted((Path(folder)/'learning_history').glob('*.json')):
                if not path.stem.isdecimal() or int(path.stem)>=revision:
                    continue
                try:
                    weight=max(1,int(json.loads(path.read_bytes()).get('windows',1)))
                except (OSError,ValueError,TypeError):
                    weight=1
                self.rows.append((int(path.stem),weight))
                self.total+=weight
        if self.rows and self.rows[-1][0]==revision:
            self.total-=self.rows.pop()[1]
        weight=max(1,int(entry.get('windows',1)))
        self.rows.append((revision,weight))
        self.total+=weight
        self.revision=revision
        while len(self.rows)>1 and self.total-self.rows[0][1]>=limit:
            old,weight=self.rows.popleft()
            self.total-=weight
            self.expired.append(old)
        for _ in range(len(self.expired)):
            old=self.expired.popleft()
            try:
                history_file(folder,old).unlink(missing_ok=True)
            except OSError:
                self.expired.append(old)


def prune_history(folder, revision, window_limit=HISTORY_WINDOW_LIMIT):
    """Retain complete recent revisions covering the configured window limit.

    Called under the vehicle writer lock after committing the current profile.
    Zero-window events count as one so idle laps cannot grow history forever.
    """
    directory=Path(folder)/'learning_history'
    retained=0
    removed=0
    for path in sorted(directory.glob('*.json'),reverse=True):
        if not path.stem.isdigit() or int(path.stem)>revision:
            continue
        if retained>=window_limit:
            try:
                path.unlink(missing_ok=True)
                removed+=1
            except OSError:
                # A reader may hold the file on Windows. Retry at the next
                # save without invalidating the profile already committed.
                pass
            continue
        try:
            entry=json.loads(path.read_bytes())
            retained+=max(1,int(entry.get('windows',1)))
        except (OSError,ValueError,TypeError):
            retained+=1
    return removed


def read_history(folder, revision, count):
    """Page backwards through committed revisions. Old profiles may predate history."""
    directory = Path(folder)/'learning_history'
    entries = []
    if not directory.is_dir():
        return entries, False
    for path in sorted(directory.glob('*.json'), reverse=True):
        if not path.stem.isdecimal():continue
        number = int(path.stem)
        if number > revision:continue
        try:
            entry = clean_response_data(json.loads(path.read_bytes()))
            if entry['revision'] != number or not isinstance(entry['changes'], list):
                continue
        except (OSError, ValueError, TypeError, KeyError):
            continue
        if entry.get('event')!='lap_no_changes' and not entry.get('grip_trial_failure') and not entry.get('grip_curve_locked') and not any(
                significant_change(row[2],row[3]) for row in entry['changes']):continue
        if len(entries) == count:
            return entries, True
        entries.append(entry)
    return entries, False
