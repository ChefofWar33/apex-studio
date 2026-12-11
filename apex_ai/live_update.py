"""Explicit, versioned live updates for compatible driving and learning logic.

Stage with the CLI after editing. Structural changes require a normal restart.
No source polling or imports run on the telemetry/control thread.
"""
from __future__ import annotations
import argparse,ast,copy,hashlib,importlib,importlib.abc,importlib.util,json,sys,threading,time,types
from pathlib import Path
from collections import deque
from .paths import DATA
from .v5_vehicle import atomic_json,utc_now

SOURCE=Path(__file__).parent
HOT={'v5_mini_speed_learning','v5_control','v5_steering','v5_braking','v5_traction','v5_shift','v5_grip',
     'v5_online_limits','v5_sequence_speed','v5_powertrain_discovery','v5_trajectory',
     'v5_grip_stage','v5_drive_worker','v5_vehicle','v5_grip_observation','v5_grip_validation'}
PROTECTED={'__init__','__new__','_run','_send','close','_complete_record_lap','_apply_live_update','_rollback_live_update','controls','runtime_state','activate_live_update','rollback_live_update','live_case','_invalidate_live_lap','atomic_json','writer_lock','read_limits','utc_now','vehicle_key','vehicle_dir'}
SKIP={'_control_state','_thread','_executor','queue','_updates','_active_profile','_live_stack'}


def sources(root=SOURCE):
    return {str(p.relative_to(root)).replace('\\','/'):p.read_text(encoding='utf-8-sig')
            for p in root.rglob('*.py') if '__pycache__' not in p.parts}


def digest(files):
    return hashlib.sha256(json.dumps(files,sort_keys=True).encode()).hexdigest()[:16]


def structural(node):
    node=copy.deepcopy(node)
    for child in ast.walk(node):
        if isinstance(child,(ast.FunctionDef,ast.AsyncFunctionDef)):
            if child.name not in PROTECTED:child.body=[ast.Pass()]
    return ast.dump(node,include_attributes=False)


def compatible(before,after):
    """Existing function bodies/class gains may change; state schemas may not."""
    changed=[]
    if before.keys()!=after.keys():raise ValueError('Restart required: package files were added or removed')
    for path,old in before.items():
        new=after[path]
        if old==new:continue
        name=path.removesuffix('.py').replace('/','.')
        if name not in HOT:raise ValueError(f'Restart required: {path} is outside live driving logic')
        a,b=ast.parse(old),ast.parse(new)
        if len(a.body)!=len(b.body):raise ValueError(f'Restart required: module structure changed in {path}')
        for left,right in zip(a.body,b.body):
            if structural(left)==structural(right):continue
            # Literal module/class gains are compatible unless captured in init.
            if isinstance(left,(ast.Assign,ast.AnnAssign)) and type(left) is type(right):
                try:
                    ast.literal_eval(left.value);ast.literal_eval(right.value)
                    l=copy.deepcopy(left);r=copy.deepcopy(right);l.value=r.value=ast.Constant(None)
                    if ast.dump(l)!=ast.dump(r):raise ValueError()
                    names={n.id for n in ast.walk(left) if isinstance(n,ast.Name) and isinstance(n.ctx,ast.Store)}
                    if any(n.id in names for c in ast.walk(a) if isinstance(c,ast.FunctionDef) and c.name in PROTECTED
                           for n in ast.walk(c) if isinstance(n,ast.Name)):raise ValueError()
                    continue
                except (ValueError,TypeError):pass
            # Class bodies include gain attributes: compare them independently.
            if isinstance(left,ast.ClassDef) and isinstance(right,ast.ClassDef):
                la=copy.deepcopy(left);rb=copy.deepcopy(right)
                for c in (la,rb):
                    for item in c.body:
                        if isinstance(item,(ast.Assign,ast.AnnAssign)):
                            try:
                                ast.literal_eval(item.value)
                                names={n.id for n in ast.walk(item) if isinstance(n,ast.Name) and isinstance(n.ctx,ast.Store)}
                                captured=any(n.attr in names for method in c.body if isinstance(method,ast.FunctionDef)
                                    and method.name in PROTECTED for n in ast.walk(method) if isinstance(n,ast.Attribute))
                                if not captured and not c.decorator_list:item.value=ast.Constant(None)
                            except (ValueError,TypeError):pass
                if structural(la)==structural(rb):continue
            raise ValueError(f'Restart required: signatures, constructors or module state changed in {path}')
        # Reject new instance attributes even if added outside the constructor.
        def attributes(tree):
            return {(c.name,n.attr) for c in ast.walk(tree) if isinstance(c,ast.ClassDef)
                    for n in ast.walk(c) if isinstance(n,ast.Attribute) and isinstance(n.value,ast.Name) and n.value.id=='self'}
        if attributes(b)-attributes(a):raise ValueError(f'Restart required: new runtime state in {path}')
        changed.append(name)
    return changed


class AliasLoader(importlib.abc.Loader):
    def __init__(self,original):self.original=original
    def create_module(self,spec):return None
    def exec_module(self,module):
        original=importlib.import_module(self.original)
        reserved={k:module.__dict__[k] for k in ('__name__','__spec__','__loader__','__package__')}
        module.__dict__.update(original.__dict__);module.__dict__.update(reserved)


class VersionAliases(importlib.abc.MetaPathFinder):
    def find_spec(self,fullname,path=None,target=None):
        if not fullname.startswith('_apex_live_') or '.' not in fullname:return None
        relative=fullname.split('.',1)[1]
        if relative in HOT:return None
        original=importlib.util.find_spec('apex_ai.'+relative)
        if original is None:return None
        return importlib.util.spec_from_loader(fullname,AliasLoader('apex_ai.'+relative),
                                              is_package=original.submodule_search_locations is not None)


class Version:
    def __init__(self,folder,files,changed):
        self.version=digest(files);self.files=files;self.changed=changed
        self.package='_apex_live_'+self.version
        root=folder/'apex_ai'
        package=types.ModuleType(self.package);package.__path__=[str(root)];package.__package__=self.package
        sys.modules[self.package]=package
        if not any(isinstance(f,VersionAliases) for f in sys.meta_path):sys.meta_path.insert(0,VersionAliases())
        self.modules={name:importlib.import_module(self.package+'.'+name) for name in HOT}

    def target(self,cls):
        relative=cls.__module__.split('.',1)[-1]
        if relative not in HOT:return cls
        return getattr(self.modules[relative],cls.__name__,cls)


def migrate_runtime(root,version,*,skip=()):
    """Change code ownership at the owning thread's boundary; keep live state."""
    undo=[];seen=set()
    def visit(obj):
        if id(obj) in seen:return
        seen.add(id(obj))
        if isinstance(obj,(tuple,list,deque)):
            for value in obj:visit(value)
            return
        if isinstance(obj,dict):
            for value in list(obj.values()):
                if not isinstance(value,(str,int,float,bool,type(None))):visit(value)
            return
        cls=type(obj);relative=cls.__module__.split('.',1)[-1]
        if relative not in HOT or not hasattr(obj,'__dict__'):return
        target=version.target(cls) if version else getattr(importlib.import_module('apex_ai.'+relative),cls.__name__)
        if target is not cls:
            obj.__class__=target;undo.append((obj,cls))
        for name,value in list(obj.__dict__.items()):
            if name not in skip:visit(value)
    try:visit(root)
    except Exception:
        restore_runtime(undo);raise
    return undo


def restore_runtime(undo):
    for obj,cls in reversed(undo):obj.__class__=cls


def stage_update(session,*,source=SOURCE):
    session=Path(session).resolve()
    if not (session/'live_code'/'baseline.json').exists():
        raise ValueError('This drive predates the live updater; install it with one normal restart first')
    files=sources(source)
    baseline=json.loads((session/'live_code'/'baseline.json').read_bytes())
    changed=compatible(baseline['files'],files)
    if not changed:raise ValueError('No compatible code changes to apply')
    version=digest(files);folder=DATA/'live_updates'/version
    for name,text in files.items():
        path=folder/'apex_ai'/name;path.parent.mkdir(parents=True,exist_ok=True)
        if path.exists() and path.read_text(encoding='utf8')!=text:raise ValueError('Immutable update bundle was changed')
        if not path.exists():path.write_text(text,encoding='utf8')
    import uuid
    request=dict(version=version,folder=str(folder),changed=changed,created=utc_now(),request_id=uuid.uuid4().hex)
    atomic_json(session/'live_update_request.json',request)
    return request


class LiveUpdates:
    def __init__(self,session):
        self.session=Path(session);self.baseline=sources();self.initial=digest(self.baseline)
        self.active=None;self.previous=None;self.ready=None;self.loading=False
        self.request=None;self.last_poll=0.;self.state='Ready';self.error=None;self.validation_case=None
        atomic_json(self.session/'live_code'/self.initial/'source.json',dict(version=self.initial,files=self.baseline))
        atomic_json(self.session/'live_code'/'baseline.json',dict(version=self.initial,files=self.baseline))

    def poll(self):
        if time.monotonic()-self.last_poll<1.:return
        self.last_poll=time.monotonic()
        path=self.session/'live_update_request.json'
        if not path.exists() or self.loading:return
        try:request=json.loads(path.read_bytes())
        except (OSError,ValueError):return
        if request.get('request_id')==self.request:return
        self.request=request.get('request_id');self.loading=True;self.state='Validating update';self.error=None
        def build():
            try:
                import re
                if not re.fullmatch('[0-9a-f]{16}',str(request.get('version',''))):raise ValueError('Invalid code version')
                folder=Path(request['folder']).resolve()
                if folder!=(DATA/'live_updates'/request['version']).resolve():raise ValueError('Update must be a staged workspace bundle')
                files=sources(folder/'apex_ai')
                if digest(files)!=request['version']:raise ValueError('Update bundle hash mismatch')
                changed=compatible(self.baseline,files)
                candidate=Version(folder,files,changed)
                case=self.validation_case
                if case is None:raise ValueError('No telemetry for validation; stage again while driving')
                if case:
                    controller,shifter,frame,route,fix,profile,tune,now=case
                    cloned=copy.deepcopy(controller);migrate_runtime(cloned,candidate)
                    shift=copy.deepcopy(shifter);migrate_runtime(shift,candidate)
                    cloned.speed.prepare_envelope(route,profile['values'],tune)
                    decision=cloned.step(frame,route,fix,profile['values'],tune,now)
                    import math
                    if not all(math.isfinite(v) for v in (decision.steer,decision.throttle,decision.brake)):
                        raise ValueError('Candidate produced non-finite controls')
                    if not -1<=decision.steer<=1 or not 0<=decision.throttle<=1 or not 0<=decision.brake<=1:
                        raise ValueError('Candidate produced out-of-range controls')
                    if decision.throttle and decision.brake:raise ValueError('Candidate requested throttle and brake together')
                    gear=shift.step(now,frame,profile,decision.throttle,decision.brake,fix.curvature,
                                    decision.heading_error_rad,cloned.speed.plan_floor,learn=False)
                    if gear.up and gear.down:raise ValueError('Candidate requested both shift directions')
                self.ready=candidate;self.state='Validated; waiting for next lap boundary'
            except Exception as exc:self.ready=None;self.error=str(exc);self.state='Rejected; current code retained'
            finally:self.loading=False
        threading.Thread(target=build,name='APEX-Live-Code-Validation',daemon=True).start()

    def applied(self,candidate):
        self.previous=self.active;self.active=candidate;self.ready=None;self.baseline=candidate.files
        self.state='Live update active';self.error=None
        atomic_json(self.session/'live_code'/candidate.version/'source.json',dict(version=candidate.version,files=self.baseline))
        atomic_json(self.session/'live_code'/'baseline.json',dict(version=candidate.version,files=self.baseline))
        self.event('applied',candidate.version)

    def event(self,kind,version,error=None):
        with (self.session/'live_update_events.jsonl').open('a',encoding='utf8') as stream:
            stream.write(json.dumps(dict(utc=utc_now(),kind=kind,version=version,error=error))+'\n')

    def status(self):
        return dict(version=self.active.version if self.active else self.initial,state=self.state,error=self.error,
                    pending=self.ready.version if self.ready else None)


def fallback_control(worker,controller,shifter,runtime,frame,route,fix,profile,tune,now,error):
    worker.rollback_live_update(error)
    previous=runtime.previous_state[1]
    migrate_runtime(controller,previous);migrate_runtime(shifter,previous)
    controller.reset();shifter.reset()
    controller.speed.prepare_envelope(route,profile['values'],tune)
    return previous


def main():
    parser=argparse.ArgumentParser(description='Stage compatible Apex driving/learning source changes')
    parser.add_argument('action',choices=['stage']);parser.add_argument('--session',required=True)
    args=parser.parse_args()
    print(json.dumps(stage_update(args.session),indent=2))


if __name__=='__main__':main()
