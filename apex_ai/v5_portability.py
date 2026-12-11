"""APEX 5 vehicle model and telemetry log transfers.

Archives are checksummed and imports are path-validated and transactionally
staged. No permanent 'legacy', restore_N or duplicated backup tree is made.
"""
from __future__ import annotations
from datetime import datetime,timezone
from pathlib import Path,PurePosixPath
import hashlib,json,os,shutil,tempfile,zipfile
from .paths import DATA
from .v5_profile_compat import physics_profile

SCHEMA='APEX5_PORTABLE_V1'
CATEGORIES={'vehicles':('vehicles',),'telemetry':('sessions',)}
EXCLUDE={'STOP.signal','live.json'}
MAX_BYTES=12*1024**3
MAX_FILES=100000


def _sha(f):
    h=hashlib.sha256();n=0
    while chunk:=f.read(1048576):h.update(chunk);n+=len(chunk)
    return h.hexdigest(),n


def _allowed(name,category):
    p=PurePosixPath(name)
    if (not name or name.startswith('/') or ':' in name or '\\' in name or '..' in p.parts or
        len(p.parts)<2 or not any(name.startswith(root+'/') for root in CATEGORIES[category]) or p.name in EXCLUDE):
        raise ValueError('Unsafe portable file path: '+name)
    if p.suffix.lower() not in ('.json','.jsonl','.csv','.pt','.gz','.npz','.log','.md'):
        raise ValueError('Unsupported file type: '+name)
    return p


def _files(category,ids=None):
    roots=CATEGORIES[category];found=[]
    for directory in roots:
        root=DATA/directory
        if not root.exists():continue
        for p in root.rglob('*'):
            if category=='vehicles' and p.suffix.lower()=='.pt':continue
            if p.is_file() and not p.is_symlink() and p.name not in EXCLUDE:
                rel=p.relative_to(DATA).as_posix()
                try:_allowed(rel,category)
                except ValueError:continue
                if ids is not None and p.relative_to(root).parts[0] not in ids:continue
                found.append(p)
    return sorted(found)


def _payload(stream,category,name):
    filename=PurePosixPath(name).name
    if category!='vehicles' or filename not in ('profile.json','training_history.jsonl'):
        yield from iter(lambda:stream.read(1048576),b'')
        return
    records=(stream.read(),) if filename=='profile.json' else stream
    for original in records:
        if not original.strip():
            yield original
            continue
        row=json.loads(original)
        clean=physics_profile(row)
        if clean is row:
            yield original
        else:
            yield (json.dumps(clean,indent=2 if filename=='profile.json' else None)+'\n').encode('utf8')


def export_bundle(category,destination,selected_ids=None):
    if category not in CATEGORIES:raise ValueError('Unknown category')
    dest=Path(destination)
    if dest.suffix.lower()!='.zip':raise ValueError('Use a .zip destination')
    dest.parent.mkdir(parents=True,exist_ok=True)
    chosen=_files(category,set(selected_ids) if selected_ids is not None else None)
    if not chosen:raise ValueError('No '+category+' data available to export')
    if len(chosen)>MAX_FILES:raise ValueError('Too many files')
    manifest={'format':SCHEMA,'category':category,'created_utc':datetime.now(timezone.utc).isoformat(),'files':[]}
    part=dest.with_name(dest.name+'.part')
    try:
        with zipfile.ZipFile(part,'w',compression=zipfile.ZIP_DEFLATED,compresslevel=4,allowZip64=True) as z:
            total=0
            for path in chosen:
                rel=path.relative_to(DATA).as_posix()
                # Hash the exact bytes written into the archive, rather than
                # hashing and re-reading a possibly changed file separately.
                # This also avoids buffering entire telemetry CSVs in RAM.
                digest=hashlib.sha256();size=0
                with path.open('rb') as source,z.open(rel,'w',force_zip64=True) as archived:
                    for block in _payload(source,category,rel):
                        size+=len(block);total+=len(block)
                        if total>MAX_BYTES:raise ValueError('Export exceeds capacity limit')
                        digest.update(block);archived.write(block)
                manifest['files'].append({'path':rel,'sha256':digest.hexdigest(),'bytes':size})
            z.writestr('manifest.json',json.dumps(manifest,indent=2))
        os.replace(part,dest)
    finally:part.unlink(missing_ok=True)
    return {'file':str(dest),'category':category,'files':len(chosen),'bytes':total}


def import_bundle(category,source,replace=False):
    if category not in CATEGORIES:raise ValueError('Unknown category')
    with zipfile.ZipFile(source) as z:
        info=z.infolist();names=[i.filename for i in info]
        if len(names)!=len(set(names)) or len(names)>MAX_FILES+1 or 'manifest.json' not in names:
            raise ValueError('Invalid or duplicate ZIP members')
        manifest=json.loads(z.read('manifest.json'))
        if manifest.get('format')!=SCHEMA or manifest.get('category')!=category:
            raise ValueError('Archive category or version mismatch')
        files=manifest.get('files')
        if not isinstance(files,list) or not files or len(files)>MAX_FILES:raise ValueError('Invalid manifest')
        total=0;prepared=[];seen=set()
        for rec in files:
            rel=_allowed(rec['path'],category);name=str(rel)
            if name in seen or name not in names:raise ValueError('Invalid archive manifest')
            seen.add(name);member=z.getinfo(name);size=int(rec['bytes']);total+=size
            if (size<0 or total>MAX_BYTES or member.file_size!=size or member.is_dir() or
                (member.external_attr>>16)&0o170000==0o120000):
                raise ValueError('Invalid ZIP member')
            with z.open(member) as f:sha,n=_sha(f)
            if sha!=rec['sha256'] or n!=size:raise ValueError('Corrupt ZIP file: '+name)
            if category=='vehicles' and rel.suffix.lower()=='.pt':continue
            dest=DATA.joinpath(*rel.parts)
            cursor=dest
            while cursor!=cursor.parent:
                if cursor.is_symlink():raise ValueError('Destination symlink: '+name)
                cursor=cursor.parent
            if dest.exists():
                if category=='vehicles' and rel.name in ('profile.json','training_history.jsonl'):
                    digest=hashlib.sha256()
                    with z.open(member) as inp:
                        for block in _payload(inp,category,name):digest.update(block)
                    sha=digest.hexdigest()
                with dest.open('rb') as f:existing,_=_sha(f)
                if existing==sha:continue
                if not replace:raise FileExistsError('Different existing data. Explicit replace required: '+name)
            prepared.append((name,dest))
        if seen!=set(names)-{'manifest.json'}:raise ValueError('ZIP has undeclared files')
        installed=[];originals=[];temp_files=[]
        try:
            for name,dest in prepared:
                dest.parent.mkdir(parents=True,exist_ok=True)
                fd,tmp=tempfile.mkstemp(prefix='.apex5_import_',dir=dest.parent)
                temp_files.append(Path(tmp))
                with os.fdopen(fd,'wb') as f,z.open(name) as inp:
                    for block in _payload(inp,category,name):f.write(block)
                backup=None
                if dest.exists():
                    fd,old=tempfile.mkstemp(prefix='.apex5_rollback_',dir=dest.parent);os.close(fd)
                    backup=Path(old);shutil.copy2(dest,backup);temp_files.append(backup)
                originals.append((dest,backup))
                os.replace(tmp,dest);installed.append(dest)
            return {'category':category,'added_or_replaced':len(installed),'archive':str(source)}
        except BaseException:
            for dest,backup in reversed(originals):
                if backup and backup.exists():os.replace(backup,dest)
                else:dest.unlink(missing_ok=True)
            raise
        finally:
            for path in temp_files:path.unlink(missing_ok=True)
