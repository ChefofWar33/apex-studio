"""Read-only allowlist/privacy check for a source tree or release archive.

Findings contain relative file names, never matching secret values. Optional
private tokens are supplied locally and are never written to a report.
"""
from pathlib import Path,PurePosixPath
import argparse
import json
import re
import zipfile

SOURCE_DIRS={'.github','apex_ai','assets','Support','Licences','docs','tools','tests'}
SOURCE_FILES={'.gitignore','.gitattributes','.python-version','README.md','README_FIRST_APEX5.txt',
              'Installer.bat','LICENSE','NOTICE','requirements.txt','requirements-test.txt','CONTRIBUTING.md'}
INSTALL_DIRS={'apex_ai','assets','Support','Licences','docs'}
INSTALL_FILES={'Installer.bat','README_FIRST_APEX5.txt','README.md','LICENSE','NOTICE'}
PRIVATE_NAMES={'data-location.txt','settings.json','current-runtime.json','active_values.json',
               'profile.json','online_limits.json','wheel_slip_calibration.json',
               'mini_sector_speed_learning.json','pedal_speed_corrections.json'}
TEXT_SUFFIXES={'.py','.pyi','.md','.txt','.json','.yml','.yaml','.ps1','.bat','.cfg','.pth','.toml','.ini'}
SECRET=re.compile(rb'(?i)(?:\bsk-(?:proj-)?[a-z0-9_-]{24,}|\bgh[pousr]_[a-z0-9]{24,}|-----BEGIN (?:RSA |EC |OPENSSH )?PRIVATE KEY-----)')
HOME=re.compile(rb'(?i)\b[a-z]:[\\/]users[\\/](?!public[\\/]|default[\\/]|%)[a-z0-9_.-]+[\\/]')

def source_files(root):
    """Explicit public content only; never recurse into runtime or user data."""
    root=Path(root)
    files=[root/name for name in SOURCE_FILES if (root/name).is_file()]
    for name in sorted(SOURCE_DIRS):
        folder=root/name
        if folder.exists():
            files.extend(p for p in folder.rglob('*') if p.is_file()
                         and '__pycache__' not in p.parts and p.suffix not in ('.pyc','.pyo'))
    return sorted(files,key=lambda p:p.relative_to(root).as_posix())

def audit_entries(entries,kind,private_tokens=()):
    issues=[];count=0
    for name,data in entries:
        count+=1;path=PurePosixPath(name);parts=path.parts
        if not parts or path.is_absolute() or '..' in parts or '\\' in name or ':' in name:
            issues.append({'file':name,'issue':'Unsafe archive path'});continue
        runtime=kind=='installer' and len(parts)>2 and parts[0]=='.runtime' and parts[1] in ('bundled-python','bundled-packages')
        allowed=runtime or (parts[0] in (SOURCE_DIRS if kind=='source' else INSTALL_DIRS) if len(parts)>1
                            else name in (SOURCE_FILES if kind=='source' else INSTALL_FILES))
        if not allowed:issues.append({'file':name,'issue':'File outside the release allowlist'})
        if not runtime and (path.name in PRIVATE_NAMES or path.suffix.lower() in ('.csv','.jsonl','.npz','.pt','.lnk','.partial','.pem','.key','.pfx','.p12')):
            issues.append({'file':name,'issue':'Private/generated data file'})
        if kind=='source' and path.suffix.lower() in ('.exe','.dll','.pyd','.zip','.pyc'):
            issues.append({'file':name,'issue':'Binary/runtime file in source release'})
        lower=data.lower()
        for token in private_tokens:
            if token and token.encode('utf8').lower() in lower:
                issues.append({'file':name,'issue':'Local private token found'});break
        if path.suffix.lower() in TEXT_SUFFIXES or path.name in ('LICENSE','NOTICE'):
            if SECRET.search(data):issues.append({'file':name,'issue':'Credential/private-key pattern'})
            if not runtime and HOME.search(data):issues.append({'file':name,'issue':'Personal Windows home path'})
    return {'kind':kind,'files':count,'issues':issues,'passed':not issues}

def audit(path,kind='source',private_tokens=()):
    path=Path(path)
    if path.is_file():
        with zipfile.ZipFile(path) as archive:
            files=[n for n in archive.namelist() if not n.endswith('/')]
            # Release ZIPs contain one enclosing folder.
            prefixes={PurePosixPath(n).parts[0] for n in files}
            strip=len(prefixes)==1 and all(len(PurePosixPath(n).parts)>1 for n in files)
            return audit_entries(((n.split('/',1)[1] if strip else n,archive.read(n)) for n in files),kind,private_tokens)
    files=source_files(path)
    result=audit_entries(((p.relative_to(path).as_posix(),p.read_bytes()) for p in files),kind,private_tokens)
    # Fail on unexpected first-party files, including ignored private data.
    permitted_generated={'.git','.venv','.runtime','__pycache__','dist','build','.pytest_cache'}
    for p in path.iterdir():
        if p.name not in SOURCE_DIRS|SOURCE_FILES|permitted_generated:
            result['issues'].append({'file':p.name,'issue':'Unexpected source-root entry'})
    result['passed']=not result['issues'];return result

def main():
    parser=argparse.ArgumentParser();parser.add_argument('path',type=Path)
    parser.add_argument('--kind',choices=('source','installer'),default='source')
    parser.add_argument('--private-token',action='append',default=[])
    parser.add_argument('--report',type=Path);args=parser.parse_args()
    result=audit(args.path,args.kind,args.private_token)
    if args.report:args.report.write_text(json.dumps(result,indent=2),encoding='utf8')
    print(json.dumps(result,indent=2));raise SystemExit(0 if result['passed'] else 1)

if __name__=='__main__':main()
