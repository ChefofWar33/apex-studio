"""Build local, allowlisted alpha ZIPs. This tool never publishes anything."""
from pathlib import Path
import argparse
import ast
import hashlib
import importlib.metadata
import json
import subprocess
import sys
import zipfile

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(Path(__file__).resolve().parent))
from audit_release import source_files,audit_entries,INSTALL_DIRS,INSTALL_FILES

def version():
    tree=ast.parse((ROOT/'apex_ai'/'version.py').read_text(encoding='utf8'))
    return next(ast.literal_eval(node.value) for node in tree.body if isinstance(node,ast.Assign)
                and any(isinstance(t,ast.Name) and t.id=='VERSION' for t in node.targets))

def runtime_files(root):
    root=Path(root)
    for required in ('bundled-python/python.exe','bundled-python/pythonw.exe',
                     'bundled-python/LICENSE.txt','bundled-packages/numpy','bundled-packages/scipy','bundled-packages/vgamepad'):
        if not (root/required).exists():raise ValueError('Incomplete runtime cache: '+required)
    expected={'numpy':'2.5.4','scipy':'1.18.1','vgamepad':'0.2.0'}
    found={d.metadata['Name'].lower():d.version for d in importlib.metadata.distributions(path=[str(root/'bundled-packages')])}
    if found!=expected:raise ValueError('Runtime packages do not match pinned requirements')
    probe=subprocess.run([str(root/'bundled-python'/'python.exe'),'-I','-B','-S','-c',
        'import json,sys;print(json.dumps({"python":list(sys.version_info[:3]),"bits":64 if sys.maxsize>2**32 else 32}))'],
        check=True,capture_output=True,text=True)
    details=json.loads(probe.stdout)
    if details['python'][:2]!=[3,12] or details['bits']!=64:raise ValueError('Python 3.12 x64 is required')
    files=[]
    for name in ('bundled-python','bundled-packages'):
        for file in (root/name).rglob('*'):
            if file.is_file() and '__pycache__' not in file.parts and file.suffix not in ('.pyc','.pyo'):
                if file.is_symlink():raise ValueError('Runtime cache cannot contain symbolic links')
                files.append(('.runtime/'+file.relative_to(root).as_posix(),file))
    return sorted(files),dict(python='.'.join(map(str,details['python'])),architecture='x64',packages=found)

def write_zip(path,prefix,files):
    manifest={}
    with zipfile.ZipFile(path,'x',compression=zipfile.ZIP_DEFLATED,compresslevel=6) as archive:
        for name,file in sorted(files):
            data=file.read_bytes();entry=zipfile.ZipInfo(prefix+'/'+name,date_time=(2026,1,1,0,0,0))
            entry.compress_type=zipfile.ZIP_DEFLATED;entry.external_attr=0o100644<<16
            archive.writestr(entry,data);manifest[name]=hashlib.sha256(data).hexdigest()
    return manifest

def main():
    parser=argparse.ArgumentParser();parser.add_argument('--runtime-root',required=True,type=Path)
    parser.add_argument('--output',type=Path,default=ROOT/'dist');parser.add_argument('--private-token',action='append',default=[])
    args=parser.parse_args();output=args.output.resolve();output.mkdir(parents=True,exist_ok=True)
    tag=version();prefix='Apex-Studio-'+tag
    source=[(p.relative_to(ROOT).as_posix(),p) for p in source_files(ROOT)]
    for name,p in source:
        if p.is_symlink():raise ValueError('Source cannot contain symbolic links')
    runtime,details=runtime_files(args.runtime_root)
    installed=[(n,p) for n,p in source if n.split('/')[0] in INSTALL_DIRS or n in INSTALL_FILES]+runtime
    scans={}
    for kind,files in (('source',source),('installer',installed)):
        scans[kind]=audit_entries(((n,p.read_bytes()) for n,p in files),kind,args.private_token)
        if not scans[kind]['passed']:raise ValueError(json.dumps(scans[kind]))
    archive_names={'source':prefix+'-Source.zip','installer':prefix+'-Windows-x64-Installer.zip'}
    if any((output/name).exists() for name in (*archive_names.values(),'release-manifest.json','SHA256SUMS.txt')):
        raise ValueError('Release outputs already exist; use a new empty output directory')
    manifests={kind:write_zip(output/name,prefix+('-Source' if kind=='source' else ''),source if kind=='source' else installed)
               for kind,name in archive_names.items()}
    report=dict(version=tag,runtime=details,archives=archive_names,files=manifests,privacy=scans)
    manifest_file=output/'release-manifest.json';manifest_file.write_text(json.dumps(report,indent=2,sort_keys=True),encoding='utf8')
    checksum=[]
    for name in (*archive_names.values(),'release-manifest.json'):
        checksum.append(hashlib.sha256((output/name).read_bytes()).hexdigest()+'  '+name)
    (output/'SHA256SUMS.txt').write_text('\n'.join(checksum)+'\n',encoding='ascii')
    print(json.dumps(dict(version=tag,archives=archive_names,source_files=len(source),installer_files=len(installed),privacy='passed')))

if __name__=='__main__':main()
