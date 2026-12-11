"""Keep the README button on the newest published Windows installer, including alphas.

Only --write modifies GitHub. No software is built, uploaded, or published here.
"""
import argparse
import base64
from datetime import datetime
import fnmatch
import json
import os
import re
from urllib.parse import quote
from urllib.request import Request, urlopen

START='<!-- installer-download:start -->'
END='<!-- installer-download:end -->'
BADGE='https://img.shields.io/badge/Download_Installer-Windows_x64-2ea44f?style=for-the-badge'


def release_url(value, repository, suffix):
    prefix=f'https://github.com/{repository}/releases/{suffix}/'
    return isinstance(value,str) and value.startswith(prefix) and not re.search(r'[\s<>]',value)


def newest_installer(releases, repository):
    choices=[]
    for release in releases:
        if release.get('draft') or not release.get('published_at'):continue
        if not release_url(release.get('html_url'),repository,'tag'):continue
        try:published=datetime.fromisoformat(release['published_at'].replace('Z','+00:00')).timestamp()
        except (ValueError,TypeError):continue
        for asset in release.get('assets',[]):
            if (asset.get('state')=='uploaded' and asset.get('size',0)>0
                    and fnmatch.fnmatchcase(asset.get('name',''),'Apex-Studio-*-Windows-x64-Installer.zip')
                    and release_url(asset.get('browser_download_url'),repository,'download')):
                choices.append((published,int(release.get('id',0)),int(asset.get('id',0)),release,asset))
    return max(choices,key=lambda row:row[:3])[3:] if choices else None


def update_readme(text, releases, repository):
    if text.count(START)!=1 or text.count(END)!=1 or text.index(START)>text.index(END):
        raise ValueError('README must contain exactly one installer-download block')
    selection=newest_installer(releases,repository)
    if selection:
        release,asset=selection
        block=f'{START}\n[![Download Installer — Windows x64]({BADGE})](<{asset["browser_download_url"]}>)\n\n'
        block+=f'[Release notes and checksums](<{release["html_url"]}>)\n{END}'
    else:
        block=f'{START}\n[View available releases](https://github.com/{repository}/releases)\n{END}'
    return re.sub(re.escape(START)+r'.*?'+re.escape(END),lambda match:block,text,flags=re.DOTALL)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--repo',default=os.environ.get('GITHUB_REPOSITORY'))
    parser.add_argument('--write',action='store_true')
    args=parser.parse_args()
    if not args.repo or not re.fullmatch(r'[A-Za-z0-9_.-]+/[A-Za-z0-9_.-]+',args.repo):
        parser.error('Supply --repo owner/name or GITHUB_REPOSITORY')
    token=os.environ.get('GH_TOKEN','')
    if args.write and not token:parser.error('--write requires GH_TOKEN')
    def api(path,method='GET',body=None):
        headers={'User-Agent':'Apex-Studio-download-link','Accept':'application/vnd.github+json',
                 'X-GitHub-Api-Version':'2022-11-28'}
        if token:headers['Authorization']='Bearer '+token
        if body is not None:headers['Content-Type']='application/json'
        request=Request('https://api.github.com/repos/'+args.repo+path,
                        data=json.dumps(body).encode() if body is not None else None,
                        method=method,headers=headers)
        with urlopen(request,timeout=30) as response:return json.load(response)
    branch=api('')['default_branch']
    releases=[];page=1
    while True:
        batch=api(f'/releases?per_page=100&page={page}');releases.extend(batch)
        if len(batch)<100:break
        page+=1
    original=api('/contents/README.md?ref='+quote(branch,safe=''))
    before=base64.b64decode(original['content']).decode('utf8')
    after=update_readme(before,releases,args.repo)
    if before==after:
        print('Installer button already points to the newest available installer.');return
    if args.write:
        api('/contents/README.md','PUT',dict(message='Update installer download button for the newest release',
            branch=branch,sha=original['sha'],content=base64.b64encode(after.encode()).decode()))
        print('Updated only the README installer-download block.')
    else:
        print('Dry run: README installer-download block would be updated; no files changed.')


if __name__=='__main__':main()
