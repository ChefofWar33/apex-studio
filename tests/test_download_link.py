from pathlib import Path
import sys
import unittest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from update_download_link import START,END,newest_installer,update_readme

REPO='example/apex-studio'


def release(number,*,draft=False,installer=True,prerelease=False,state='uploaded'):
    root=f'https://github.com/{REPO}/releases'
    return dict(id=number,published_at=f'2026-01-{number:02d}T12:00:00Z',draft=draft,
                prerelease=prerelease,html_url=f'{root}/tag/v{number}',assets=[
                    dict(id=number,state=state,size=100,name=f'Apex-Studio-{number}-Windows-x64-Installer.zip',
                         browser_download_url=f'{root}/download/v{number}/installer.zip')
                ] if installer else [])


class DownloadLinkTests(unittest.TestCase):
    def test_newer_alpha_wins_over_stable_regardless_of_api_order(self):
        stable=release(1);alpha=release(2,prerelease=True)
        self.assertEqual(newest_installer([alpha,stable],REPO)[0],alpha)
        self.assertEqual(newest_installer([stable,alpha],REPO)[0],alpha)

    def test_skip_draft_missing_and_incomplete_installers(self):
        ready=release(1)
        self.assertEqual(newest_installer([ready,release(2,draft=True),release(3,installer=False),
                                          release(4,state='uploading')],REPO)[0],ready)

    def test_untrusted_download_host_is_rejected(self):
        bad=release(2);bad['assets'][0]['browser_download_url']='https://example.invalid/installer.zip'
        self.assertEqual(newest_installer([release(1),bad],REPO)[0]['id'],1)

    def test_updates_both_links_preserves_body_and_is_idempotent(self):
        text=f'# Heading\n\n{START}\nold link\n{END}\n\nKeep this body.'
        result=update_readme(text,[release(2)],REPO)
        self.assertTrue(result.startswith('# Heading\n\n'))
        self.assertTrue(result.endswith('\n\nKeep this body.'))
        self.assertIn('/download/v2/installer.zip',result)
        self.assertIn('/tag/v2',result)
        self.assertEqual(update_readme(result,[release(2)],REPO),result)

    def test_deleted_releases_fall_back_to_an_available_release(self):
        text=f'{START}\nold\n{END}'
        newest=update_readme(text,[release(1),release(2)],REPO)
        self.assertIn('/download/v1/',update_readme(newest,[release(1)],REPO))
        self.assertIn('View available releases',update_readme(newest,[],REPO))

    def test_missing_or_duplicate_markers_do_not_modify_readme(self):
        for text in ('No block',START+END+START+END,END+START):
            with self.assertRaises(ValueError):update_readme(text,[release(1)],REPO)


if __name__=='__main__':unittest.main()
