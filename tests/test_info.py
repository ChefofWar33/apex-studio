from tests.support import APP
import re
import unittest
from apex_ai.info import TEXT,sections,markdown
from apex_ai.version import VERSION

class InfoTests(unittest.TestCase):
    def test_all_reviewed_sections_exist(self):
        self.assertEqual(len(sections()),16)
        self.assertTrue(sections()[0][0].endswith('Purpose'))
        self.assertTrue(sections()[-1][0].endswith('Default keys'))

    def test_sentence_length_style_check(self):
        for _,body in sections():
            for sentence in re.split(r'(?<=[.!?])\s+',body):
                words=re.findall(r"\S+",sentence)
                self.assertLessEqual(len(words),25,sentence)

    def test_guide_matches_info(self):
        self.assertEqual((APP/'docs'/'USER_GUIDE.md').read_text(encoding='utf8'),markdown())

    def test_alpha_version_and_docs(self):
        self.assertIn('alpha',VERSION)
        for name in ('README.md','README_FIRST_APEX5.txt','Support/Install Apex Studio.ps1','Support/Check Runtime.py'):
            self.assertIn(VERSION,(APP/name).read_text(encoding='utf8'))

    def test_license_and_notices(self):
        self.assertIn('PolyForm Noncommercial',(APP/'LICENSE').read_text(encoding='utf8'))
        self.assertIn('Required Notice:',(APP/'NOTICE').read_text(encoding='utf8'))

if __name__=='__main__':unittest.main()
