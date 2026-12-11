from tests.support import APP
import sys
import unittest
sys.path.insert(0,str(APP/'tools'))
from audit_release import audit_entries

class AuditTests(unittest.TestCase):
    def test_data_and_runtime_not_allowed_in_source(self):
        for name in ('data/settings.json','data-location.txt','.runtime/python.exe','apex_ai/private.csv'):
            self.assertFalse(audit_entries([(name,b'')],'source')['passed'],name)

    def test_credentials_and_explicit_private_tokens(self):
        secret=('sk-'+('a'*30)).encode()
        self.assertFalse(audit_entries([('apex_ai/example.py',secret)],'source')['passed'])
        self.assertFalse(audit_entries([('README.md',b'private-test-token')],'source',['private-test-token'])['passed'])

    def test_runtime_allowed_only_in_installer(self):
        entry=[('.runtime/bundled-python/python.exe',b'binary')]
        self.assertTrue(audit_entries(entry,'installer')['passed'])
        self.assertFalse(audit_entries(entry,'source')['passed'])

    def test_path_traversal_fails(self):
        self.assertFalse(audit_entries([('../outside',b'')],'installer')['passed'])

if __name__=='__main__':unittest.main()
