from pathlib import Path
import os
import sys

APP=Path(os.environ.get('APEX_TEST_APP',Path(__file__).resolve().parents[1])).resolve()
sys.path.insert(0,str(APP))
