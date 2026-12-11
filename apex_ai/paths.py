"""APEX AI 5.0 authoritative application directories."""
from pathlib import Path
ROOT=Path(__file__).resolve().parent.parent
_location=ROOT/'data-location.txt'
DATA=Path(_location.read_text(encoding='utf-8-sig').strip()) if _location.is_file() else ROOT/'data'
RUNS=DATA/'sessions'
CONFIG=DATA/'settings.json'
def ensure_dirs():
    for path in (DATA,RUNS,DATA/'laps',DATA/'vehicles'):
        path.mkdir(parents=True,exist_ok=True)
