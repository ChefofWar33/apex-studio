"""Generate the guide from the same text used by the Info tab."""
from pathlib import Path
import argparse
import sys

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from apex_ai.info import markdown

def main():
    parser=argparse.ArgumentParser();parser.add_argument('--check',action='store_true');args=parser.parse_args()
    target=ROOT/'docs'/'USER_GUIDE.md';content=markdown()
    if args.check:
        if not target.exists() or target.read_text(encoding='utf8')!=content:
            raise SystemExit('User guide differs from the Info tab. Run tools/export_guide.py.')
        print('Info tab and user guide match.')
    else:
        target.parent.mkdir(parents=True,exist_ok=True);target.write_text(content,encoding='utf8')
        print('Updated docs/USER_GUIDE.md.')

if __name__=='__main__':main()
