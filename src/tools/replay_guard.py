"""Evaluate each frame independently. No GPIO, drive or camera access."""

# Source layout: support direct scripts and unittest from src/.
import sys as _sys
from pathlib import Path as _Path
_ROOT = _Path(__file__).resolve().parents[2]
_SRC = _ROOT / 'src'
for _p in (str(_SRC / 'control'), str(_SRC / 'hardware'), str(_SRC / 'apps'), str(_SRC / 'tools'), str(_SRC / 'analysis')):
    if str(_p) not in _sys.path:
        _sys.path.insert(0, str(_p))
_v = str(_SRC / 'vision')
if _v not in _sys.path:
    _sys.path.append(_v)
if str(_SRC) not in _sys.path:
    _sys.path.insert(0, str(_SRC))
import csv
from collections import Counter
from pathlib import Path
from types import SimpleNamespace
from control.controller import vision_fault


def replay(prefix):
    counts=Counter()
    first={}
    def number(value):
        return float(value) if value else None
    with open(prefix+'.vision.csv',newline='') as source:
        for row in csv.DictReader(source):
            item=SimpleNamespace(x=number(row['x_mm']),stamp=float(row['read_s']),
                                 status=row['status'],source=row['source'],
                                 velocity=number(row['velocity_mm_s']))
            reason=vision_fault(item,float(row['done_s'])) or 'ok'
            counts[reason]+=1
            first.setdefault(reason,int(row['seq']))
    return dict(counts),first


if __name__=='__main__':
    for name in ('level_capture','hybrid_roll_v2'):
        counts,first=replay(str(Path(__file__).resolve().parents[2] / 'data' / 'fixtures' / name))
        print(name,counts,'first frame per status',first)
