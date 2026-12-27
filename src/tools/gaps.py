"""Summarize detection gaps without inventing ball positions in invalid frames."""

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
from itertools import groupby
from collections import Counter
from pathlib import Path
import sys


def summarize(prefix):
    with open(prefix+'.vision.csv',newline='') as src:
        rows=list(csv.DictReader(src))
    def ok(i):
        return rows[i]['status']=='ok'
    def t(i):
        return float(rows[i]['read_s'])
    def x(i):
        return float(rows[i]['x_mm'])
    misses=[]
    for valid,group in groupby(range(len(rows)),ok):
        ids=list(group)
        if valid:
            continue
        before=ids[0]-1
        after=ids[-1]+1
        bounded=before>=0 and after<len(rows)
        duration=round((t(after)-t(before))*1000,1) if bounded else None
        misses.append([round(t(ids[0])-t(0),3),rows[ids[0]]['seq'],len(ids),duration,
                       round(x(before),2) if before>=0 else None,
                       round(x(after),2) if after<len(rows) else None,
                       ' '.join(f'{k}={v}' for k,v in Counter(rows[i]['status'] for i in ids).items())])
    with open(prefix+'.gaps.csv','w',newline='') as out:
        w=csv.writer(out)
        w.writerow(['t_s','seq','invalid_frames','between_valid_ms','before_mm','after_mm','reason'])
        w.writerows(misses)
    valid=[i for i in range(len(rows)) if ok(i)]
    print(len(rows),'processed',len(valid),'valid',len(misses),'gaps')
    if valid:
        print('x min/max',round(min(x(i) for i in valid),2),round(max(x(i) for i in valid),2))
    for m in sorted(misses,key=lambda v:-v[2])[:15]:
        print(*m)


if __name__=='__main__':
    summarize(sys.argv[1])
