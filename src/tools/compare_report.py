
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
import itertools
import sys
import numpy as np

def report(prefix):
    with open(prefix+'.compare.csv',newline='') as f:
        rows=list(csv.DictReader(f))
    x=np.array([[float(r[k] or 'nan') for k in ('stamp','yolo_mm','cv_mm')] for r in rows])
    t,y,c=x.T
    t=t-t[0]
    valid=np.isfinite(y)
    other=np.isfinite(c)
    track=np.array([r['status']!='rail_missing' for r in rows])
    for label,mask in [('all',track|~track),('track',track)]:
        print(label,len(y[mask]),'both',sum(mask&valid&other),'YOLO only',sum(mask&valid&~other),
              'CV only',sum(mask&~valid&other),'neither',sum(mask&~valid&~other))
    print('absolute difference mm P50/P95/max',np.nanpercentile(abs(y-c),[50,95,100]))
    for label,mask in [('YOLO',valid),('CV',other),('any',valid|other)]:
        spans=[list(g) for failed,g in itertools.groupby(range(len(y)),lambda j:bool(track[j] and not mask[j])) if failed]
        print(label,'gaps',len(spans),'longest',max(map(len,spans),default=0))
    for ident,idx in itertools.groupby(range(len(t)),lambda i:int(t[i]//5)):
        idx=list(idx)
        print(ident*5,'s: n/YOLO/CV/track/motion range',len(idx),sum(valid[idx]),sum(other[idx]),sum(track[idx]),
              np.nanpercentile(c[idx],[0,100]).round(1) if any(other[idx]) else '-')

if __name__=='__main__':
    report(sys.argv[1])
