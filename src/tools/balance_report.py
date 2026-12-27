"""Measure center dwell on the closed-loop interval, excluding homing and release."""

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
import json
import math
from pathlib import Path


def score(rows):
    first=prev=None
    best=0.
    seen=measured=inside=breaks=0
    errors=[]
    for row in rows:
        seen+=1
        ts=float(row['read_s'])
        seq=int(row['seq'])
        if prev and (seq!=prev[0]+1 or not 0<ts-prev[1]<=.095):
            breaks+=1
            first=None
        prev=seq,ts
        if (row['status']!='ok' or row['source'] not in ('cv','both','yolo') or
                not row['x_mm'] or not 0<=float(row['age_ms'])<=95 or
                not math.isfinite(float(row['x_mm'])) or not math.isfinite(ts)):
            first=None
            continue
        measured+=1
        x=float(row['x_mm'])
        errors.append(x)
        if abs(x)>5:
            first=None
            continue
        inside+=1
        if first is None:
            first=ts
        best=max(best,ts-first)
    return dict(frames=seen,measured=measured,within_5mm=inside,gaps=breaks,
                longest_s=round(best,5),met_duration=best>=30,
                min_mm=round(min(errors),3) if errors else None,
                max_mm=round(max(errors),3) if errors else None)


def report(name):
    name=str(name)
    with open(name,newline='') as f:
        control=list(csv.DictReader(f))
    if not control:
        return {'passed':False,'reason':'No center control samples'}
    lo,hi=int(control[0]['seq']),int(control[-1]['seq'])
    with open(name+'.camera.vision.csv',newline='') as f:
        result=score(r for r in csv.DictReader(f) if lo<=int(r['seq'])<=hi)
    result['status']=Path(name+'.status').read_text().strip()
    result['passed']=(Path(name).name.startswith('trial_') and result['status']=='Finished'
                      and result['met_duration'] and Path(name+'.home.csv').is_file())
    Path(name+'.balance.json').write_text(json.dumps(result,indent=2))
    return result


if __name__=='__main__':
    import sys
    print(report(sys.argv[1]))
