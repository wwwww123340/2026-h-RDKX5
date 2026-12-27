"""Compare a roll toward the center with shaft readings in either direction."""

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
from bisect import bisect_left
import csv
import json
from math import isfinite
from pathlib import Path
from statistics import median
from apps.measure import decode
from hardware.shaft import LEVEL_DUTY


def crossings(x0,x,t,seq):
    """Require three consecutive measurements beyond each threshold."""
    if not 12<abs(x0)<24:
        raise ValueError('Baseline outside calibration zone')
    direction=1 if x0<0 else -1
    progress=[None if q is None else direction*(q-x0) for q in x]
    for threshold in (.3,.5,1.,abs(x0)):
        for i in range(1,len(t)-2):
            if progress[i] is None:
                continue
            if progress[i]<=-1.:
                raise ValueError('Ball moved away from center before threshold')
            if any(q is None or q<threshold for q in progress[i:i+3]):
                continue
            if (x[i-1] is None or any(seq[j]!=seq[j-1]+1 or not 0<t[j]-t[j-1]<=.095
                                      for j in range(i,i+3))):
                raise ValueError('Uncertain crossing during a gap')
            yield threshold,i
            break
        else:
            break


def report(prefix):
    with open(prefix+'.vision.csv',newline='') as f:
        rows=list(csv.DictReader(f))
    raw=Path(prefix+'.edges').read_bytes()
    lines=raw[:raw.rfind(b'\n')].decode().splitlines()
    # Different input lines can be delivered out of order in one kernel batch.
    events=sorted(lines[1:],key=lambda line:int(line.split()[-1]))
    p,ab,lost,bad=decode([lines[0]]+events)
    if lost or bad or not p or any(int(line.split()[-1])!=i for i,line in enumerate(events,1)):
        raise ValueError('Check encoder event continuity')
    t0=float(rows[0]['read_s'])
    t=[float(r['read_s'])-t0 for r in rows]
    x=[float(r['x_mm']) if r['status']=='ok' and r['source'] in ('both','cv','yolo')
       and r['x_mm'] and 0<=float(r['age_ms'])<=95 else None for r in rows]
    x=[q if q is not None and isfinite(q) else None for q in x]
    initial=[q for a,q in zip(t,x) if a<2 and q is not None]
    if len(initial)<40 or max(initial)-min(initial)>.5:
        raise ValueError('Insufficient stationary baseline')
    x0=median(initial)
    et=[ns/1e9-t0 for ns,_ in p]
    def angle(stamp):
        lo,hi=[bisect_left(et,stamp+offset) for offset in (-.02,.02)]
        if hi-lo<25:
            raise ValueError('Missing PWM near event')
        return round((median(v for _,v in p[lo:hi])-LEVEL_DUTY)*360,3)
    result=dict(baseline_mm=round(x0,3),pwm_samples=len(p),ab_events=len(ab),
                reordered=sum(a!=b for a,b in zip(lines[1:],events)),events=[])
    result['start_side']='left' if x0<0 else 'right'
    seq=[int(r['seq']) for r in rows]
    hits=list(crossings(x0,x,t,seq))
    for threshold,i in hits:
        event=dict(displacement_mm=round(threshold,3),seq=seq[i],
                   read_s=round(t[i],4),x_mm=round(x[i],3),
                   deg_at_read=angle(t[i]),deg_50ms_before=angle(t[i]-.05),
                   deg_100ms_before=angle(t[i]-.1))
        result['events'].append(event)
    def continuous(j,k):
        return x[j] is not None and all(x[i] is not None and seq[i]==seq[i-1]+1
                                       and 0<t[i]-t[i-1]<=.095 for i in range(j+1,k+1))
    if len(hits)>=3:
        j,u=hits[0][1],hits[2][1]
        if continuous(j,u):
            result['early_to_1mm_s']=round(t[u]-t[j],4)
    if len(hits)==4:
        k=hits[3][1]
        if continuous(j,k):
            result['to_center_s']=round(t[k]-t[j],4)
        if continuous(u,k):
            result['from_1mm_to_center_s']=round(t[k]-t[u],4)
        # Local regression at the first measured center crossing, five frames.
        if k>=2 and continuous(k-2,k+2):
            times=t[k-2:k+3]
            dt=[a-sum(times)/len(times) for a in times]
            result['center_speed_mm_s']=round(sum(q*a for q,a in zip(x[k-2:k+3],dt))
                                                  /sum(a*a for a in dt),2)
    Path(prefix+'.release.json').write_text(json.dumps(result,indent=2))
    return result


if __name__=='__main__':
    import sys
    print(json.dumps(report(sys.argv[1]),indent=2))
