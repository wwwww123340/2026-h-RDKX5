"""Offline paired comparison. Inputs are measured timing and sensitivity scenarios."""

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
from collections import Counter,deque
from itertools import product
from statistics import median
import numpy as np

from tools.compare_release import ROOT,TRIALS,RELEASES,motor_time
from control.controller import PD
from apps.measure import decode
from control.recenter import Return,PredictiveReturn,command,metrics,outside,PLUS_ONE_PREDICT
from hardware.shaft import LEVEL_DUTY
from apps.trial import center_feedback
from control.cascade import Cascade,POLL_S


def rows(path):
    with path.open(newline='') as f:
        return list(csv.DictReader(f))


def trace_fit(number):
    name='release_'+number
    info=json.loads((ROOT/(name+'.release.json')).read_text())
    lo,hi=[a['seq'] for a in info['events'][2:]]
    frames=[r for r in rows(ROOT/(name+'.vision.csv')) if lo<=int(r['seq'])<=hi]
    if ([int(r['seq']) for r in frames]!=list(range(lo,hi+1)) or
            any(r['status']!='ok' for r in frames)):
        raise ValueError('Incomplete release trace')
    t=np.array([float(r['read_s']) for r in frames])
    x=np.array([float(r['x_mm']) for r in frames])
    a=2*np.polyfit(t-t[0],x,2)[0]
    lines=(ROOT/(name+'.edges')).read_text().splitlines()
    pulses,_,lost,bad=decode(lines[:1]+sorted(lines[1:],key=lambda r:int(r.split()[-1])))
    if lost or bad:
        raise ValueError('Incomplete encoder trace')
    counts=median((d-LEVEL_DUTY)*4096 for ns,d in pulses if t[0]-.05<=ns*1e-9<=t[-1]-.05)
    return dict(id=number,accel_mm_s2=round(float(a),2),counts=round(counts,2),
                effective_gain=round(float(a/counts),3),cross_ms=1000*info['from_1mm_to_center_s'])


def return_timing(number):
    name='trial_'+number+'.csv'
    r=rows(ROOT/name)
    times=rows(ROOT/(name+'.timing.csv'))
    home=rows(ROOT/(name+'.home.csv'))
    first=next(i for i,a in enumerate(r) if a['return_phase']=='no_motion' and int(a['burst'])<0)
    end=next(i for i in range(first,len(r)) if int(r[i]['burst'])==0)
    planned=[abs(int(a['step'])) for a in home if int(a['step'])]
    planned.extend(abs(int(a['burst'])) for a in r if int(a['burst']))
    if planned!=[int(a['steps']) for a in times] or any(int(a['burst']) for a in r[end:]):
        raise ValueError('Pulse log mismatch')
    ms=sum(int(a['stop_ns']) for a in times[-(end-first):])*1e-6
    rate=(int(r[first]['ab'])-int(r[end]['ab']))/(float(r[end]['t'])-float(r[first]['t']))
    return dict(**motor_time(number),window_ms=round(ms,1),counts_s=round(rate,1))


def bench():
    records=rows(ROOT/'bench_01.csv')
    out=[]
    for hz in (80,100,120,160):
        r=[a for a in records if int(a['hz'])==hz]
        durations=[float(a['elapsed_ms']) for a in r if int(a['index'])==9]
        if len(r)!=160 or len(durations)!=16:
            raise ValueError('Incomplete timing benchmark')
        out.append(dict(hz=hz,p50=round(median(durations),1),
                        p95=round(float(np.percentile(durations,95)),1),
                        skipped=sum(int(a['seq_gap']) for a in r),
                        errors=sum(int(a['error'])!=0 for a in r)))
    return out


def simulate(cls,start,release,gain,drag,delay,step_gain,hz=80,*,nine=False,plus_one=False):
    """30 Hz sensor. 80 Hz window including setup takes about 48 ms for 4 steps.
    The optional frequency scenario assumes equal displacement per step.
    """
    policy=cls(start,nine=nine,plus_one=plus_one)
    dual=isinstance(policy,Cascade)
    if dual and hz!=80:
        raise ValueError('Cascade is designed for the 80 Hz window')
    last_frame=-1
    x,v,pos=start,0.,0.
    pd=PD()
    win=deque([x]*5,maxlen=5)
    used=0
    # 600 ticks/s: a camera frame every 20 ticks. Targets use fresh frames only.
    ready=0
    history=[]
    pending=0.
    phase='initial'
    stop=None
    duration=3420
    for tick in range(duration+1):
        if tick%20==0:
            history.append((tick/600,x))
            if abs(v)>60 or outside(x,start):
                stop='guard'
                break
        if tick>=ready and tick>=delay:
            frame=(tick-delay)//20
            stamp,seen=history[frame]
            now=tick/600
            new=frame!=last_frame
            if new:
                valid=pd.update(seen,stamp,now)
                _,speed,_=center_feedback(win,seen,pd.speed)
                last_frame=frame
            try:
                if dual:
                    if new:
                        policy.observe(seen,speed,pos,now,5.7-now,stamp,now,valid is not None)
                    n=policy.tick(pos,now,5.7-now,now)
                else:
                    goal,phase=policy.update(seen,speed,pos,now,5.7-now,age=now-stamp)
                    n=command(goal,pos) if valid is not None and now<5.65 else 0
            except RuntimeError:
                stop='guard'
                break
            if plus_one and n>0 and pos+1.28*n>PLUS_ONE_PREDICT:
                n=0
            if (n and not -42<=pos+1.28*n<=(PLUS_ONE_PREDICT if plus_one else 42)) or used+abs(n)>135:
                stop='budget'
                break
            used+=abs(n)
            ticks=round(600*(.0045+(abs(n)-.5)/hz)) if n else 0
            pending=n*step_gain/ticks if n else 0.
            until=tick+ticks
            next_frame=20*(frame+1)+delay
            if dual:
                ready=until if n else min(tick+round(600*POLL_S),next_frame)
            else:
                ready=max(until,next_frame)
        if pending and tick<until:
            pos+=pending
        if v==0 and abs(pos)<release:
            continue
        # Gain and rolling drag are uncertain. A stuck ball needs a fresh release.
        a=gain*pos-(drag if (v or pos)>0 else -drag)
        nv=v+a/600
        if v*nv<0 and abs(pos)<release:
            nv=0.
        x+=(v+nv)/1200
        v=nv
    m=metrics(history)
    verdict=stop or ('stuck' if not policy.rolling else
                     'stable' if m['stable'] and abs(v)<=2 else 'unsettled')
    return dict(outcome=verdict,steps=used,**m)


def cases():
    # Sensitivity grid, not frequencies of real operating conditions.
    return product((-19,19,-12,12),(12,22,28,34,37,48),(1.16,1.31,1.72,1.85),
                   (4.,8.),(12,24,36),(.9,1.0))


def compare(hz=80):
    results=[]
    for case in cases():
        pair=[simulate(cls,*case,hz=hz) for cls in (Return,PredictiveReturn)]
        results.append((case,*pair))
    return results


def compare_cascade(nine=False):
    results=[]
    for case in cases():
        if nine:
            if case[0]!=-19:
                continue
            case=(-35,*case[1:])
        pair=[simulate(cls,*case,nine=nine) for cls in (Return,Cascade)]
        results.append((case,*pair))
    return results


def summarize(results):
    both=[p for p in results if p[1]['outcome']==p[2]['outcome']=='stable']
    for i in (1,2):
        print(i,Counter(r[i]['outcome'] for r in results),
              'paired',len(both),'mean time',np.mean([r[i]['settled_s'] for r in both]),
              'overshoot among paired',np.mean([r[i]['overshoot_mm'] for r in both]),
              'peak overshoot',max(r[i]['overshoot_mm'] for r in both),
              'mean final absolute error',np.mean([abs(r[i]['end_mm']) for r in both]))
    print(Counter((r[1]['outcome'],r[2]['outcome']) for r in results))


if __name__=='__main__':
    import sys
    if sys.argv[1:]==['--plus-one']:
        for start in (-32,-31,-30):
            for threshold in (37,40,43,46,48,51):
                results=[simulate(Cascade,start,threshold,*params,plus_one=True)
                         for params in product((1.16,1.31,1.72,1.85),(4.,8.),(12,24,36),(.9,1.0))]
                print(start,threshold,Counter(r['outcome'] for r in results),
                      'peak steps',max(r['steps'] for r in results))
        sys.exit()
    if sys.argv[1:]==['--cascade']:
        for nine in (False,True):
            print('9 cm' if nine else 'standard')
            summarize(compare_cascade(nine))
        sys.exit()
    print(bench())
    print([return_timing(n) for n in TRIALS])
    print([trace_fit(n) for n in RELEASES])
    for rate in (80,120):
        print(rate)
        summarize(compare(rate))
