"""Offline release detector check. No GPIO, motor or live camera."""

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
from collections import deque
from statistics import median

from control.cascade import Cascade
from compare_release import RELEASES, ROOT
from control.controller import PD
from apps.trial import center_feedback


def frames(path, first, last):
    with path.open(newline='') as f:
        window=[r for r in csv.DictReader(f) if first<=int(r['seq'])<=last]
    if ([int(r['seq']) for r in window]!=list(range(first,last+1))
            or any(r['status']!='ok' or r['source'] not in ('both','cv','yolo') for r in window)):
        raise ValueError('Missing measurement in replay')
    return window


def replay(window, baseline, *, nine=False):
    # Compare displacements on a common +/-19 mm start. This does not
    # replay the large manual shaft excursions or model a mechanical response.
    start=baseline if nine else (19. if baseline>0 else -19.)
    controller=Cascade(start,nine=nine)
    shaft=0 if nine else (-28 if start>0 else 28)
    win=deque([start]*5,maxlen=5)
    pd=PD()
    t0=float(window[0]['read_s'])
    for r in window:
        t,now=float(r['read_s']),float(r['done_s'])
        x=start+(float(r['x_mm'])-baseline)
        ok=pd.update(x,t,now)
        if not pd.streak:
            raise ValueError('Invalid movement in replay')
        _,speed,_=center_feedback(win,x,pd.speed)
        controller.observe(x,speed,shaft,now-t0,5.7-now+t0,t,now,ok is not None)
        n=controller.tick(shaft,now-t0,5.7-now+t0,now)
        if controller.rolling:
            return dict(seq=int(r['seq']),dx_mm=round(x-start,3),phase=controller.phase,
                        command=n,ms_before_1mm=round(1000*(float(window[-1]['read_s'])-t),1))
    return dict(phase=controller.phase)


def check():
    results={}
    for number in RELEASES:
        prefix='release_'+number
        info=json.loads((ROOT/(prefix+'.release.json')).read_text())
        end=info['events'][2]['seq']
        window=frames(ROOT/(prefix+'.vision.csv'),info['events'][0]['seq']-12,end)
        results[number]=replay(window,info['baseline_mm'])
    window=frames(ROOT/'trial_1350492820079.csv.camera.vision.csv',61,232)
    results['nine_stationary']=replay(window,median(float(r['x_mm']) for r in window[:5]),nine=True)
    return results


if __name__=='__main__':
    print(json.dumps(check(),indent=2))
