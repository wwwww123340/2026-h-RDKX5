"""Offline sensitivity study. No motor or camera. Angles are encoder counts."""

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
from collections import deque
from math import copysign
from controller import PD
from recenter import Return,command,metrics


def run(x0,release=18,accel=1.85,drag=6.,delay=1,counts_per_step=.95):
    # 20 Hz control, 50 ms per burst. The ball sticks beneath the release
    # threshold. Once rolling it experiences a smaller opposing acceleration.
    x,v,pos=x0,0.,0.
    sensor=deque([x]*(delay+1),maxlen=delay+1)
    policy=Return(x)
    pd=PD()
    history=[]
    used=0
    for i in range(115):
        t=i*.05
        seen=sensor[0]
        ok=pd.update(seen,t,t+.03)
        target,phase=policy.update(seen,pd.speed,pos,t,5.7-t)
        n=command(target,pos) if ok is not None else 0
        used+=abs(n)
        if used>135:
            raise RuntimeError('pulse budget')
        history.append((t,x,v,pos,phase,used))
        # Integrate the change in angle through the pulse window.
        for _ in range(10):
            pos+=n*counts_per_step/10
            if v==0 and abs(pos)<release:
                continue
            a=accel*pos-copysign(drag,v or pos)
            nv=v+a*.005
            if v*nv<0 and abs(pos)<release:
                nv=0.
            x+=(v+nv)*.0025
            v=nv
        sensor.append(x)
    return history


if __name__=='__main__':
    for release in (8,18,28,38):
        for start in (-20,-12,12,20):
            try:
                h=run(start,release)
            except RuntimeError as exc:
                print(release,start,exc)
                continue
            print(release,start,metrics([(row[0],row[1]) for row in h]))
