"""Track measured positions in millimetres; predictions never count as detections."""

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
import math
import numpy as np


class BallTrack:
    def __init__(self):
        self.reset()

    def reset(self):
        self.state=None
        self.stamp=None
        self.last_seen=None
        self.confirmed=None
        self.misses=0
        self.source='lost'

    def needs_yolo(self,stamp,cv_x):
        if self.state is None or cv_x is None or self.misses:
            return True
        dt=stamp-self.stamp
        expected=self.state[0]+self.state[1]*dt
        return (dt<=0 or dt>.09 or stamp-self.confirmed>=.15 or abs(cv_x-expected)>3)

    def update(self,stamp,cv_x,yolo_x,*,rail_ok=True,ambiguous=False):
        if not rail_ok or ambiguous or not math.isfinite(stamp):
            self.reset()
            return None
        if self.state is not None and not 0<stamp-self.stamp<=.1:
            self.reset()
        if any(not math.isfinite(v) for v in (cv_x,yolo_x) if v is not None):
            self.reset()
            return None
        if cv_x is not None and yolo_x is not None and abs(cv_x-yolo_x)>3:
            self.reset()
            self.source='conflict'
            return None
        if yolo_x is None and (self.confirmed is None or stamp-self.confirmed>.35):
            self.reset()
            return None
        z=cv_x if cv_x is not None else yolo_x
        if self.state is not None:
            dt=stamp-self.stamp
            F=np.array([[1.,dt],[0.,1.]])
            G=np.array([dt*dt*.5,dt])
            pred=F@self.state
            P=F@self.P@F.T+np.outer(G,G)*600.**2
            if z is not None and abs(z-pred[0])>max(4.,min(26.,5*math.sqrt(P[0,0]+.16))):
                if yolo_x is not None and cv_x is not None:
                    # Abrupt start or bounce independently measured by both paths.
                    self.state=None
                else:
                    z=None
        self.stamp=stamp
        if z is None:
            self.misses+=1
            if self.state is None or self.misses>2 or stamp-self.last_seen>.080:
                self.reset()
            else:
                self.state,self.P=pred,P
                self.source='prediction'
            return None
        if yolo_x is not None:
            self.confirmed=stamp
        self.source=('both' if yolo_x is not None else 'cv') if cv_x is not None else 'yolo'
        if self.state is None:
            self.state=np.array([z,0.])
            self.P=np.diag([.16,300.**2])
        else:
            R=.16 if cv_x is not None else .36
            K=P[:,0]/(P[0,0]+R)
            self.state=pred+K*(z-pred[0])
            self.P=P-np.outer(K,P[0])
        self.last_seen=stamp
        self.misses=0
        return z
