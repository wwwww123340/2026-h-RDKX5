"""Outer loop. Positive x is toward increasing ruler values. No GPIO access."""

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
from dataclasses import dataclass
from math import isfinite


MAX_POSITION_MM = 40.
MAX_SPEED_MM_S = 95.


def vision_fault(item, now, limit=MAX_POSITION_MM, max_speed=MAX_SPEED_MM_S):
    """Use only measured positions. Check at inference and again at consumption."""
    if item.status != 'ok':
        return item.status
    if item.x is None or not isfinite(item.x) or item.source not in ('cv','both','yolo'):
        return 'invalid_measurement'
    if not 0 <= now-item.stamp <= .095:
        return 'stale'
    if abs(item.x)>limit:
        return 'outside_zone'
    if item.velocity is not None and (not isfinite(item.velocity) or abs(item.velocity)>max_speed):
        return 'speed_limit'
    return None


@dataclass
class PD:
    # Unit: mm, s, degrees. Positive demand means raise the high-number end.
    kp: float = .075
    kd: float = .047
    limit: float = 1.25
    previous: float = None
    last_time: float = None
    speed: float = 0.
    streak: int = 0

    def update(self, pos, stamp, now):
        if (pos is None or not all(map(isfinite,(pos,stamp,now))) or
                abs(pos)>MAX_POSITION_MM or not 0<=now-stamp<=.12):
            self.reset()
            return None
        if self.previous is not None:
            dt = stamp-self.last_time
            if not .005<=dt<=.15 or abs(pos-self.previous)>1+220*dt:
                self.reset()
                return None
            self.speed += dt/(dt+.07)*((pos-self.previous)/dt-self.speed)
        self.previous,self.last_time = pos,stamp
        self.streak += 1
        if self.streak < 3:
            return None
        if abs(pos)<.4 and abs(self.speed)<.45:
            return 0.
        return min(self.limit,max(-self.limit,self.kp*pos+self.kd*self.speed))

    def reset(self):
        self.previous = self.last_time = None
        self.speed = 0.
        self.streak = 0
