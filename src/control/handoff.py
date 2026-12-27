"""Bounded, vision-supervised transition. The caller owns EN and the timeout."""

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
import time
from collections import deque
from math import isfinite
from controller import vision_fault
from hardware.home import COUNTS, NOMINAL_COUNTS, TOLERANCE, error, move


def start_check(origin,wide,*,plus_one=False):
    # The longer return is opt-in for this specific positive starting arc.
    degrees=origin*360/COUNTS
    # Only a negative origin increases the travel required to reach +4.43 deg.
    # Keep the usual +8 count maximum and both in-motion coordinate checks.
    if plus_one and (wide or origin< -2):
        raise RuntimeError('Increased launch requires start between -2 and +8 counts')
    if not isfinite(degrees) or not (7.08<=degrees<=7.58 if wide else abs(origin)<=8):
        raise RuntimeError(f'Outside combined start range: {degrees:+.3f} deg')


def travel(angle,origin,ab,duty,wide,*,steps=0,balancing=False,plus_one=False):
    """Keep the original pre-enable reference even after the control handoff."""
    pos=error(duty)
    delta=steps*NOMINAL_COUNTS
    if plus_one:
        from recenter import PLUS_ONE_STOP, PLUS_ONE_PREDICT
        start_check(origin,wide,plus_one=True)
        if not balancing or abs(steps)>3:
            raise RuntimeError('Increased launch is for short control bursts only')
        # Absolute and pre-enable coordinates. Only positive launch travel changes.
        readings=(ab,pos-origin,pos,origin+ab)
        if not all(-45<=q<=PLUS_ONE_STOP for q in (*readings,angle.low,angle.high,
                                                  origin+angle.low,origin+angle.high)):
            raise RuntimeError('Increased launch travel limit')
        if abs(pos-origin-ab)>4:
            raise RuntimeError('Combined AB/PWM mismatch')
        if steps and not all(-42<=q+delta<=PLUS_ONE_PREDICT for q in readings):
            raise RuntimeError('No travel reserve for burst')
        return
    limit=100 if wide else 45
    if max(abs(angle.low),abs(angle.high),abs(ab),abs(pos-origin))>limit:
        raise RuntimeError('Combined travel limit')
    if abs(pos-origin-ab)>4:
        raise RuntimeError('Combined AB/PWM mismatch')
    if steps and max(abs(ab+delta),abs(pos-origin+delta))>limit-3:
        raise RuntimeError('No travel reserve for burst')
    if balancing and (max(abs(pos),abs(origin+ab))>45 or
                      (steps and max(abs(pos+delta),abs(origin+ab+delta))>42)):
        raise RuntimeError('Outside balance arc')


def align(angle,origin,wide,sample,step,log,deadline,*,recovery=False,nine=False,plus_one=False):
    """Use the same live camera and encoder throughout, without changing EN."""
    if recovery and wide:
        raise ValueError('Recovery requires near-level start')
    start_check(origin,wide,plus_one=plus_one)
    if (nine or plus_one) and not recovery:
        raise ValueError('9 cm requires recovery')
    limit=8.
    if recovery:
        from recenter import OUTER_MM, NINE_OUTER_MM, check_start
        limit=35. if plus_one else NINE_OUTER_MM if nine else OUTER_MM
    frames=deque(maxlen=5)
    used=0
    writer=csv.writer(log)
    writer.writerow(['phase','ab','offset_counts','step','seq','x_mm','age_ms'])

    def validate(frame):
        now=time.monotonic()
        if now>=deadline:
            raise TimeoutError('Return phase timeout')
        fault=vision_fault(frame,now,limit)
        if fault:
            raise RuntimeError(f'Return vision {frame.seq}: {fault}')

    def read():
        frame=sample()
        validate(frame)
        frames.append(frame)
        ab,duty=angle()
        read.low,read.high=angle.low,angle.high
        travel(angle,origin,ab,duty,wide)
        read.last=(ab,duty)
        return ab,duty

    class Log:
        def writerow(self,row):
            f=frames[-1]
            writer.writerow([*row,f.seq,f.x,round(1000*(time.monotonic()-f.stamp),2)])

    def guarded_step(n):
        nonlocal used
        travel(angle,origin,*read.last,wide,steps=n)
        validate(frames[-1])
        step(n)
        used+=abs(n)

    move(read,origin,guarded_step,Log())
    ab,duty=read.last
    validate(frames[-1])
    positions=[f.x for f in frames]
    if recovery:
        check_start(positions,nine=nine,plus_one=plus_one)
    if (len(positions)<5 or (not recovery and max(map(abs,positions))>5) or
            max(positions)-min(positions)>2 or abs(error(duty))>TOLERANCE):
        raise RuntimeError('Not settled for center control')
    return ab,duty,positions,used
