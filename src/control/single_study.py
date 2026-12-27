"""Deterministic sensitivity check. No device access. Counts are shaft units."""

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
import sys
from collections import Counter, deque
from itertools import product
from math import copysign, sin
from statistics import mean, median

from servo import (InnerServo, OuterLoop, SmoothSingle, COUNTS_PER_DEG,
                   COUNTS_PER_STEP, single_bias_limit)


def single(target, smooth=True):
    return (SmoothSingle if smooth else OuterLoop)(
        target_mm=target, limit_counts=9.5*COUNTS_PER_DEG,
        brake_accel=70, brake_margin=1.5, brake_near_mm=6,
        vmax_ball=45, kv_ball=6, roll_gain=1.8, ki=8,
        bias_max=single_bias_limit(target) if smooth else 55,
        kick_max=156 if smooth else 195, deadband_mm=2 if smooth else 5,
        hyst_mm=.5 if smooth else 1, kp=8, kd=3)


def simulate(target, start, friction, gain, load, delay, smooth):
    """Replay a virtual rail with a rough patch and a grade near the left end.
    Actual friction and grade are unknown. Identical deterministic sensor noise.
    """
    inner,outer=InnerServo(),single(target,smooth)
    pos=v=goal=0.
    x=start
    history=deque([start]*(delay+1),maxlen=delay+1)
    samples=[]
    stamp=0.
    kicks=flips=0
    last_n=0
    peak=0.
    outcome='timeout'
    for i in range(1200):
        now=i*.01
        history.append(x)
        if now+1e-8 >= stamp:
            seen=history[0]+.12*sin(79*now)+.06*sin(143*now)
            was=outer.phase
            try:
                goal,_=outer.update(seen,now-delay*.01,now)
            except RuntimeError:
                outcome='stuck'
                break
            kicks+=int(was!='kick' and outer.phase=='kick')
            stamp+=1/30
        if smooth:
            outer.observe_shaft(now, round(pos))
            goal=outer.shaft_goal(.01,now-outer.last_t)
        n,_=inner.command(.01,round(pos),goal)
        if n:
            flips+=int(i>=1000 and last_n*n<0)
            last_n=n
        pos+=COUNTS_PER_STEP*n
        peak=max(peak,abs(pos))
        local=1. if -45<=x<=-41 else 0.
        effort=pos+load*max(0.,min(1.,(-x-30)/10))
        threshold=friction+local*20.
        if v or abs(effort)>threshold:
            acc=effort*gain-copysign(6.+local*12,v or effort)
            new=v+acc*.01
            v=0. if new*v<0 and abs(effort)<threshold else new
            x+=.01*v
        if abs(x)>60 or peak>200 or abs(v)>160:
            outcome='guard'
            break
        if i>=1000:
            samples.append(abs(x-target))
    else:
        outcome='within2' if max(samples)<=2 else 'within5' if max(samples)<=5 else 'outside'
    return outcome,round(abs(x-target),2),flips,kicks,round(peak/COUNTS_PER_DEG,2)


def replay_noise(filename):
    """Inject only the last 2 s of measured jitter into an ideal stepper.

    Put the median at target+1 mm, inside both controllers' hold bands.
    Use actual frame timestamps, not a new measurement every motor tick.
    """
    with open(filename + '.camera.vision.csv', newline='') as f:
        stamps = {r['seq']: float(r['read_s']) for r in csv.DictReader(f)}
    with open(filename, newline='') as f:
        rows = [r for r in csv.DictReader(f) if r['fresh'] == '1']
    tail = [r for r in rows if float(r['t_s']) >= float(rows[-1]['t_s']) - 2]
    target = float(tail[0]['target_mm'])
    mid = median(float(r['x_mm']) for r in tail)
    results = []
    for smooth in (False, True):
        outer, inner = single(target, smooth), InnerServo()
        pos = goal = 0.
        prev = 0
        flips = 0
        tick = stamps[tail[0]['frame_seq']]
        # One warmup pass to separate arrival from steady-state jitter.
        for lap in range(2):
            offset = tick - stamps[tail[0]['frame_seq']]
            for r in tail:
                stamp = stamps[r['frame_seq']] + offset
                while tick < stamp:
                    if smooth:
                        goal = outer.shaft_goal(.01, tick - outer.last_t)
                    n, _ = inner.command(.01, round(pos), goal)
                    if n:
                        flips += int(lap and prev*n < 0)
                        prev = n
                    pos += n * COUNTS_PER_STEP
                    tick += .01
                x = float(r['x_mm']) - mid + target + 1
                goal, _ = outer.update(x, stamp, tick)
            # Complete one nominal frame interval before repeating.
            tick += 1/30
        results.append(flips)
    print(target, len(tail), 'real frames, recentered noise, simulated reversals old/new', results)
    return results


def study():
    for target,start in ((-40,3.84),(-50,16.22)):
        for smooth in (False,True):
            stats=[simulate(target,start,*p,smooth) for p in product((40,65,85),(1.2,1.6,1.9),(0,25,48),(2,4,6))]
            print(target,'smooth',smooth,Counter(a[0] for a in stats),
                  'mean final error / reversals / kicks',
                  [round(mean(a[k] for a in stats),2) for k in (1,2,3)],
                  'peak angle',max(a[-1] for a in stats))


if __name__=='__main__':
    study()
    for filename in sys.argv[1:]:
        replay_noise(filename)
