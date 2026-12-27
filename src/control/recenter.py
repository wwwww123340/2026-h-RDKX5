"""Bidirectional return from a stationary offset. No direct hardware access."""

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
from math import isfinite, copysign
from statistics import median

START_MM=20.
OUTER_MM=23.
NINE_OUTER_MM=40.
HOLD_MM=5.
MAX_COUNTS=30
PLUS_ONE_GOAL=39+4096/360  # +1 shaft degree over the previous 9.4 cm target
PLUS_ONE_PREDICT=50.5
PLUS_ONE_STOP=53


def launch_limit(x,*,nine=False,plus_one=False):
    if plus_one:
        check_start([x],nine=nine,plus_one=True)
        return PLUS_ONE_GOAL
    # Only the longer left start has evidence for the higher release angle.
    return 39 if (-START_MM<=x<=-15 or (nine and -37<=x<=-33)) else MAX_COUNTS


def check_start(xs,*,nine=False,plus_one=False):
    if plus_one:
        if nine or not xs or not all(-32<=x<=-30 for x in xs) or max(xs)-min(xs)>.8:
            raise RuntimeError('Need a stationary 9.3 to 9.5 cm start')
        return median(xs)
    if (not xs or not all(isfinite(x) and (-37<=x<=-33 if nine else 8<=abs(x)<=START_MM) for x in xs)
            or max(xs)-min(xs)>.8):
        if nine:
            raise RuntimeError('Need a stationary 9 cm start (-37 to -33 mm)')
        raise RuntimeError('Need a stationary start 8 to 20 mm from center')
    return median(xs)


def outside(x,start):
    distance=x if start>0 else -x
    return not isfinite(x) or distance>abs(start)+3 or distance< -8


class Return:
    """Shaft counts increase when the high-number end goes down."""
    def __init__(self,start,*,nine=False,plus_one=False):
        self.start=check_start([start],nine=nine,plus_one=plus_one)
        self.limit=launch_limit(start,nine=nine,plus_one=plus_one)
        self.high=PLUS_ONE_STOP if plus_one else 45
        self.rolling=False
        self.stop=None

    def update(self,x,v,pos,elapsed,remaining,*,age=.04):
        self.stop_mm=None
        if not 0<=age<=.095:
            raise RuntimeError('Invalid recovery frame age')
        if not all(map(isfinite,(x,v,pos,elapsed,remaining))) or outside(x,self.start):
            raise RuntimeError('Outside recovery corridor')
        if abs(v)>60 or not -45<=pos<=self.high:
            raise RuntimeError('Recovery speed or angle limit')
        extended=self.limit>MAX_COUNTS
        if abs(x-self.start)>(.21 if extended else .25) or abs(v)>(2.8 if extended else 3):
            self.rolling=True
        if not self.rolling and elapsed>=(2.25 if extended else 1.65):
            self.stop='no_motion'
        if remaining<.85 and not self.stop:
            self.stop='finish'
        if self.stop:
            target,phase=0,self.stop
        elif abs(x)<=4 and abs(v)<2:
            target,phase=0,'hold'
        elif not self.rolling:
            # Rise toward the release angle, under measured shaft feedback.
            ramp=15+23*elapsed
            if extended:
                ramp=min(ramp,28)+12*max(0.,elapsed-13/23)
            target=-copysign(min(self.limit,ramp),x)
            phase='start'
        else:
            demand=self.moving_target(x,v,pos,age)
            limit=22 if extended else MAX_COUNTS
            target=max(-limit,min(limit,demand))
            phase='brake' if target*v<0 else 'return'
        return round(target),phase

    def moving_target(self,x,v,pos,age):
        # Original controller, retained for paired comparisons.
        lead=.08+abs(pos)/145
        predicted=v+1.85*pos*lead
        return -3.3*x-2.8*predicted


class PredictiveReturn(Return):
    """Experimental rolling phase only. Shaft units are encoder counts."""
    BRAKE_ACCEL=15.  # mm/s^2, model assumption pending braking measurements

    def predict(self,x,v,pos,age):
        # Forward is toward the red line. Only credit motion in that direction.
        toward=-copysign(1.,x)
        speed=v*toward
        tilt=pos*toward
        gain=1.31 if pos>0 else 1.72
        # Linear unwind at the measured 80 Hz rate. Acceleration decreases
        # from gain*tilt to zero; position integral uses 1/3, not 1/2.
        lag=age+.07
        unwind=max(0.,tilt)/74.
        accel=gain*max(0.,tilt)
        now_speed=max(0.,speed+accel*lag)
        at_level=now_speed+accel*unwind/2
        coast=max(0.,speed)*age+now_speed*unwind+accel*unwind**2/3
        self.stop_mm=coast+at_level**2/(2*self.BRAKE_ACCEL)
        return v+gain*pos*(lag+abs(pos)/148.)

    def moving_target(self,x,v,pos,age):
        toward=-copysign(1.,x)
        speed=v*toward
        # Include the returning slope in the velocity feedback. Begin
        # removing launch tilt while the ball is still far from center.
        forecast=self.predict(x,v,pos,age)
        demand=-4.25*x-3*forecast
        if speed>0 and self.stop_mm>=abs(x):
            demand=-toward*min(22.,max(3.,self.stop_mm-abs(x)+speed*.65))
        return demand


def command(target,actual):
    delta=target-actual
    if abs(delta)<2.5:
        return 0
    return max(-4,min(4,round(delta/1.28)))


def metrics(points):
    """Use a final continuous dwell, not the first crossing of the band."""
    t0,x0=points[0]
    if not isfinite(t0) or not isfinite(x0):
        raise ValueError('Invalid start')
    first=settled=None
    overshoot=0.
    prev=None
    for t,x in points:
        if not isfinite(t) or not isfinite(x) or (prev is not None and not 0<t-prev<=.095):
            raise ValueError('Missing or invalid sample')
        prev=t
        overshoot=max(overshoot,-x if x0>0 else x)
        if abs(x)<=HOLD_MM:
            if first is None:
                first=t
            if settled is None:
                settled=t
        else:
            settled=None
    dwell=t-settled if settled is not None else 0.
    stable=dwell>=2 and abs(x0)>HOLD_MM
    return dict(start_mm=round(x0,3),first_entry_s=None if first is None else round(first-t0,3),
                settled_s=round(settled-t0,3) if stable else None,overshoot_mm=round(overshoot,3),
                final_dwell_s=round(dwell,3),end_mm=round(x,3),stable=stable)


def report(name):
    import csv
    import json
    from pathlib import Path
    from tools.balance_report import score
    name=str(name)
    def load(suffix):
        with open(name+suffix,newline='') as f:
            return list(csv.DictReader(f))
    controls=load('')
    if not controls or 'return_phase' not in controls[0]:
        return {'passed':False,'reason':'No recovery data'}
    lo,hi=int(controls[0]['seq']),int(controls[-1]['seq'])
    rows=[r for r in load('.camera.vision.csv') if lo<=int(r['seq'])<=hi]
    quality=score(rows)
    if quality['gaps'] or quality['measured']!=hi-lo+1 or quality['frames']!=hi-lo+1:
        return {'passed':False,'reason':'Incomplete vision record'}
    result=metrics([(float(r['read_s']),float(r['x_mm'])) for r in rows])
    result['status']=Path(name+'.status').read_text().strip()
    result['passed']=(result['stable'] and result['status']=='Finished'
                      and Path(name).name.startswith('trial_')
                      and Path(name+'.home.csv').is_file()
                      and any(r['burst']!='0' for r in controls)
                      and not any(r['return_phase']=='no_motion' for r in controls))
    Path(name+'.return.json').write_text(json.dumps(result,indent=2))
    return result
