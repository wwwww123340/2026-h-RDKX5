"""Two-rate ball/shaft control. No I/O and no background motor commands."""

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
from math import copysign, isfinite, sqrt

from recenter import PredictiveReturn, MAX_COUNTS, command

# Idle encoder check interval. During a burst the 80 Hz native window owns STEP.
POLL_S = .010
MAX_AGE_S = .095
# Reserve 2 ms for DIR setup and 1 ms for starting the timed window.
# This is a scheduling estimate. Recheck actual timestamps on every tick.
BURST_ALLOWANCE_S = .003


class Cascade(PredictiveReturn):
    """A new ball measurement changes the goal. Shaft ticks track that goal."""
    def __init__(self, start, *, nine=False, plus_one=False):
        super().__init__(start, nine=nine, plus_one=plus_one)
        self.nine = nine or plus_one
        self.plus_one = plus_one
        self.stamp = None
        self.goal = 0
        self.phase = 'waiting'
        self.release_at = None
        self.stop_mm = None
        self.ready = False

    def moving_target(self, x, v, pos, age):
        if not self.nine:
            return super().moving_target(x,v,pos,age)
        # At 9 cm avoid driving into a full tilt reversal. Cap the speed
        # by available braking distance, then taper it linearly near zero.
        forecast = self.predict(x,v,pos,age)
        toward = -copysign(1.,x)
        reference = min(1.4*abs(x),sqrt(2*self.BRAKE_ACCEL*abs(x)))
        demand = 2.6*(reference-toward*forecast)
        if v*toward>0 and self.stop_mm>=abs(x):
            demand = min(demand,-3.)
        return toward*max(-16.,min(16.,demand))

    def observe(self, x, v, pos, elapsed, remaining, stamp, now, ready):
        if self.stamp is not None and not 0 < stamp-self.stamp <= MAX_AGE_S:
            raise RuntimeError('Missing or repeated ball measurement')
        self.stamp = stamp
        self.ready = ready
        goal, phase = super().update(x,v,pos,elapsed,remaining,age=now-stamp)
        if phase == 'start':
            # Use the original 23 counts/s ramp through the last part too.
            # Do not advance by more than one small burst beyond measured tilt.
            direction = -copysign(1., self.start)
            ramp = min(self.limit, 15+23*elapsed, max(0.,direction*pos)+4)
            goal = direction*ramp if self.plus_one else round(direction*ramp)
        elif phase in ('brake','return'):
            if self.release_at is None:
                self.release_at = elapsed
            # Stop adding launch tilt on the very first indication of rolling.
            # Allow reverse braking immediately, even during this short unload.
            if elapsed-self.release_at < .065 and goal*self.start <= 0:
                goal,phase = 0,'unload'
        self.goal, self.phase = goal,phase

    def tick(self, pos, elapsed, remaining, now):
        """Absolute shaft counts. The caller also checks A/B against PWM and travel."""
        if not all(map(isfinite,(pos,elapsed,remaining,now))) or not -45<=pos<=self.high:
            raise RuntimeError('Invalid shaft feedback')
        if self.stamp is None or not 0 <= now-self.stamp <= MAX_AGE_S:
            raise RuntimeError('Stale ball measurement')
        if not self.rolling and elapsed >= (2.25 if self.limit>MAX_COUNTS else 1.65):
            self.stop = 'no_motion'
        if remaining < .85 and not self.stop:
            self.stop = 'finish'
        if self.stop:
            self.goal,self.phase,self.stop_mm = 0,self.stop,None
        if not self.ready or remaining <= .05:
            return 0
        # Saturated proportional position loop with a 2.5 count deadband.
        # Short windows bound the wait to re-read the encoder after a reversal.
        steps = max(-3,min(3,command(self.goal,pos)))
        # Last nine counts (about 0.79 shaft degrees) are the fine approach.
        fine_launch = self.phase=='start' and abs(pos)>(30 if self.plus_one else self.limit-9)
        if abs(steps)==3 and (fine_launch or not self.can_finish(steps,now)):
            steps = 2 if steps>0 else -2
        if steps and not self.can_finish(steps,now):
            return 0
        return steps

    def can_finish(self, steps, now):
        window = (abs(steps)-.5)/80 + BURST_ALLOWANCE_S
        return (self.stamp is not None and 0 <= now-self.stamp <= MAX_AGE_S-window
                and 2 <= abs(steps) <= 3)
