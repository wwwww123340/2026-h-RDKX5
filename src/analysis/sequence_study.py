"""Offline checks for the monitor's +50 to -50 mm button. No device I/O."""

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
from statistics import mean

from control.servo import InnerServo, OuterLoop, SmoothReturn, FastReturn, COUNTS_PER_DEG, COUNTS_PER_STEP


def finish_report(filename):
    """Offline 10 mm acceptance. Keep entry, controller hold and last pulse separate."""
    from tools.sequence_score import from_log
    result = from_log(filename)
    zero = entry = hold = end = None
    with open(filename, newline='') as f:
        for row in csv.DictReader(f):
            if row['phase'] == 'released':
                break
            if zero is None and int(row['steps']):
                zero = float(row['t_s'])
            if zero is None or not int(row['fresh']):
                continue
            end = float(row['t_s']) - zero
            if float(row['target_mm']) != -50 or abs(float(row['x_mm']) + 50) > 10:
                entry = hold = None
                continue
            if entry is None:
                entry = end
            if row['phase'] != 'center':
                hold = None
            elif hold is None:
                hold = end
    if hold is not None and end - hold < 1.:
        hold = None
    error = abs(result['final_mm'] + 50.)
    return dict(right_s=result['right_s'],
                entry10_s=None if entry is None else round(entry, 4),
                hold_s=None if hold is None else round(hold, 4),
                last_step_s=result['last_step_s'], final_mm=result['final_mm'],
                abs_error_mm=round(error, 3), final_within10=error <= 10.)


def profile(smooth, fast=False):
    policy = FastReturn if fast else (SmoothReturn if smooth else OuterLoop)
    return policy(
        target_mm=50, brake=False, limit_counts=(9.5 if smooth else 10.5)*COUNTS_PER_DEG,
        brake_accel=70, brake_margin=1.5, brake_near_mm=6, vmax_ball=58 if fast else 45,
        kv_ball=6, roll_gain=1.8, ki=8, bias_max=55, kick_max=156 if smooth else 195,
        deadband_mm=2 if smooth else 6.5, hyst_mm=.5 if smooth else 1,
        kp=8 if smooth else 15, kd=3 if smooth else 2.2)


def simulate(smooth, start, gain, delay, right, left, friction=60, *, fast=False, timing=None):
    inner, outer = InnerServo(), profile(smooth, fast)
    window = 2.5 if fast else (3. if smooth else 4.5)
    first_step = None
    last_out = last_step = 0.
    x = start
    pos = v = goal = 0.
    history = deque([start]*(delay+1), maxlen=delay+1)
    hits = flips = last_n = 0
    peak = x
    overshoot = 0.
    jump = 0.
    stamp = 0.
    tail = []
    change = None
    prev = x
    for i in range(2500):
        now = i*.01
        old = goal
        history.append(x)
        if now+1e-8 >= stamp:
            seen = history[0]+.12*sin(79*now)+.06*sin(143*now)
            try:
                goal, _ = outer.update(seen, now-delay*.01, now)
            except RuntimeError:
                return 'stuck', peak, flips, jump, overshoot
            if change is None:
                hits = hits+1 if abs(seen-50) <= window else 0
                if hits>=2 or ((prev-50)*(seen-50)<=0 and prev!=seen):
                    change = now
                    outer.set_target(-50)
                    goal = outer.goal
                elif now >= 16:
                    return 'miss', peak, flips, jump, overshoot
            prev = seen
            stamp += 1/30
        if smooth:
            outer.observe_shaft(now, round(pos))
            goal = outer.shaft_goal(.01, now-outer.last_t)
        if change is not None and now-change < .4:
            jump = max(jump, abs(goal-old)/COUNTS_PER_DEG)
        n, _ = inner.command(.01, round(pos), goal)
        if n:
            if first_step is None:
                first_step = now
            last_step = now
        if abs(x+50)>2:
            last_out = now
        if i >= 2300 and n:
            flips += int(last_n*n<0)
            last_n = n
        pos += COUNTS_PER_STEP*n
        # Hypothetical slope on each side and the rough patch from single_study.
        effort = pos + left*max(0., min(1., (-x-30)/10)) - right*max(0., min(1., (x-22)/15))
        rough = -45 <= x <= -41
        threshold = friction + (20 if rough else 0)
        if v or abs(effort) > threshold:
            acc = effort*gain - copysign(18. if rough else 6., v or effort)
            new = v + acc*.01
            v = 0. if new*v<0 and abs(effort)<threshold else new
            x += .01*v
        peak = max(peak, x)
        overshoot = max(overshoot, -50.-x)
        if abs(x)>60 or abs(pos)>200 or abs(v)>160:
            return 'guard', peak, flips, jump, overshoot
        if i >= 2300:
            tail.append(abs(x+50))
    if timing is not None and first_step is not None and max(tail) <= 2:
        timing.update(settled=last_out+.01-first_step, last_step=last_step-first_step)
    return ('within2' if max(tail)<=2 else 'within5' if max(tail)<=5 else 'outside',
            peak, flips, jump, overshoot)


def timed_study(fast):
    cases = product((1.3, 1.8), (2, 4, 6), (0, 25, 45), (45, 70))
    counts = Counter()
    for params in cases:
        timing = {}
        result, peak, _, _, overshoot = simulate(True, -1.08, *params, fast=fast, timing=timing)
        counts[result] += 1
        if 50 <= peak <= 53 and overshoot <= 3 and timing.get('settled', 26) <= 5:
            counts['pass5'] += 1
            if timing['last_step'] <= 5:
                counts['also_quiet_by_5'] += 1
            if timing['settled'] <= 4.5:
                counts['pass4.5'] += 1
                if timing['last_step'] <= 4.5:
                    counts['also_quiet_by_4.5'] += 1
    print('36 virtual cases, fast', fast, counts)
    return counts


def study(smooth):
    cases = product((-.27, 27), (1.3, 1.8), (2, 4, 6), (0, 25, 45), (45, 70))
    data = [simulate(smooth, *p) for p in cases]
    peaks = [i[1] for i in data]
    print('smooth', smooth, Counter(i[0] for i in data),
          'right min, mean, max / below 50 / above 56',
          *(round(v, 2) for v in (min(peaks), mean(peaks), max(peaks))),
          sum(p<50 for p in peaks), sum(p>56 for p in peaks),
          'max switch step (deg)', round(max(i[3] for i in data), 3),
          'max left overshoot (mm)', round(max(i[4] for i in data), 3),
          'mean tail reversals', round(mean(i[2] for i in data), 2))


def replay_switch(filename):
    """Replay the original approach through the switch, without a plant model.

    The old ball path is fixed. Compare demand continuity only. Use camera
    capture times for velocity and the logged tick spacing for the slew limit.
    """
    with open(filename + '.camera.vision.csv', newline='') as f:
        frames = {r['seq']: float(r['read_s']) for r in csv.DictReader(f)}
    with open(filename, newline='') as f:
        rows = [r for r in csv.DictReader(f) if r['x_mm']]
    end = next(float(r['t_s']) for r in rows if float(r['target_mm']) == -50) + .5
    offset = min(float(r['t_s']) - frames[r['frame_seq']]
                 for r in rows if r['fresh'] == '1') - .018
    outer = profile(True)
    outer.reset(float(rows[0]['pos_counts']))
    last = old = new = 0.
    old_jump = new_jump = 0.
    hits = 0
    prev = float(rows[0]['x_mm'])
    switch = None
    for r in rows:
        now = float(r['t_s'])
        if now > end:
            break
        if r['fresh'] == '1':
            x = float(r['x_mm'])
            stamp = frames[r['frame_seq']] + offset
            outer.update(x, stamp, now)
            hits = hits + 1 if abs(x-50) <= 3 else 0
            if switch is None and (hits >= 2 or ((prev-50)*(x-50)<=0 and x!=prev)):
                switch = now
                outer.set_target(-50)
            prev = x
        outer.observe_shaft(now, float(r['pos_counts']))
        angle = outer.shaft_goal(max(.004, now-last), now-outer.last_t) / COUNTS_PER_DEG
        if now >= end - .6:
            old_jump = max(old_jump, abs(float(r['goal_deg']) - old))
            new_jump = max(new_jump, abs(angle - new))
        old, new, last = float(r['goal_deg']), angle, now
    print('fixed-trace switch time', switch, 'peak goal step (deg), original/replay',
          round(old_jump, 3), round(new_jump, 3))


if __name__ == '__main__':
    if sys.argv[1:2] == ['--finish']:
        for filename in sys.argv[2:]:
            print(filename, finish_report(filename))
        sys.exit(0)
    study(False)
    study(True)
    timed_study(False)
    timed_study(True)
    for filename in sys.argv[1:]:
        replay_switch(filename)
