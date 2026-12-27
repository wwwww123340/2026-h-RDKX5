"""Offline checks for servo.py. No hardware, no files written."""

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
FIXTURES = _ROOT / 'data' / 'fixtures'
SERVICES = _ROOT / 'services'
from math import copysign
from control.servo import InnerServo, OuterLoop, COUNTS_PER_STEP, DEG_PER_COUNT


def sim_inner(kp=None, kd=None, goal_deg=5.):
    inner = InnerServo(**({} if kp is None else {'kp': kp}), **({} if kd is None else {'kd': kd}))
    goal = goal_deg / DEG_PER_COUNT
    pos = 0
    rows = []
    for i in range(120):
        n, info = inner.command(.01, pos, goal)
        pos += n * COUNTS_PER_STEP
        rows.append((i * .01, pos, n))
    rise = next((t for t, p, _ in rows if abs(p - goal) <= 3), None)
    peak = max(p for _, p, _ in rows)
    settle = next((t for t in (r[0] for r in rows)
                   if all(abs(p - goal) <= 1.5 for tt, p, _ in rows if tt >= t)), None)
    print(f'inner {goal_deg} deg: rise_to_3counts={rise}, settle_1.5={settle}, '
          f'overshoot_counts={peak - goal:.2f}, final={pos:.2f}')
    assert rise is not None and rise <= .10, 'step response slower than 100 ms'
    assert peak - goal <= 4.5, 'overshoot too large'
    return rows


def sim_outer(x0_mm=10., stiction=58., kinetic=3., gain=1.8, seconds=8., latency=.04,
              target_mm=0.):
    """Measured rail plant: sticky breakaway, low rolling friction and only
    ~1.6-1.8 mm/s^2 of ball acceleration per motor count."""
    inner = InnerServo()
    outer = OuterLoop(target_mm=target_mm)
    outer.reset()
    pos = 0.
    x, v = x0_mm, 0.
    hist = [(0., x)]
    rows = []
    dt = .01
    next_frame = 0.
    for i in range(int(seconds / dt)):
        t = i * dt
        if t + 1e-9 >= next_frame:
            t_meas = t - latency
            j = max(0, min(len(hist) - 1, int(round(t_meas / dt))))
            goal, info = outer.update(hist[j][1], t, t)
            next_frame += 1 / 30.
        n, _ = inner.command(dt, pos, goal)
        pos += n * COUNTS_PER_STEP
        if abs(v) < 1e-9:
            if abs(pos) > stiction:
                v = copysign((abs(pos) - kinetic) * gain * dt, pos)
        else:
            a = (pos - copysign(kinetic, v)) * gain
            nv = v + a * dt
            v = 0. if v * nv <= 0 else nv
        x += v * dt
        hist.append((t + dt, x))
        rows.append((t, x, v, pos, goal, outer.phase))
    tail = [r[1] - target_mm for r in rows if r[0] >= seconds - 2.5]
    maxerr = max(abs(r[1] - target_mm) for r in rows)
    print(f'outer: start {x0_mm:+.1f} target {target_mm:+.1f} end {x:+.2f} '
          f'err {x - target_mm:+.2f} tail [{min(tail):+.2f},{max(tail):+.2f}] '
          f'max|err| {maxerr:.2f} phase {outer.phase}')
    assert abs(x - target_mm) <= 2.0 and max(map(abs, tail)) <= 2.1, \
        'outer loop did not settle in deadband'
    assert maxerr <= abs(x0_mm - target_mm) + .3, 'outer loop overshot start range'
    return rows


if __name__ == '__main__':
    sim_inner()
    for x0 in (+3., -3., +7., -7., +15., -15., +30., -30.):
        sim_outer(x0)
    for x0 in (+18., -18., +30., -30.):
        sim_outer(x0, stiction=70.)
    # Arbitrary target: same coordinate as camera x (left negative, right positive)
    for x0, tgt in ((10., 25.), (-10., -25.), (-30., 20.), (30., -20.),
                    (4., 4.9), (-20., -15.), (-5., 8.)):
        sim_outer(x0, seconds=9., target_mm=tgt)
    print('all servo checks passed')
