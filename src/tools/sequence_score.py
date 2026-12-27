"""Score a completed +50 to -50 run from fresh camera rows before release."""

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
from math import isfinite
from pathlib import Path
import sys


def score(rows):
    zero = end = last_step = previous = None
    right = left = settled = None
    peak, low, gap, final = -float('inf'), float('inf'), 0., None
    for row in rows:
        if row['phase'] == 'released':
            break
        t = float(row['t_s'])
        if not isfinite(t) or (end is not None and t < end):
            raise ValueError('Invalid time')
        end = t
        if int(row['steps']):
            if zero is None:
                zero = previous = t
            last_step = t - zero
        if zero is None or not int(row['fresh']):
            continue
        x = float(row['x_mm'])
        if not isfinite(x):
            raise ValueError('Invalid position')
        gap = max(gap, t - previous)
        previous, final = t, x
        peak, low = max(peak, x), min(low, x)
        if x >= 50 and right is None:
            right = t - zero
        if float(row['target_mm']) == -50:
            if x <= -50 and left is None:
                left = t - zero
            if abs(x + 50) > 2:
                settled = None
            elif settled is None:
                settled = t - zero
    if final is None:
        raise ValueError('No active sequence measurements')
    gap = max(gap, end - previous)
    # A single good frame right at the end cannot demonstrate a stable hold.
    if settled is not None and previous - zero - settled < 1.:
        settled = None
    passed = (right is not None and settled is not None and right < settled
              and settled <= 5. and peak <= 53 and low >= -53)
    def seconds(value):
        return round(value, 4) if value is not None else -1
    return dict(right_s=seconds(right), left_s=seconds(left), settled_s=seconds(settled),
                last_step_s=seconds(last_step), right_max=peak, left_min=low,
                final_mm=final, max_gap_ms=round(1000*gap, 1), pass5=int(passed))


def from_log(filename):
    if Path(str(filename)+'.status').read_text().strip() != 'Finished':
        raise ValueError('Incomplete trial')
    with open(filename, newline='') as f:
        return score(csv.DictReader(f))


if __name__ == '__main__':
    for filename in sys.argv[1:]:
        print(filename, json.dumps(from_log(filename)))
