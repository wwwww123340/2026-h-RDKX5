"""Offline comparison of ball error and shaft response after the handoff."""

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
import statistics
from pathlib import Path


def response(control,home,timing):
    if not control or not home or home[-1]['phase']!='verify':
        return {'reason':'No verified transition to center control'}
    # The timing log contains completed PWM windows, not actual STEP edges.
    requested=[abs(int(r['step'])) for r in home if int(r['step'])]
    windows=[int(r['steps']) for r in timing]
    if windows[:len(requested)]!=requested:
        raise ValueError('Homing and PWM logs disagree')
    active=windows[len(requested):]
    planned=[abs(int(r['burst'])) for r in control if int(r['burst'])]
    if planned[:len(active)]!=active:
        raise ValueError('Control and PWM logs disagree')
    first=next((i for i,r in enumerate(control) if int(r['burst'])),len(control)-1)
    start=control[max(0,first-4):first+1] if active else control[:5]
    end=[r for r in control if float(r['t'])>=float(control[-1]['t'])-.5]
    def median(rows,key):
        return statistics.median(float(r[key]) for r in rows)
    a,b=median(start,'x_mm'),median(end,'x_mm')
    return dict(home_window_steps=sum(requested),control_window_steps=sum(active),
                control_windows=len(active),start_mm=round(a,3),end_mm=round(b,3),
                reduction_mm=round(abs(a)-abs(b),3),
                shaft_change_deg=round((median(end,'ab')-median(start,'ab'))*360/4096,3))


def report(name):
    def load(suffix):
        with Path(str(name)+suffix).open(newline='') as f:
            return list(csv.DictReader(f))
    result=response(load(''),load('.home.csv'),load('.timing.csv'))
    result['status']=Path(str(name)+'.status').read_text().strip()
    return result


if __name__=='__main__':
    import sys
    print(json.dumps(report(sys.argv[1]),indent=2))
