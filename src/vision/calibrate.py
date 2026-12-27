"""One unloaded, bounded round trip. Never retries or auto-returns on a fault."""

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
import sys
import time
import cv2
import numpy as np
from vision.vision import rail, detector, camera
from hardware.motor import drive, burst, EN


def main(move=False):
    model = detector()
    with camera() as read:
        def sample(label):
            observations = []
            for i in range(12):
                frame = read()
                if i < 7:
                    continue
                r = rail(frame)
                if r is None or list(r.candidates(*model.detect(frame))):
                    raise RuntimeError('Missing rail or ball present')
                observations.append((r.angle,r.marks[1],r.edge(r.marks[1])))
            values = np.array(observations)
            if np.ptp(values[:,0])>.15 or np.ptp(values[:,1])>5:
                raise RuntimeError('Rail unstable')
            median = np.median(values,axis=0)
            print(label, 'angle / x / y', median.round(3),flush=True)
            cv2.imwrite(label+'.jpg',frame)
            return median

        base = sample('empty')
        if not move:
            return
        with drive() as (gpio,wave):
            gpio.output(EN,gpio.HIGH)
            home = sample('enabled')
            if abs(home[0]-base[0])>.8 or abs(home[1]-base[1])>40:
                raise RuntimeError('Large motion on enable')
            for high,label in [(True,'out'),(False,'back')]:
                print('HIGH' if high else 'LOW',burst(gpio,wave,high,16),flush=True)
                current = sample(label)
                delta = current-home
                if abs(delta[0])>2.2 or abs(delta[1])>65 or abs(delta[2])>50:
                    raise RuntimeError('Outside calibration envelope')
                if high and max(abs(delta[0])/.1,abs(delta[1])/4)<1:
                    raise RuntimeError('No visible response')
                time.sleep(.45)
        sample('released')


if __name__=='__main__':
    main(sys.argv[1:]==['--round-trip'])
