"""Passive release-angle recording. No motor imports or output pins."""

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
import argparse
from pathlib import Path
from statistics import median
import subprocess
import time
from vision.vision_stream import stream
from hardware.shaft import ROOT


def capture(side='left'):
    sign={'left':-1,'right':1}[side]
    if '34120000.gpio' not in str(Path('/sys/bus/gpio/devices/gpiochip4').resolve()):
        raise RuntimeError('Unexpected encoder mapping')
    prefix='release_'+str(time.monotonic_ns())
    print(prefix,flush=True)
    with stream(prefix,hybrid=True,profile='medium') as read:
        read()
        with open(prefix+'.edges','xb') as log, subprocess.Popen(
                [str(ROOT/'encoder'),'108000','live'],stdout=log) as proc:
            try:
                start=time.monotonic()
                baseline=[]
                while time.monotonic()-start<2.1:
                    item=read()
                    if item.status=='ok' and item.x is not None:
                        baseline.append(item.x)
                if proc.poll() is not None or log.tell()<30000:
                    raise RuntimeError('No encoder signal')
                if (len(baseline)<50 or max(baseline)-min(baseline)>.5 or
                        not 12<sign*median(baseline)<24):
                    raise RuntimeError(f'Need a stable {side} start 12 to 24 mm from center')
                x0=median(baseline)
                print('READY',side,x0,flush=True)
                deadline=start+98
                last=start
                streak=0
                hit=False
                while time.monotonic()<deadline and proc.poll() is None:
                    item=read()
                    if hit:
                        continue
                    valid=(item.status=='ok' and item.x is not None and
                           (x0-item.x)*sign>=1.)
                    streak=(streak+1 if item.stamp-last<=.095 else 1) if valid else 0
                    last=item.stamp
                    if streak>=3:
                        print('MOTION',item.seq,item.x,flush=True)
                        hit=True
                        deadline=time.monotonic()+7
                if not hit:
                    print('No confirmed roll of 1 mm toward center',flush=True)
            finally:
                if proc.poll() is None:
                    proc.terminate()
                proc.wait()


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--side',choices=['left','right'],default='left',
                        help='Side of the starting position, not the direction of motion')
    capture(parser.parse_args().side)
