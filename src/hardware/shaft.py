"""Shared shaft reference and input-only GPIO event recorder."""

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
import os
import statistics
import subprocess
import time
from collections import deque
from contextlib import contextmanager
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]  # 仓库/部署根目录（板端含 encoder、service）

# Median of 120 stable PWM readings in level_capture.csv. This is the
# user-selected shaft reference, independent of the optical 0 mm mark.
LEVEL_DUTY = .60576861


def ordered(lines,previous,allow_gap=False):
    events=[tuple(map(int,line.split())) for line in lines]
    events.sort(key=lambda e:e[3])
    want=previous+1
    for event in events:
        n=event[3]
        if n!=want and not allow_gap:
            raise RuntimeError(f'Encoder gap: expected {want}, received {n}')
        want=n+1
    return events


@contextmanager
def encoder(trace=None,*,duration_ms=15000):
    if duration_ms not in (15000,45000,90000):
        raise ValueError('Unexpected encoder session length')
    if '34120000.gpio' not in str(Path('/sys/bus/gpio/devices/gpiochip4').resolve()):
        raise RuntimeError('Unexpected encoder mapping')
    with subprocess.Popen([str(ROOT/'encoder'),str(duration_ms),'live'],stdout=subprocess.PIPE,
                          bufsize=0) as proc:
        raw=bytearray()
        try:
            raw.extend(proc.stdout.readline())
            state=int(raw.split()[1])&3
            os.set_blocking(proc.stdout.fileno(),False)
            pending=b''
            count=seq=rise=fall=0
            pulses=deque(maxlen=41)
            def read():
                nonlocal state,pending,count,seq,rise,fall
                chunk=proc.stdout.read(131072) or b''
                raw.extend(chunk)
                pending+=chunk
                *lines,pending=pending.split(b'\n')
                for t,pin,edge,n in ordered(lines,seq,True):
                    if n!=seq+1:
                        lost=n-seq-1
                        read.gaps+=lost
                        read.last_gap=(seq+1,n)
                        if read.gaps>24:
                            raise RuntimeError(f'Encoder lost {read.gaps} events, '
                                               f'last gap {seq+1}->{n}')
                        if t-read.warned>2_000_000_000:
                            read.warned=t
                            print(f'Encoder gap tolerated: expected {seq+1}, '
                                  f'received {n}',flush=True)
                    seq=n
                    if pin in (0,1):
                        mask=1 if pin==1 else 2
                        new=state|mask if edge==1 else state & ~mask
                        if new==state:
                            raise RuntimeError('Invalid AB transition')
                        count+=1 if (state,new) in ((0,1),(1,3),(3,2),(2,0)) else -1
                        state=new
                        read.low=min(read.low,count)
                        read.high=max(read.high,count)
                    elif pin==8 and edge==2:
                        fall=t
                    elif pin==8:
                        if rise<fall<t and 900000<t-rise<1150000:
                            pulses.append((t,(fall-rise)/(t-rise)))
                        rise=t
                if len(pulses)<15 or time.monotonic_ns()-pulses[-1][0]>25000000:
                    raise RuntimeError('No fresh encoder PWM')
                return count,statistics.median(r for _,r in pulses)
            read.low=read.high=0
            read.gaps=0
            read.last_gap=None
            read.warned=0
            time.sleep(.085)
            yield read
        finally:
            proc.terminate()
            if trace:
                Path(trace).write_bytes(raw)
