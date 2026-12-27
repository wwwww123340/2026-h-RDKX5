"""X5 camera + anonymous memory timing only. No GPIO, no motor driver."""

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
import ctypes
import csv
import os
from pathlib import Path
import subprocess
import tempfile
import time

ROOT=Path(__file__).resolve().parent
RATES=(80,100,120,160)


def build(folder,hz):
    # Isolated test binaries, never overwrite the production 80 Hz library.
    src=(ROOT/'hardware'/'pulse_window.c').read_text()
    if src.count('period=12500000;')!=1 or src.count('+5000000)')!=1:
        raise ValueError('Check PWM source before adapting timing')
    period=round(1e9/hz)
    src=src.replace('period=12500000;',f'period={period};')
    src=src.replace('+5000000)','+period*2/5)')
    binary=Path(folder)/f'ram_{hz}.so'
    subprocess.run(['gcc','-O2','-Wall','-Wextra','-Werror','-shared','-fPIC','-x','c',
                    '-','-o',str(binary)],input=src,text=True,check=True)
    call=ctypes.CDLL(str(binary)).pulse_window
    call.argtypes=[ctypes.c_int,ctypes.c_int,ctypes.POINTER(ctypes.c_int64)]
    call.restype=ctypes.c_int
    return call


def measure(output,repeats=16):
    from vision_stream import stream
    with tempfile.TemporaryDirectory() as d,open(output,'x',newline='') as f:
        functions={hz:build(d,hz) for hz in RATES}
        w=csv.writer(f)
        w.writerow(['round','hz','index','steps','elapsed_ms','interval_ms','window_ms',
                    'lateness_ms','seq_gap','next_age_ms','error'])
        fd=os.memfd_create('return-timing-only')
        try:
            os.pwrite(fd,b'0',0)
            with stream(str(output)+'.camera',hybrid=True,profile='medium') as read:
                for _ in range(10):
                    read()
                for rep in range(repeats):
                    k=rep%len(RATES)
                    for hz in RATES[k:]+RATES[:k]:
                        # Replay the ten return windows of trial 2668454921051.
                        frame=read()
                        start=prev=time.monotonic()
                        for j,n in enumerate([4]*9+[2]):
                            # The old logs give about 4.5 ms of non-window
                            # work per burst including DIR setup and processing.
                            time.sleep(.002)
                            times=(ctypes.c_int64*3)()
                            err=functions[hz](fd,n,times)
                            if os.pread(fd,1,0)!=b'0':
                                raise RuntimeError('RAM flag did not reset')
                            nxt=read()
                            time.sleep(.0025)
                            now=time.monotonic()
                            w.writerow([rep,hz,j,n,(now-start)*1000,(now-prev)*1000,
                                        times[2]/1e6,times[2]/1e6-(n-.5)*1000/hz,
                                        nxt.seq-frame.seq-1,(now-nxt.stamp)*1000,err])
                            prev,frame=now,nxt
                    f.flush()
                    print('Round',rep+1,flush=True)
        finally:
            os.close(fd)


if __name__=='__main__':
    import sys
    measure(sys.argv[1])
