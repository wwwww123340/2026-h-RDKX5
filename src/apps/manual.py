"""Passive calibration. Does not import motor control or configure outputs."""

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
from pathlib import Path
import statistics
import subprocess
import time
from collections import deque
from vision.observe import latest_camera
from vision.vision import detector,rail,ROOT


def main():
    model=detector()
    name='manual_'+str(time.monotonic_ns())
    print(name,flush=True)
    with latest_camera() as frame, open(name+'.csv','x',newline='') as log:
        write=csv.writer(log).writerow
        write(['time','x_mm','duty_percent','angle_change_deg','confidence','middle_px','age_ms',
               'left_x','middle_y','right_x','right_y','slope','width'])
        for _ in range(6):
            frame()
        with open(name+'.edges','xb') as raw,open(name+'.edges','rb') as src:
            with subprocess.Popen([str(ROOT/'encoder'),'130000','live'],stdout=raw) as enc:
                try:
                    time.sleep(.15)
                    if not src.readline().startswith(b'start'):
                        raise RuntimeError('No encoder data')
                    ratios=deque(maxlen=250)
                    rise=fall=0
                    reference=None
                    start=time.monotonic()
                    last=-1
                    print('READY',flush=True)
                    while time.monotonic()-start<120 and enc.poll() is None:
                        ts,img=frame()
                        r=rail(img)
                        valid=list(r.candidates(*model.detect(img))) if r else []
                        ball=valid[0] if len(valid)==1 else None
                        for line in src.readlines():
                            if len(line.split())!=4:
                                continue
                            t,pin,edge,seq=map(int,line.split())
                            if pin!=8:
                                continue
                            if edge==2:
                                fall=t
                            else:
                                if rise<fall<t and 900000<t-rise<1150000:
                                    ratios.append((t/1e9,(fall-rise)/(t-rise)))
                                rise=t
                        # Approximate optical exposure preceding USB decode.
                        near=[v for t,v in ratios if ts-.095<t<ts-.01]
                        value=statistics.median(near) if len(near)>=20 else None
                        if value and reference is None:
                            reference=value
                        theta=round(360*(value-reference),3) if value else None
                        x=round(ball[0],2) if ball else None
                        elapsed=ts-start
                        write([round(elapsed,3),x,round(100*value,5) if value else None,theta,
                               round(ball[3],3) if ball else None,r.marks[1] if r else None,
                               round(1000*(time.monotonic()-ts),1),
                               r.marks[0] if r else None,r.edge(r.marks[1]) if r else None,
                               r.marks[2] if r else None,r.edge(r.marks[2]) if r else None,
                               r.slope if r else None,r.width if r else None])
                        if elapsed-last>=1:
                            print(round(elapsed,1),x,theta,flush=True)
                            last=elapsed
                            log.flush()
                finally:
                    enc.terminate()


if __name__=='__main__':
    main()
