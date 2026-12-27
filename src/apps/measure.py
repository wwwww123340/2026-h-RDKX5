"""Input only unless --jog-once is given. Compare quadrature and PWM."""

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
from pathlib import Path
import subprocess
import time
import sys
import statistics
import json

ROOT = Path(__file__).resolve().parent


def decode(lines):
    state = int(lines[0].split()[1]) & 3
    pos = 0
    rise = fall = None
    samples, ab = [], []
    lost = invalid = 0
    for seq, line in enumerate(lines[1:],1):
        t,offset,edge,num = map(int,line.split())
        lost = num-seq
        if offset == 8:
            if edge == 1:
                if rise and fall and rise<fall<t and 900000<t-rise<1150000:
                    samples.append((rise,(fall-rise)/(t-rise)))
                rise = t
            else:
                fall = t
        elif offset in (1,0):
            mask = 1 if offset==1 else 2
            new = (state|mask) if edge==1 else (state & ~mask)
            if new==state:
                invalid+=1
                continue
            pos += 1 if (state,new) in ((0,1),(1,3),(3,2),(2,0)) else -1
            state = new
            ab.append((t,pos))
    return samples,ab,lost,invalid


def report(lines, stamps):
    pwm,ab,lost,invalid = decode(lines)
    print('PWM samples, AB transitions, missing, invalid:',len(pwm),len(ab),lost,invalid)
    for label,t in stamps.items():
        ratios=[r for ts,r in pwm if t-180000000<ts<t]
        counts=[p for ts,p in ab if ts<t]
        duty=statistics.median(ratios) if ratios else float('nan')
        print(label,'AB',counts[-1] if counts else 0,'PWM %',round(100*duty,3),'n',len(ratios))


def checkpoint(path, stamps, start, end, expected, tolerance=5):
    # Read only complete lines. The recorder writes buffered output.
    text=path.read_text()
    pwm,ab,lost,bad=decode(text[:text.rfind('\n')].splitlines())
    if lost or bad or not pwm or pwm[-1][0]<stamps[end]-150000000:
        raise RuntimeError('Incomplete encoder data')
    def position(name):
        return next((p for t,p in reversed(ab) if t<=stamps[name]),0)
    delta=position(end)-position(start)
    if abs(delta-expected)>tolerance:
        raise RuntimeError(f'Unexpected {end} displacement {delta}')
    return delta


def main(jog, roundtrip=False):
    if '34120000.gpio' not in str(Path('/sys/bus/gpio/devices/gpiochip4').resolve()):
        raise RuntimeError('Unexpected X5 GPIO mapping')
    if not jog:
        data=subprocess.check_output([str(ROOT/'encoder'),'500'],text=True)
        report(data.splitlines(),{'idle':time.monotonic_ns()})
        return
    from hardware.motor import drive, burst, EN
    from vision.vision import camera, detector, rail
    model=detector()
    with camera() as read:
        for _ in range(3):
            img=read()
            r=rail(img)
            if not r or list(r.candidates(*model.detect(img))):
                raise RuntimeError('Rail not clear')
    name='jog_'+str(time.monotonic_ns())
    stamps={}
    with open(name+'.txt','x') as log:
        proc=subprocess.Popen([str(ROOT/'encoder'),'5100' if roundtrip else '2500'],stdout=log)
        try:
            time.sleep(.35)
            if proc.poll() is not None or Path(log.name).stat().st_size<4096:
                raise RuntimeError('No encoder events')
            stamps['idle']=time.monotonic_ns()
            with drive() as (gpio,wave):
                gpio.output(EN,gpio.HIGH)
                time.sleep(.42)
                stamps['enabled']=time.monotonic_ns()
                if roundtrip:
                    checkpoint(Path(log.name),stamps,'idle','enabled',0,16)
                elapsed=burst(gpio,wave,False,16)
                stamps['stop']=time.monotonic_ns()
                time.sleep(.56)
                stamps['held']=time.monotonic_ns()
                if roundtrip:
                    time.sleep(1.44)
                    stamps['out']=time.monotonic_ns()
                    checkpoint(Path(log.name),stamps,'enabled','out',-20)
                    ret=burst(gpio,wave,True,16)
                    time.sleep(.52)
                    stamps['back']=time.monotonic_ns()
                    checkpoint(Path(log.name),stamps,'enabled','back',0)
                    print('DIR HIGH, seconds',ret)
            time.sleep(.36)
            stamps['released']=time.monotonic_ns()
            print('DIR LOW, seconds',elapsed)
        finally:
            Path(name+'.json').write_text(json.dumps(stamps))
            proc.wait(timeout=4)
    print(name)
    report(Path(name+'.txt').read_text().splitlines(),stamps)


if __name__=='__main__':
    trip=sys.argv[1:]==['--round-trip']
    main(trip or sys.argv[1:]==['--jog-once'],trip)
