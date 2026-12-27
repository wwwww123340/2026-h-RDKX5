"""One return to the stored shaft position. Default and --watch are read-only."""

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
import csv
from math import ceil, isfinite
import signal
import statistics
import subprocess
import time

from apps.measure import decode
from shaft import LEVEL_DUTY, ROOT, encoder, ordered

COUNTS = 4096
# Operator asked for automatic return from up to +/-20 shaft degrees.
# Keep only a small software reserve above that for enable transients.
# This is close to the confirmed mechanical clearance; trial limits stay separate.
START_LIMIT = 20 * COUNTS/360
ANGLE_LIMIT = 21.5 * COUNTS/360
# Automatic runs must leave room for outward engagement inside the known
# +/-20 degree clearance. Keep the v3 manual calibration bounds separate.
AUTO_START_LIMIT = 15 * COUNTS/360
ENABLE_PEAK = 36  # +/-3.16 deg, observed peak 34 before any step
PATH_MARGIN = 16
TOLERANCE = 3
# Enabled verification stays at TOLERANCE. After EN is released the mechanism
# springs back about 3 counts; accept the resting position within 6 counts so a
# physically completed return is not reported as failed on every cycle.
REST_TOLERANCE = 6
NOMINAL_COUNTS = 1.28
# Run 2202748504801: 122 net counts for 32 four-step requests.
# This models requests, not the unknown number of electrical STEP edges.
MIN_PLANNING_RATE = .95


def error(duty):
    if not isfinite(duty) or not 0 < duty < 1:
        raise RuntimeError('Invalid duty')
    return (duty - LEVEL_DUTY) * COUNTS


def classify(lines):
    """Classify a 400 ms recorder window. Malformed data never means off."""
    if not lines or not lines[0].startswith('start '):
        raise RuntimeError('Recorder did not start')
    try:
        events = ordered(lines[1:], 0)
    except RuntimeError:
        # A fresh GPIO request occasionally starts at sequence 2. Discard
        # this entire observation; it is neither quiet nor valid PWM.
        return 'unstable', None
    if not any(pin == 8 for _,pin,_,_ in events):
        return 'quiet', None
    pwm, ab, lost, invalid = decode(lines)
    if lost or invalid or ab or len(pwm) < 360:
        return 'unstable', None
    if any(not 900000 < b[0]-a[0] < 1150000 for a,b in zip(pwm,pwm[1:])):
        return 'unstable', None
    values = [statistics.median(d for _,d in pwm[i:i+40])
              for i in range(0,len(pwm)-39,40)]
    if (max(values)-min(values))*COUNTS > 4:
        return 'unstable', None
    return 'stable', statistics.median(values)


class Cycle:
    """Consume one sustained off-to-on transition, never initial high."""
    def __init__(self):
        self.quiet = self.pending = 0
        self.stable = []

    def feed(self, state, duty):
        if state == 'quiet':
            self.quiet = min(5,self.quiet+1)
            self.pending = 0
            self.stable.clear()
            return None
        if self.quiet < 5:
            self.quiet = 0
            return None
        self.pending += 1
        if self.pending > 10:
            self.__init__()
            return None
        if state != 'stable':
            self.stable.clear()
            return None
        self.stable.append(duty)
        if (max(self.stable)-min(self.stable))*COUNTS > 4:
            self.stable = [duty]
        if len(self.stable) < 4:
            return None
        result = statistics.median(self.stable)
        self.__init__()
        return result


def watch(seconds):
    cycle = Cycle()
    previous = None
    start = time.monotonic()
    while not seconds or time.monotonic()-start < seconds:
        t = time.monotonic()
        lines = subprocess.check_output([str(ROOT/'encoder'),'400'],text=True,timeout=1)
        if not .37 <= time.monotonic()-t <= .65:
            raise RuntimeError('Unreliable sampling interval')
        state, duty = classify(lines.splitlines())
        if previous != state:
            print('PWM',state,round(duty*100,5) if duty else '',flush=True)
            previous = state
        trigger = cycle.feed(state,duty)
        if trigger is not None:
            return trigger
    raise TimeoutError('No complete encoder power cycle')


def check(read, origin, bounds=None):
    ab,duty = read()
    pos = error(duty)
    # Track both the absolute angle and every AB excursion from the start.
    if max(abs(pos),abs(origin+read.low),abs(origin+read.high)) > ANGLE_LIMIT:
        raise RuntimeError('Shaft reserve reached')
    if abs(pos-origin-ab)>4:
        raise RuntimeError('AB/PWM disagreement')
    if bounds is None:
        bounds=(min(0,origin)-PATH_MARGIN,max(0,origin)+PATH_MARGIN)
    low,high=bounds
    if min(pos,origin+read.low)<low or max(pos,origin+read.high)>high:
        raise RuntimeError('Deviation from return path')
    return ab,pos


def engagement(read,origin,log):
    """Observe alignment with STEP stopped. No motion allowed until stable."""
    bounds=(origin-ENABLE_PEAK,origin+ENABLE_PEAK)
    samples=[]
    for _ in range(6):
        time.sleep(.05)
        ab,pos=check(read,origin,bounds)
        log.writerow(['engage',ab,pos,0])
        samples.append((ab,pos))
        if len(samples)<3:
            continue
        counts,positions=zip(*samples[-3:])
        if max(counts)-min(counts)>1 or max(positions)-min(positions)>3:
            continue
        # Reject large transients that reverse rather than settle nearby.
        if read.low<min(0,ab)-10 or read.high>max(0,ab)+10:
            raise RuntimeError('Excessive enable rebound')
        # Preserve the complete excursion history. After alignment allow only
        # four more counts outward and keep the original zero-crossing guard.
        low=min(-PATH_MARGIN,origin+read.low-4)
        high=max(PATH_MARGIN,origin+read.high+4)
        return pos,(low,high)
    raise RuntimeError('Unstable enable position')


def initial(read, expected=None):
    values=[]
    for _ in range(6):
        time.sleep(.04)
        ab,duty=read()
        values.append(error(duty))
        if ab or read.low or read.high or max(values)-min(values)>4:
            raise RuntimeError('Moving shaft or unstable encoder')
    origin=statistics.median(values)
    if expected is not None and abs(origin-error(expected))>3:
        raise RuntimeError('Position changed after power detection')
    if max(map(abs,values))>START_LIMIT:
        raise RuntimeError(f'Outside homing range: {origin*360/COUNTS:+.3f} deg')
    return origin


def correction(pos):
    if abs(pos)<=TOLERANCE:
        return 0
    steps=4 if abs(pos)>12 else 2
    return -steps if pos>0 else steps


def preview(origin):
    """Nominal motion only. Real bursts re-evaluate the measured angle."""
    pos=origin
    steps=[]
    while (n:=correction(pos)):
        steps.append(n)
        pos+=n*NOMINAL_COUNTS
    return steps,pos


def pulse_budget(aligned, start_ab, used, ab, pos):
    """Credit only verified net movement toward zero, never reversals."""
    rate=NOMINAL_COUNTS
    if used>=32:
        direction=1 if aligned>0 else -1
        net=min((start_ab-ab)*direction,(aligned-pos)*direction,
                abs(aligned)-abs(pos))
        if net < .8*used:
            raise RuntimeError('Insufficient verified shaft progress')
        rate=max(MIN_PLANNING_RATE,min(rate,net/used))
    return ceil(abs(aligned)/rate)+12


def move(read, origin, step, log):
    """Small, separated bursts; all decisions use new encoder readings."""
    used=stalled=settled=0
    previous=None
    aligned,bounds=engagement(read,origin,log)
    start_ab=None
    for _ in range(75):
        time.sleep(.065)
        ab,pos=check(read,origin,bounds)
        if start_ab is None:
            start_ab=ab
        if previous:
            old,n=previous
            progress=(ab-old)*(1 if n>0 else -1)
            stalled=stalled+1 if progress==0 else 0
            if progress<0 or progress>abs(n)*NOMINAL_COUNTS+3 or stalled>=2:
                raise RuntimeError('Unexpected response to steps')
            previous=None
        if abs(pos)<=TOLERANCE:
            log.writerow(['verify',ab,pos,0])
            settled+=1
            if settled>=5:
                return bounds
            continue
        settled=0
        n=correction(pos)
        budget=pulse_budget(aligned,start_ab,used,ab,pos)
        if used+abs(n)>budget:
            raise RuntimeError(f'Pulse budget reached: {used} used, request {abs(n)}, limit {budget}')
        delta=n*NOMINAL_COUNTS
        if (abs(pos+delta)>=abs(pos) or abs(origin+ab+delta)>ANGLE_LIMIT
                or not bounds[0]<=origin+ab+delta<=bounds[1]):
            raise RuntimeError('Insufficient remaining travel')
        log.writerow(['move',ab,pos,n])
        step(n)
        used+=abs(n)
        previous=ab,n
    raise RuntimeError('Failed to settle')


def boot_check(read):
    """Read the startup state without enabling anything."""
    try:
        origin=initial(read)
    except RuntimeError as exc:
        return None, str(exc)
    return origin, None


def boot_once(arm=False, hold_seconds=0):
    """One attempt from the state present at startup. Returns False if skipped."""
    with encoder(None) as read:
        origin, reason=boot_check(read)
    if origin is None:
        print(f'Boot homing skipped: {reason}', flush=True)
        return False
    if abs(origin) <= REST_TOLERANCE:
        print(f'Already at rest tolerance at startup ({origin*360/COUNTS:+.3f} deg); no enable', flush=True)
        return True
    print(f'Boot state: offset {origin*360/COUNTS:+.3f} deg', flush=True)
    run(arm, LEVEL_DUTY+origin/COUNTS, hold_seconds, automatic=True)
    return True


def alarm(*_):
    raise TimeoutError('Homing timeout')


def hold(read,origin,bounds,log,seconds):
    """Remain energized without issuing further pulses. Never auto-correct drift."""
    end=time.monotonic()+seconds
    while time.monotonic()<end:
        time.sleep(.05)
        ab,pos=check(read,origin,bounds)
        log.writerow(['hold',ab,pos,0])
        if abs(pos)>TOLERANCE:
            raise RuntimeError('Shaft outside tolerance while holding')


def run(arm=False, expected=None, hold_seconds=0, *, automatic=False):
    if not 0<=hold_seconds<=3:
        raise ValueError('Hold must be 0..3 seconds')
    prefix=ROOT/f'home_{time.monotonic_ns()}'
    with encoder(str(prefix)+'.edges' if arm else None) as read:
        origin=initial(read,expected)
        if automatic and abs(origin)>AUTO_START_LIMIT:
            raise RuntimeError(f'Outside automatic start range: {origin*360/COUNTS:+.3f} deg')
        print(f'PWM {100*(LEVEL_DUTY+origin/COUNTS):.5f}%  target {100*LEVEL_DUTY:.5f}%  '
              f'offset {origin*360/COUNTS:+.3f} deg',flush=True)
        if abs(origin)<=REST_TOLERANCE:
            print('Already in tolerance; no enable')
            return
        if not arm:
            steps,residual=preview(origin)
            print(f'Preview only; no outputs. Nominal {sum(steps):+d} microsteps '
                  f'in {len(steps)} bursts, predicted residual {residual*360/COUNTS:+.3f} deg')
            return
        from hardware.motor import EN, burst, drive
        with open(str(prefix)+'.csv','x',newline='') as file, open(str(prefix)+'.timing.csv','x',newline='') as timing:
            log=csv.writer(file)
            log.writerow(['phase','ab','offset_counts','step'])
            with drive(timing_log=csv.writer(timing)) as (gpio,wave):
                ab,pos=check(read,origin)
                if read.low or read.high or abs(pos-origin)>3:
                    raise RuntimeError('Moved during setup')
                signal.signal(signal.SIGALRM,alarm)
                signal.setitimer(signal.ITIMER_REAL,10)
                try:
                    gpio.output(EN,gpio.HIGH)
                    bounds=move(read,origin,lambda n:burst(gpio,wave,n>0,abs(n)),log)
                    if hold_seconds:
                        hold(read,origin,bounds,log,hold_seconds)
                finally:
                    gpio.output(EN,gpio.LOW)
                    signal.setitimer(signal.ITIMER_REAL,0)
            for _ in range(6):
                time.sleep(.075)
                ab,pos=check(read,origin,bounds)
                log.writerow(['released',ab,pos,0])
                if abs(pos)>REST_TOLERANCE:
                    raise RuntimeError('Shaft moved after release; no automatic retry')
            print('Home verified after release',flush=True)


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--boot',action='store_true',
                        help='Attempt one return from the startup state before watching')
    parser.add_argument('--watch',action='store_true',help='Wait for one sustained PWM loss and return')
    parser.add_argument('--repeat',action='store_true',
                        help='With --watch, keep listening for further power cycles after each attempt')
    parser.add_argument('--seconds',type=int,default=0,help='Watch timeout, 0 waits indefinitely')
    parser.add_argument('--arm',action='store_true',help='Allow physical motion')
    parser.add_argument('--hold-seconds',type=int,choices=range(4),default=0,
                        help='Optional empty-rail hold after return, within the same timeout')
    args=parser.parse_args()
    if args.seconds<0 or (args.seconds and not args.watch):
        parser.error('Use --seconds with --watch')
    if args.repeat and not args.watch:
        parser.error('Use --repeat with --watch')
    if args.boot:
        try:
            boot_once(args.arm,args.hold_seconds)
        except Exception as exc:
            if not args.repeat:
                raise
            print(f'Boot homing failed: {exc}; waiting for next power cycle',flush=True)
    elif not args.watch:
        run(args.arm,None,args.hold_seconds)
    while args.watch:
        trigger=watch(args.seconds)
        print('Encoder power cycle detected',flush=True)
        try:
            run(args.arm,trigger,args.hold_seconds,automatic=True)
        except Exception as exc:
            if not args.repeat:
                raise
            print(f'Homing cycle failed: {exc}; waiting for next power cycle',flush=True)
        if not args.repeat:
            break
