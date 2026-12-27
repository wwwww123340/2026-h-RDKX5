"""RDK X5 + D36A M1. Importing this module never configures hardware."""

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
from contextlib import contextmanager
from pathlib import Path
from pulse_window import PulseWindow
import signal
import time

EN, DIR, STEP = 18, 16, 32  # BOARD


def preflight():
    chips = [p for p in Path('/sys/class/pwm').glob('pwmchip*')
             if 'pwm@34170000' in (p / 'device/uevent').read_text()]
    if len(chips) != 1 or 'RDK X5' not in Path('/proc/device-tree/model').read_text():
        raise RuntimeError('Expected RDK X5 with PWM3')
    pinmux = Path('/sys/kernel/debug/pinctrl/34180000.lsio_iomuxc/pinmux-pins').read_text()
    if 'pinctrl_pwm3_0' not in pinmux:
        raise RuntimeError('PWM6 not mapped')
    for line in ('lsio_uart7_rts', 'lsio_spi2_mosi'):
        if f'({line}): (MUX UNCLAIMED) (GPIO UNCLAIMED)' not in pinmux:
            raise RuntimeError(f'Pin unavailable: {line}')
    pwm = chips[0] / 'pwm0'
    if pwm.exists() or any(Path('/sys/class/gpio/gpio'+n).exists() for n in ('382','402')):
        raise RuntimeError('Pin already exported')
    return pwm


def interrupt(*_):
    raise KeyboardInterrupt


@contextmanager
def drive(timing_log=None):
    timer=PulseWindow() if timing_log is not None else None
    import fcntl
    import Hobot.GPIO as gpio
    with open('/run/lock/beam_m1.lock', 'w') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        pwm = preflight()
        for sig in (signal.SIGTERM, signal.SIGHUP, signal.SIGINT):
            signal.signal(sig, interrupt)
        gpio.setmode(gpio.BOARD)
        wave = None
        en_ready = False
        try:
            gpio.setup(EN, gpio.OUT, initial=gpio.LOW)
            en_ready = True
            gpio.output(EN, gpio.LOW)
            gpio.setup(DIR, gpio.OUT, initial=gpio.LOW)
            gpio.output(DIR, gpio.LOW)
            wave = gpio.PWM(STEP, 80)
            wave.ChangeDutyCycle(40)
            wave.stop()
            if ((pwm/'enable').read_text().strip() != '0' or
                    int((pwm/'period').read_text()) != 12500000 or
                    int((pwm/'duty_cycle').read_text()) != 5000000):
                raise RuntimeError('Unexpected PWM configuration')
            if timer is None:
                yield gpio, wave
            else:
                with (pwm/'enable').open('r+b',buffering=0) as switch:
                    timer.bind(switch.fileno(),timing_log)
                    yield gpio,timer
        finally:
            try:
                if en_ready:
                    gpio.output(EN, gpio.LOW)
            finally:
                try:
                    if wave is not None:
                        wave.stop()
                finally:
                    gpio.cleanup([EN, DIR, STEP] if wave is not None else None)


def burst(gpio, wave, high, count):
    """80 Hz, approximate number of rising edges. No motion outside this call."""
    if not 1 <= count <= 16 or not isinstance(count, int):
        raise ValueError('Expected 1..16 microsteps')
    gpio.output(DIR, int(high))
    time.sleep(.002)
    if isinstance(wave,PulseWindow):
        return wave.pulse(count)
    start = time.monotonic()
    try:
        wave.start(40)
        time.sleep((count-.5)/80)
    finally:
        wave.stop()
    duration = time.monotonic()-start
    if duration > count/80:
        raise RuntimeError('PWM overrun')
    return duration


def jog():
    with drive() as (gpio, wave):
        time.sleep(.02)
        gpio.output(EN, gpio.HIGH)
        time.sleep(.015)
        t = time.monotonic()
        try:
            wave.start(40)
            time.sleep(.09375)
        finally:
            wave.stop()
        elapsed = time.monotonic() - t
        time.sleep(.35)
    print(f'DIR=LOW, 80 Hz, PWM window {elapsed * 1000:.2f} ms, released')


if __name__ == '__main__':
    import sys
    if sys.argv[1:] != ['--jog-once']:
        print('Read-only check:', preflight())
    else:
        jog()
