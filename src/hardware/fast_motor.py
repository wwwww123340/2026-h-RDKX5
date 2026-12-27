"""Variable-frequency STEP drive for the shaft angle servo (RDK X5 + D36A M1).

The existing motor.py/homing service keeps its fixed 80 Hz window; this module
configures the same hardware PWM channel at a higher carrier for short-moving
trials and restores (unexports) the channel when the context exits.
Importing this module never configures hardware.
"""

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
import fcntl
import signal
import time

EN, DIR, STEP = 18, 16, 32  # BOARD
ALLOWED_HZ = (500, 1000, 2000, 4000)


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
def drive(freq_hz=2000, timing_log=None):
    """Hold EN low until the caller raises it; yield (gpio, timer).

    On exit: EN low, PWM stopped, pins released and pwm0 unexported so the
    fixed 80 Hz homing service can configure the channel again.
    """
    if freq_hz not in ALLOWED_HZ:
        raise ValueError(f'Unsupported carrier: {freq_hz}')
    period_ns = 1_000_000_000 // freq_hz
    duty_ns = period_ns * 2 // 5
    from pulse_window import PulseWindow
    import Hobot.GPIO as gpio
    timer = PulseWindow() if timing_log is not None else None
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
            wave = gpio.PWM(STEP, freq_hz)
            wave.ChangeDutyCycle(40)
            wave.stop()
            if ((pwm/'enable').read_text().strip() != '0' or
                    int((pwm/'period').read_text()) != period_ns or
                    int((pwm/'duty_cycle').read_text()) != duty_ns):
                raise RuntimeError('Unexpected PWM configuration')
            if timer is None:
                yield gpio, None
            else:
                with (pwm/'enable').open('r+b', buffering=0) as switch:
                    timer.bind(switch.fileno(), timing_log)
                    yield gpio, timer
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


class Motor:
    """DIR setup and one bounded pulse burst per call. No hidden motion."""
    def __init__(self, gpio, timer, freq_hz, lenient_timing=False):
        if timer is None:
            raise ValueError('Pulse timer required')
        self.gpio = gpio
        self.timer = timer
        self.period_ns = 1_000_000_000 // freq_hz
        self.lenient_timing = bool(lenient_timing)
        self.dir = None

    def burst(self, high, steps):
        if type(steps) is not int or not 1 <= steps <= 64:
            raise ValueError('Expected 1..64 microsteps')
        high = 1 if high else 0
        if self.dir != high:
            self.gpio.output(DIR, high)
            time.sleep(.002)
            self.dir = high
        return self.timer.pulse_n(steps, self.period_ns, lenient=self.lenient_timing)
