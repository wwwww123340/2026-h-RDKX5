"""Fixed 80 Hz window for short trials. The self-test uses an anonymous RAM file."""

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
import errno
import os
from pathlib import Path


class PulseTimingError(RuntimeError):
    def __init__(self, error, steps, times):
        super().__init__(f'PWM timing or I/O failure: {os.strerror(error)}, '
                         f'steps={steps}, on/wake/off ns={times}')
        self.error = error
        self.steps = steps
        self.times = times


class PulseWindow:
    def __init__(self):
        lib=ctypes.CDLL(str(Path(__file__).resolve().parent / 'libpulse_window.so'))
        self.call=lib.pulse_window
        self.call.argtypes=[ctypes.c_int,ctypes.c_int,ctypes.POINTER(ctypes.c_int64)]
        self.call.restype=ctypes.c_int
        self.call_n=lib.pulse_window_n
        self.call_n.argtypes=[ctypes.c_int,ctypes.c_int,ctypes.c_int64,
                              ctypes.POINTER(ctypes.c_int64)]
        self.call_n.restype=ctypes.c_int

    def _timed(self, fn, steps, *extra):
        times=(ctypes.c_int64*3)()
        error=fn(self.fd,steps,*extra,times)
        if error:
            raise PulseTimingError(error, steps, tuple(times))
        return tuple(times)

    def run(self,fd,steps):
        if type(steps) is not int or not 1<=steps<=4:
            raise ValueError('Expected 1..4 steps')
        self.fd=fd
        return self._timed(self.call,steps)

    def bind(self,fd,log):
        if os.pread(fd,16,0).strip()!=b'0':
            raise RuntimeError('PWM output is not idle')
        self.fd=fd
        self.log=log

    def pulse(self,steps):
        times=self.run(self.fd,steps)
        if os.pread(self.fd,16,0).strip()!=b'0':
            raise RuntimeError('PWM failed to stop')
        self.log.writerow([steps,*times])
        return times[2]*1e-9

    def pulse_n(self,steps,period_ns,lenient=False):
        """Gate `steps` pulses at the configured PWM period.

        With lenient=True a bounded OS scheduling overrun is tolerated: the C
        window has already stopped the output and verified it is low, and the
        encoder feedback loop corrects any extra pulses on the next tick.
        Hard I/O errors, a still-high output or very long overruns still raise.
        """
        if type(steps) is not int or not 1<=steps<=64:
            raise ValueError('Expected 1..64 steps')
        if type(period_ns) is not int or not 250000<=period_ns<=12500000:
            raise ValueError('Expected 250 us .. 12.5 ms period')
        try:
            times=self._timed(self.call_n,steps,period_ns)
        except PulseTimingError as exc:
            on,wake,off=exc.times
            if (lenient and exc.error==errno.ETIMEDOUT and off<=15000000 and
                    os.pread(self.fd,16,0).strip()==b'0'):
                self.log.writerow([steps,on,wake,off])
                return off*1e-9
            raise
        if os.pread(self.fd,16,0).strip()!=b'0':
            raise RuntimeError('PWM failed to stop')
        self.log.writerow([steps,*times])
        return times[2]*1e-9


if __name__=='__main__':
    # No path to any hardware output in this test.
    import csv
    import io
    import signal
    import statistics
    timer=PulseWindow()
    fd=os.memfd_create('mock-pwm')
    try:
        os.pwrite(fd,b'0',0)
        timer.bind(fd,csv.writer(io.StringIO()))
        for n in (1,2,3,4):
            delays=[]
            for _ in range(40):
                off=timer.pulse(n)*1e9
                assert os.pread(fd,1,0)==b'0'
                delays.append((off-(n-.5)*12500000)/1e6)
            print(n,'steps, median/max late ms',statistics.median(delays),max(delays))
        signal.signal(signal.SIGALRM,lambda *_:None)
        signal.setitimer(signal.ITIMER_REAL,.01)
        try:
            timer.pulse(4)
        except RuntimeError as exc:
            assert os.pread(fd,1,0)==b'0'
            print('Interrupted, output off:',exc)
        else:
            raise AssertionError('Interrupt did not abort the window')
        finally:
            signal.setitimer(signal.ITIMER_REAL,0)
    finally:
        os.close(fd)
