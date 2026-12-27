#!/usr/bin/env python3
"""Serial command listener for the PC monitor and balance trial.

Reads simple ASCII commands on /dev/ttyS0 (PC COM3):
  BALL_CTL START              start serial_report.py (read-only vision sender)
  BALL_CTL STOP               stop the sender and any running balance trial
  BALL_CTL PING               keepalive; everything stops after 5 s without commands
  BALL_CTL BALANCE FAST 25 50 -50   opt-in timed return with predictive braking
  BALL_CTL BALANCE START [s] [target_mm ...]
                              stop the sender and run servo_trial.py --arm
                              (3..60 s, default 10 s; target in camera x
                              coordinates, 0 = center line, left negative,
                              right positive, +-50 mm, default 0). One
                              target is a single balance point; several
                              targets (up to 6, e.g. 50 -50) run the
                              multi-point sequence with the tuned smooth
                              carry-through profile. BALL telemetry is
                              relayed and the annotated preview is served
                              on HTTP 8765
  BALL_CTL BALANCE STOP       stop the balance trial, release the motor and
                              resume the sender if the monitor is still connected
Events for the PC are written to this port as:
  BALANCE_EVT {"state":"started","seconds":25,"target_mm":50.0,"targets":[50.0,-50.0],"stages":2}
  BALANCE_EVT {"state":"stopped","rc":-2}
  BALANCE_EVT {"state":"done","rc":0}
  BALANCE_EVT {"state":"error","rc":1,"msg":"last log line"}

This listener never touches the motor GPIO itself; only the balance trial does,
and host keepalive or STOP always releases it. The debug console getty must be
stopped while this runs.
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
import json
from math import isfinite
import os
import select
import signal
import subprocess
import sys
import termios
import time
from pathlib import Path
from control.servo import single_bias_limit

ROOT = Path(__file__).resolve().parents[2]  # repository/deployment root
DEVICE = os.environ.get('BALL_CTL_DEVICE', '/dev/ttyS0')
IDLE_STOP = 5.0
BALANCE_SECONDS = 10
BALANCE_MIN_SECONDS = 3
BALANCE_MAX_SECONDS = 60
BALANCE_START_MAX_MM = 58.
BALANCE_GUARD_MM = 60.
BALANCE_TARGET_MAX_MM = 50.
BALANCE_MAX_TARGETS = 6
BALANCE_BASE_PARAMS = (
    '--brake-accel', '70', '--brake-margin', '1.5', '--brake-near', '6',
    '--vmax-ball', '45', '--kv-ball', '6', '--roll-gain', '1.8',
    '--limit-deg', '10.5', '--ki', '8', '--bias-max', '55', '--kick-max', '195')
BALANCE_END_PARAMS = BALANCE_BASE_PARAMS + (
    '--deadband', '6.5', '--kp', '15', '--kd', '2.2')
# One fixed point uses a quiet hold and ramps from the current command.
BALANCE_SMOOTH_PARAMS = (
    '--brake-accel', '70', '--brake-margin', '1.5', '--brake-near', '6',
    '--vmax-ball', '45', '--kv-ball', '6', '--roll-gain', '1.8',
    '--limit-deg', '9.5', '--ki', '8',
    '--kick-max', '156',
    '--deadband', '2.0', '--hyst', '0.5', '--kp', '8', '--kd', '3.0')
BALANCE_SINGLE_PARAMS = ('--smooth-single',) + BALANCE_SMOOTH_PARAMS
BALANCE_RETURN_PARAMS = ('--smooth-return',) + BALANCE_SMOOTH_PARAMS + (
    '--bias-max', '55', '--arrive-mm', '3', '--stage-timeout', '16', '--touch-ahead', '0')
BALANCE_SEQ_PARAMS = BALANCE_END_PARAMS + (
    '--arrive-mm', '4.5', '--stage-timeout', '16', '--touch-ahead', '0')
BALANCE_LOG = ROOT / 'logs' / 'serial_balance.log'


def target_args(points, fast=False):
    if fast and tuple(points) != (50., -50.):
        raise ValueError('Fast mode supports only +50 to -50')
    if len(points) == 1:
        return ['--target-mm', f'{points[0]:.2f}', *BALANCE_SINGLE_PARAMS,
                '--bias-max', str(single_bias_limit(points[0]))]
    params = BALANCE_RETURN_PARAMS if tuple(points) == (50., -50.) else BALANCE_SEQ_PARAMS
    args = ['--targets', ','.join(f'{p:.2f}' for p in points), *params]
    if fast:
        args.append('--fast-return')
        args[args.index('--vmax-ball') + 1] = '58'
        args[args.index('--arrive-mm') + 1] = '2.5'
    return args


def configure(fd):
    attrs = termios.tcgetattr(fd)
    original = list(attrs)
    iflag, oflag, cflag, lflag, ispeed, ospeed, cc = attrs
    attrs[0] = 0
    attrs[1] = 0
    attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
    attrs[3] = 0
    attrs[4] = termios.B115200
    attrs[5] = termios.B115200
    cc[termios.VMIN] = 0
    cc[termios.VTIME] = 0
    termios.tcsetattr(fd, termios.TCSANOW, attrs)
    return original


def main():
    running = True

    def stop_signal(*_):
        nonlocal running
        running = False

    signal.signal(signal.SIGTERM, stop_signal)
    signal.signal(signal.SIGINT, stop_signal)

    fd = os.open(DEVICE, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    original = configure(fd)
    sender = None
    balance = None
    balance_log = None
    balance_buf = b''
    balance_seconds = BALANCE_SECONDS
    sequence_score = {}
    balance_stop_requested = False
    balance_stop_at = 0.0
    balance_terminated = False
    balance_last_line = ''
    last_cmd = 0.0
    want_monitor = False
    buf = b''

    def write_line(text, wait=False):
        data = (text.rstrip('\r\n') + '\n').encode('ascii', 'replace')
        deadline = time.monotonic() + (.2 if wait else 0.)
        while data:
            try:
                n = os.write(fd, data)
            except (BlockingIOError, InterruptedError):
                if time.monotonic() >= deadline:
                    break
                select.select([], [fd], [], .02)
                continue
            except OSError as exc:
                print(f'serial write failed: {exc}', flush=True)
                break
            if n <= 0:
                break
            data = data[n:]

    def send_event(state, **extra):
        rec = {'state': state, **extra}
        write_line('BALANCE_EVT ' + json.dumps(rec, separators=(',', ':')), wait=True)

    def stop_sender(reason):
        nonlocal sender
        if sender is None:
            return
        child = sender
        sender = None
        print(f'stopping sender: {reason}', flush=True)
        try:
            child.send_signal(signal.SIGINT)
        except ProcessLookupError:
            pass
        try:
            child.wait(timeout=5)
        except subprocess.TimeoutExpired:
            child.terminate()
            try:
                child.wait(timeout=2)
            except subprocess.TimeoutExpired:
                child.kill()
                child.wait(timeout=2)

    def start_sender():
        nonlocal sender
        if balance is not None:
            return
        if sender is not None and sender.poll() is None:
            return
        sender = subprocess.Popen(
            [sys.executable, '-B', '-u', str(ROOT / 'src' / 'apps' / 'serial_report.py'),
             '--device', DEVICE],
            cwd=str(ROOT), stdin=subprocess.DEVNULL)
        print(f'sender started pid={sender.pid}', flush=True)

    def log_balance_line(text):
        nonlocal balance_last_line, sequence_score
        stripped = text.strip()
        if stripped.startswith('SEQUENCE_SCORE '):
            try:
                result = json.loads(stripped.split(' ', 1)[1])
                if isinstance(result, dict):
                    sequence_score = result
            except ValueError:
                pass
        if stripped:
            balance_last_line = stripped[:300]
        if balance_log is not None:
            try:
                balance_log.write((text + '\n').encode('utf-8', 'replace'))
            except OSError:
                pass
        if stripped:
            print(f'balance: {stripped[:200]}', flush=True)

    def consume_balance(data):
        nonlocal balance_buf
        balance_buf += data
        while b'\n' in balance_buf:
            raw, balance_buf = balance_buf.split(b'\n', 1)
            text = raw.decode('utf-8', 'replace').rstrip('\r')
            if text.startswith('BALL '):
                write_line(text)
            else:
                log_balance_line(text)

    def start_balance(seconds, target_mm=0., targets=None, fast=False):
        nonlocal balance, balance_log, balance_buf, balance_seconds, sequence_score
        nonlocal balance_stop_requested, balance_stop_at, balance_terminated
        nonlocal balance_last_line
        sequence_score = {}
        points = [round(t, 2) for t in (targets if targets else [target_mm])]
        stop_sender('balance start')
        cmd = [sys.executable, '-B', '-u', str(ROOT / 'src' / 'apps' / 'servo_trial.py'),
               '--arm', '--seconds', str(seconds)]
        cmd += target_args(points, fast)
        cmd += ['--start-max-mm', str(BALANCE_START_MAX_MM),
                '--guard-mm', str(BALANCE_GUARD_MM),
                '--hybrid', '--profile', 'medium',
                '--report-json', '--preview-port', '8765']
        try:
            BALANCE_LOG.parent.mkdir(parents=True, exist_ok=True)
            balance_log = open(BALANCE_LOG, 'wb', buffering=0)
            balance = subprocess.Popen(
                cmd, cwd=str(ROOT), stdin=subprocess.DEVNULL,
                stdout=subprocess.PIPE, stderr=subprocess.STDOUT, bufsize=0)
        except OSError as exc:
            if balance_log is not None:
                balance_log.close()
                balance_log = None
            balance = None
            send_event('error', rc=-1, msg=str(exc))
            print(f'balance start failed: {exc}', flush=True)
            return
        balance_buf = b''
        balance_seconds = seconds
        balance_stop_requested = False
        balance_stop_at = 0.0
        balance_terminated = False
        balance_last_line = ''
        send_event('started', seconds=seconds, target_mm=points[0],
                   targets=points, stages=len(points), fast=fast)
        print(f'balance started pid={balance.pid} seconds={seconds} '
              f'targets={points}', flush=True)

    def stop_balance_now(reason):
        nonlocal balance_stop_requested, balance_stop_at
        if balance is None or balance_stop_requested:
            return
        balance_stop_requested = True
        balance_stop_at = time.monotonic()
        print(f'stopping balance: {reason}', flush=True)
        try:
            balance.send_signal(signal.SIGINT)
        except ProcessLookupError:
            pass

    def reap_balance(resume=True):
        nonlocal balance, balance_log, balance_buf, balance_stop_requested
        nonlocal balance_terminated, balance_last_line, last_cmd
        child = balance
        if child is None:
            return
        try:
            rest = child.stdout.read()
        except Exception:
            rest = b''
        if rest:
            consume_balance(rest)
        if balance_buf:
            text = balance_buf.decode('utf-8', 'replace').rstrip('\r')
            balance_buf = b''
            if text.startswith('BALL '):
                write_line(text)
            else:
                log_balance_line(text)
        try:
            child.stdout.close()
        except Exception:
            pass
        if balance_log is not None:
            try:
                balance_log.close()
            except OSError:
                pass
            balance_log = None
        rc = child.returncode
        stopped = balance_stop_requested
        msg = balance_last_line
        balance = None
        balance_stop_requested = False
        balance_terminated = False
        balance_last_line = ''
        print(f'balance exited rc={rc} stopped={stopped}', flush=True)
        if stopped:
            send_event('stopped', rc=rc)
        elif rc == 0:
            send_event('done', rc=0, score=sequence_score)
        else:
            send_event('error', rc=rc, msg=msg)
        now = time.monotonic()
        if resume and want_monitor and last_cmd and now - last_cmd <= IDLE_STOP:
            start_sender()

    try:
        print('serial control listener ready on ' + DEVICE, flush=True)
        while running:
            now = time.monotonic()
            if sender is not None and sender.poll() is not None:
                print(f'sender exited with code {sender.returncode}', flush=True)
                sender = None
                last_cmd = 0.0
            if last_cmd and now - last_cmd > IDLE_STOP:
                if balance is not None:
                    stop_balance_now('host keepalive timeout')
                stop_sender('host keepalive timeout')
                want_monitor = False
                last_cmd = 0.0
            if balance is not None:
                if balance.poll() is not None:
                    reap_balance()
                elif balance_stop_requested:
                    waited = now - balance_stop_at
                    if waited > 2.5 and not balance_terminated:
                        balance_terminated = True
                        try:
                            balance.terminate()
                        except ProcessLookupError:
                            pass
                    elif waited > 4.5:
                        try:
                            balance.kill()
                        except ProcessLookupError:
                            pass
            rlist = [fd]
            pipe_fd = None
            if balance is not None and balance.stdout is not None:
                try:
                    pipe_fd = balance.stdout.fileno()
                except Exception:
                    pipe_fd = None
                if pipe_fd is not None:
                    rlist.append(pipe_fd)
            ready, _, _ = select.select(rlist, [], [], 0.05 if balance is not None else 0.2)
            if pipe_fd is not None and pipe_fd in ready:
                try:
                    chunk = os.read(pipe_fd, 4096)
                except (BlockingIOError, InterruptedError, OSError):
                    chunk = b''
                if chunk:
                    consume_balance(chunk)
            ready_fd = fd in ready
            if not ready_fd:
                continue
            try:
                chunk = os.read(fd, 4096)
            except BlockingIOError:
                continue
            if not chunk:
                continue
            buf += chunk
            while b'\n' in buf:
                line, buf = buf.split(b'\n', 1)
                text = line.strip().decode('ascii', 'ignore').strip()
                if not text:
                    continue
                cmd = text.upper()
                now = time.monotonic()
                if cmd == 'BALL_CTL START':
                    last_cmd = now
                    want_monitor = True
                    if balance is None and (sender is None or sender.poll() is not None):
                        start_sender()
                    print('command START', flush=True)
                elif cmd == 'BALL_CTL STOP':
                    print('command STOP', flush=True)
                    want_monitor = False
                    if balance is not None:
                        stop_balance_now('host STOP')
                    stop_sender('host disconnect')
                    last_cmd = 0.0
                elif cmd == 'BALL_CTL PING':
                    last_cmd = now
                    if (want_monitor and balance is None and
                            (sender is None or sender.poll() is not None)):
                        start_sender()
                elif cmd.startswith('BALL_CTL BALANCE'):
                    parts = cmd.split()
                    fast = parts[2:3] == ['FAST']
                    if fast and parts != ['BALL_CTL', 'BALANCE', 'FAST', '25', '50', '-50']:
                        send_event('error', rc=-3, msg='expected BALANCE FAST 25 50 -50')
                        continue
                    if fast or parts[2:3] == ['START']:
                        last_cmd = now
                        want_monitor = True
                        if balance is not None and balance.poll() is not None:
                            reap_balance(resume=False)
                        if balance is not None:
                            send_event('error', rc=-2, msg='balance already running')
                            print('command BALANCE START ignored: already running', flush=True)
                        else:
                            seconds = BALANCE_SECONDS
                            if len(parts) >= 4:
                                try:
                                    value = int(parts[3])
                                except ValueError:
                                    value = BALANCE_SECONDS
                                if BALANCE_MIN_SECONDS <= value <= BALANCE_MAX_SECONDS:
                                    seconds = value
                            targets = []
                            target_ok = True
                            for token in parts[4:]:
                                try:
                                    value = float(token)
                                except ValueError:
                                    target_ok = False
                                    break
                                if not isfinite(value) or abs(value) > BALANCE_TARGET_MAX_MM:
                                    target_ok = False
                                    break
                                targets.append(round(value, 2))
                            if len(targets) > BALANCE_MAX_TARGETS:
                                target_ok = False
                            if not target_ok:
                                send_event('error', rc=-3,
                                           msg=f'invalid target (use 1..{BALANCE_MAX_TARGETS} '
                                               f'points within +-{BALANCE_TARGET_MAX_MM:.0f} mm)')
                                print(f'command BALANCE START rejected targets {parts[4:]!r}',
                                      flush=True)
                            if target_ok:
                                if not targets:
                                    targets = [0.0]
                                chain = ' '.join(f'{t:+.2f}' for t in targets)
                                print(f'command BALANCE START {seconds}s targets {chain}',
                                      flush=True)
                                start_balance(seconds, targets[0], targets, fast)
                    elif parts[2:3] == ['STOP']:
                        last_cmd = now
                        print('command BALANCE STOP', flush=True)
                        if balance is not None:
                            stop_balance_now('host request')
                        elif want_monitor and sender is None:
                            start_sender()
    finally:
        want_monitor = False
        if balance is not None:
            stop_balance_now('listener exiting')
            try:
                balance.wait(timeout=3)
            except subprocess.TimeoutExpired:
                balance.terminate()
                try:
                    balance.wait(timeout=2)
                except subprocess.TimeoutExpired:
                    balance.kill()
                    balance.wait(timeout=2)
            reap_balance()
        stop_sender('listener exiting')
        try:
            termios.tcsetattr(fd, termios.TCSANOW, original)
        except Exception:
            pass
        os.close(fd)
        print('serial control listener stopped', flush=True)


if __name__ == '__main__':
    main()
