"""Fast shaft-angle servo trial on RDK X5.

Inner loop: encoder angle -> microstep bursts at a higher PWM carrier
(100 Hz control tick, 2 kHz carrier by default).
Outer loop: camera ball position -> target shaft angle with static-friction
kick, rolling hold and braking (servo.OuterLoop).

Two modes:
  --bench-step DEG   no camera; step the empty shaft +DEG -> 0 -> -DEG -> 0
  balance (default)  camera outer loop + shaft inner loop, hold the ball at
                     --target-mm (0 = center line, left negative, right
                     positive, same coordinate as the camera x reading);
                     starts from a stationary ball within --start-max-mm

Without --arm nothing is energized or moved.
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
import argparse
import csv
import json
import signal
import statistics
import time
from math import isfinite
from pathlib import Path

from control.controller import vision_fault
from hardware.fast_motor import EN, Motor, drive
from vision.preview_mjpeg import PreviewServer
from control.servo import (COUNTS_PER_DEG, DEG_PER_COUNT, InnerServo, OuterLoop,
                   SmoothSingle, SmoothReturn, FastReturn)
from hardware.shaft import LEVEL_DUTY, encoder
from vision.vision_stream import stream

HARD_COUNTS = 200.        # ~17.58 deg absolute guard for this trial
MAX_TARGET_MM = 50.       # safe balance point range (track marks are +-50 mm)
MAX_SECONDS = 60.         # longest trial supported by encoder session/UI
TICK_S = .010


def timeout_handler(*_):
    raise TimeoutError('Time limit')


def level_counts(duty):
    return (duty - LEVEL_DUTY) * 4096


def read_stationary(angle, n=6, gap=.03):
    values = []
    for _ in range(n):
        time.sleep(gap)
        ab, duty = angle()
        values.append((ab, duty))
    counts = [ab for ab, _ in values]
    offsets = [level_counts(d) for _, d in values]
    if max(counts) - min(counts) > 1:
        raise RuntimeError('Shaft moving during start check')
    if max(offsets) - min(offsets) > 4:
        raise RuntimeError('Encoder PWM unstable during start check')
    return statistics.median(counts), statistics.median(offsets)


def bench_step(deg, hold, arm, carrier, logpath):
    if not 1 <= deg <= 8:
        raise ValueError('Bench step must be 1..8 deg')
    schedule = [(0., .30), (deg, hold), (0., .80), (-deg, hold), (0., .80)]
    if not arm:
        print('Preview only; no outputs. Would drive shaft with steps:',
              [(g, d) for g, d in schedule], 'at', carrier, 'Hz carrier')
        return
    total = sum(d for _, d in schedule)
    rows = []
    with encoder(None) as angle:
        idle, start_pos = read_stationary(angle)
        if abs(start_pos) > 12:
            raise RuntimeError(f'Shaft not near level: {start_pos * DEG_PER_COUNT:+.2f} deg')
        inner = InnerServo()
        inner.reset(start_pos)
        with open(logpath, 'x', newline='') as file, \
                open(logpath + '.timing.csv', 'x', newline='') as timing_file:
            log = csv.writer(file)
            log.writerow(['t_s', 'goal_deg', 'pos_counts', 'pos_deg', 'steps',
                          'burst_ms', 'tick_ms', 'vel_counts_s', 'err_counts'])
            timing = csv.writer(timing_file)
            timing.writerow(['steps', 'start_write_ns', 'wake_ns', 'stop_ns'])
            with drive(freq_hz=carrier, timing_log=timing) as (gpio, timer):
                motor = Motor(gpio, timer, carrier, lenient_timing=True)
                signal.signal(signal.SIGALRM, timeout_handler)
                signal.setitimer(signal.ITIMER_REAL, total + 6)
                try:
                    gpio.output(EN, gpio.HIGH)
                    start = time.monotonic()
                    next_tick = start
                    last_tick = start
                    segment = 0
                    seg_end = schedule[0][1]
                    while True:
                        elapsed = time.monotonic() - start
                        if elapsed >= total:
                            break
                        while segment < len(schedule) - 1 and elapsed >= seg_end:
                            segment += 1
                            seg_end += schedule[segment][1]
                        goal_deg = schedule[segment][0]
                        ab, duty = angle()
                        pos = (ab - idle) + start_pos
                        if abs(pos) > HARD_COUNTS:
                            raise RuntimeError(f'Shaft travel guard: {pos * DEG_PER_COUNT:+.2f} deg')
                        now = time.monotonic()
                        dt = now - last_tick
                        if dt > .06:
                            raise RuntimeError(f'Servo tick stall: {dt * 1000:.1f} ms')
                        dt = max(.004, dt)
                        last_tick = now
                        goal = goal_deg * COUNTS_PER_DEG
                        steps, info = inner.command(dt, pos, goal)
                        burst_ms = 0.
                        if steps:
                            b0 = time.monotonic()
                            motor.burst(steps > 0, abs(steps))
                            burst_ms = (time.monotonic() - b0) * 1000
                        tick_ms = (time.monotonic() - last_tick) * 1000
                        rows.append((elapsed, goal_deg, pos, steps, tick_ms, burst_ms))
                        log.writerow([round(elapsed, 4), round(goal_deg, 3), round(pos, 2),
                                      round(pos * DEG_PER_COUNT, 3), steps,
                                      round(burst_ms, 3), round(tick_ms, 3),
                                      round(info['vel'], 1), round(info['err'], 2)])
                        next_tick += TICK_S
                        delay = next_tick - time.monotonic()
                        if delay > 0:
                            time.sleep(delay)
                finally:
                    gpio.output(EN, gpio.LOW)
                    signal.setitimer(signal.ITIMER_REAL, 0)
    print(f'Bench step +-{deg} deg done, {len(rows)} ticks, max tick '
          f'{max(r[4] for r in rows):.1f} ms, max burst {max(r[5] for r in rows):.1f} ms')
    for label, target_deg in (('rise+', deg), ('rise-', -deg)):
        target = target_deg * COUNTS_PER_DEG
        same = []
        ok = False
        for r in rows:
            if abs(r[1] - target_deg) < 1e-9:
                same.append(r)
                ok = True
            elif ok:
                break
        t0 = same[0][0]
        reached = next((r[0] - t0 for r in same if abs(r[2] - target) <= 3), None)
        peak = max((r[2] - target) * (1 if target > 0 else -1) for r in same)
        settle = None
        for i, r in enumerate(same):
            if all(abs(s[2] - target) <= 1.5 for s in same[i:]):
                settle = r[0] - t0
                break
        print(f'  {label}: target {target_deg:+.1f} deg, rise_to_0.26deg '
              f'{None if reached is None else round(reached * 1000, 1)} ms, '
              f'settle_0.13deg {None if settle is None else round(settle * 1000, 1)} ms, '
              f'overshoot {peak * DEG_PER_COUNT:+.2f} deg')
    Path(logpath + '.status').write_text('Finished\n')


def balance(arm, seconds, carrier, start_max_mm, hybrid, profile, limit_deg,
            kick_start, kick_rate, kick_max, logpath, guard_mm=48.,
            kp=3.5, kd=3.0, lead=.06, deadband=2.0, hyst=1.0, fr_ff=4.,
            report_json=False, preview_port=0, target_mm=0., vision_speed=160.,
            kick_move_mm=.6, kick_move_vel=3., ki=2., center_ki=0., bias_max=25.,
            targets=None, arrive_mm=1.2, arrive_hold=0.,
            stage_timeout=16., brake_accel=0., brake_margin=2.,
            brake_near=6., vmax_ball=35.,
            kv_ball=4., roll_gain=1.8, touch_ahead=4., smooth_single=False,
            smooth_return=False, fast_return=False):
    preview = None
    if preview_port:
        try:
            preview = PreviewServer(preview_port, 8, 800, 450, 65)
            preview.start()
            print(f'preview http port {preview_port}', flush=True)
        except Exception as exc:
            preview = None
            print(f'preview disabled: {exc}', flush=True)
    try:
        _balance(arm, seconds, carrier, start_max_mm, hybrid, profile, limit_deg,
                 kick_start, kick_rate, kick_max, logpath, guard_mm, kp, kd,
                 lead, deadband, hyst, fr_ff, report_json, preview, target_mm,
                 vision_speed, kick_move_mm, kick_move_vel, ki, center_ki,
                 bias_max, targets, arrive_mm, arrive_hold, stage_timeout,
                 brake_accel, brake_margin, brake_near, vmax_ball, kv_ball,
                 roll_gain, touch_ahead, smooth_single, smooth_return, fast_return)
    finally:
        if preview is not None:
            preview.stop()


def _balance(arm, seconds, carrier, start_max_mm, hybrid, profile, limit_deg,
             kick_start, kick_rate, kick_max, logpath, guard_mm=48.,
             kp=3.5, kd=3.0, lead=.06, deadband=2.0, hyst=1.0, fr_ff=4.,
             report_json=False, preview=None, target_mm=0., vision_speed=160.,
             kick_move_mm=.6, kick_move_vel=3., ki=2., center_ki=0., bias_max=25.,
             targets=None, arrive_mm=1.2, arrive_hold=0.,
             stage_timeout=16., brake_accel=0., brake_margin=2.,
             brake_near=6., vmax_ball=35.,
             kv_ball=4., roll_gain=1.8, touch_ahead=4., smooth_single=False,
             smooth_return=False, fast_return=False):
    sequence = list(targets) if targets else [target_mm]
    if fast_return and not smooth_return:
        raise ValueError('Fast mode requires --smooth-return')
    if smooth_return and (sequence != [50., -50.] or touch_ahead != 0):
        raise ValueError('Smooth return requires --targets 50,-50 and --touch-ahead 0')
    smooth = smooth_single or smooth_return
    if smooth_single and len(sequence) != 1:
        raise ValueError('Smooth control requires one fixed point')
    if not sequence:
        raise ValueError('Empty target sequence')
    max_target = min(MAX_TARGET_MM, guard_mm - 5.)
    for value in sequence:
        if not isfinite(value):
            raise ValueError('Invalid target position')
        if abs(value) > max_target:
            raise RuntimeError(f'Target {value:+.2f} mm outside safe range '
                               f'(+-{max_target:.0f} mm, guard {guard_mm:.0f} mm)')
    if arrive_mm <= 0 or arrive_hold < 0 or stage_timeout < 0 or touch_ahead < 0:
        raise ValueError('Invalid arrival/stage parameters')
    def stage_aim(point, current_x):
        # For an intermediate touch point, aim a little past it so the ball
        # crosses it while moving instead of braking and settling there.
        if touch_ahead and sequence and point != sequence[-1]:
            direction = 1. if point >= current_x else -1.
            if abs(point - current_x) > arrive_mm:
                limit = guard_mm - 4.
                return max(-limit, min(limit, point + direction * touch_ahead))
        return point
    if not (1. <= kick_max <= HARD_COUNTS):
        raise ValueError(f'kick_max counts must be within 1..{HARD_COUNTS:.0f}')
    guard = lambda item, now: vision_fault(item, now, guard_mm, vision_speed)
    limit_counts = limit_deg * COUNTS_PER_DEG
    encoder_ms = 90000 if seconds > 40. else (45000 if seconds > 12. else 15000)
    target_mm = sequence[0]
    rows = []
    with open(logpath, 'x', newline='') as logfile:
        log = csv.writer(logfile)
        log.writerow(['t_s', 'pos_counts', 'pos_deg', 'goal_counts', 'goal_deg', 'steps',
                      'tick_ms', 'burst_ms', 'servo_v', 'err_counts', 'phase',
                      'x_mm', 'ball_v_mm_s', 'frame_seq', 'fresh', 'target_mm', 'bias', 'aim_mm'])
        with stream(logpath + '.camera', hybrid=hybrid, profile=profile, guard=guard) as read:
            soft = {'rail_missing', 'no_detection', 'filtered', 'ambiguous', 'unconfirmed'}

            def receive(wait=None, strict=True):
                item = read(wait) if wait is not None else read()
                if item is None:
                    return None
                if preview is not None:
                    preview.submit(item)
                fault = guard(item, time.monotonic())
                if fault:
                    if strict or fault not in soft:
                        raise RuntimeError(f'Vision frame {item.seq}: {fault}, x={item.x}')
                    return None
                return item
            # Camera/model startup: skip transient first-frame faults briefly.
            startup_until = time.monotonic() + 1.5
            while True:
                try:
                    receive()  # camera/model startup
                    break
                except RuntimeError as exc:
                    if time.monotonic() >= startup_until:
                        raise
                    print(f'startup frame skipped: {exc}', flush=True)
            with encoder(logpath + '.edges', duration_ms=encoder_ms) as angle:
                positions = []
                frames = []
                start_deadline = time.monotonic() + 3.0
                while len(frames) < 8:
                    if time.monotonic() > start_deadline:
                        raise RuntimeError('Vision not ready during start check')
                    try:
                        frame = receive(strict=False)
                    except TimeoutError:
                        continue
                    if frame is None:
                        continue
                    frames.append(frame)
                    positions.append(frame.x)
                    angle()
                if max(positions) - min(positions) > .8:
                    raise RuntimeError('Ball moving during start check')
                if max(map(abs, positions)) > start_max_mm:
                    raise RuntimeError(f'Ball outside start range: {statistics.median(positions):+.2f} mm')
                if time.monotonic() - frames[-1].done > .095:
                    raise RuntimeError('Vision stale during start check')
                idle_ab, start_pos = read_stationary(angle)
                if abs(start_pos) > 170:
                    raise RuntimeError(f'Shaft not near level: {start_pos * DEG_PER_COUNT:+.2f} deg')
                x0 = statistics.median(positions)
                chain = ' -> '.join(f'{t:+.2f}' for t in sequence)
                print(f'Start x={x0:+.2f} mm, target {target_mm:+.2f} mm'
                      + (f' (sequence {chain})' if len(sequence) > 1 else '')
                      + f', err {x0 - target_mm:+.2f} mm, level offset '
                      f'{start_pos * DEG_PER_COUNT:+.3f} deg, armed {arm}', flush=True)
                if not arm:
                    print('Preview only; no outputs')
                    return
                inner = InnerServo()
                inner.reset(start_pos)
                aim_mm = stage_aim(target_mm, x0)
                policy = OuterLoop
                if smooth_return:
                    policy = FastReturn if fast_return else SmoothReturn
                elif smooth_single:
                    policy = SmoothSingle
                outer = policy(limit_counts=limit_counts, kick_start=kick_start,
                                  kick_rate=kick_rate, kick_max=kick_max, kp=kp, kd=kd,
                                  lead_s=lead, deadband_mm=deadband, hyst_mm=hyst,
                                  fr_ff=fr_ff, target_mm=aim_mm,
                                  kick_move_mm=kick_move_mm,
                                  kick_move_vel=kick_move_vel,
                                  ki=ki, center_ki=center_ki, bias_max=bias_max,
                                  brake_accel=None if brake_accel <= 0 else brake_accel,
                                  brake_margin=brake_margin,
                                  brake_near_mm=brake_near, vmax_ball=vmax_ball,
                                  kv_ball=kv_ball, roll_gain=roll_gain,
                                  brake=(len(sequence) == 1))
                if smooth:
                    outer.reset(start_pos)
                frame_seq = frames[-1].seq
                ball_x, ball_v = x0, 0.
                goal = 0.
                total_steps = 0
                stage = 0
                stage_start = 0.
                stage_deadline = None
                arrive_since = None
                arrive_hits = 0
                prev_ball_x = x0
                with open(logpath + '.timing.csv', 'x', newline='') as timing_file:
                    timing = csv.writer(timing_file)
                    timing.writerow(['steps', 'start_write_ns', 'wake_ns', 'stop_ns'])
                    with drive(freq_hz=carrier, timing_log=timing) as (gpio, timer):
                        motor = Motor(gpio, timer, carrier, lenient_timing=True)
                        signal.signal(signal.SIGALRM, timeout_handler)
                        signal.setitimer(signal.ITIMER_REAL, seconds + 6)
                        try:
                            gpio.output(EN, gpio.HIGH)
                            start = time.monotonic()
                            stage_start = start
                            next_tick = start
                            last_tick = start
                            last_frame = frames[-1].stamp
                            report_last = 0.
                            while True:
                                now_mono = time.monotonic()
                                if now_mono - start >= seconds:
                                    break
                                fresh = 0
                                if read.pending():
                                    item = receive(0., strict=False)
                                    if item is not None:
                                        if item.seq == frame_seq:
                                            raise RuntimeError('Repeated vision frame')
                                        frame_seq = item.seq
                                        fresh = 1
                                        last_frame = item.stamp
                                        goal, _ = outer.update(item.x, item.stamp, time.monotonic())
                                        ball_x, ball_v = item.x, outer.speed
                                        # Intermediate stages use measured touch/crossing events.
                                        if stage < len(sequence) - 1:
                                            # Intermediate points only need a touch: either
                                            # crossing the point or two consecutive frames
                                            # inside arrive_mm. No speed requirement.
                                            inside = abs(ball_x - target_mm) <= arrive_mm
                                            crossed = ((prev_ball_x - target_mm) *
                                                       (ball_x - target_mm) <= 0 and
                                                       abs(ball_x - prev_ball_x) > 1e-9)
                                            if inside or crossed:
                                                arrive_hits += 1
                                                if arrive_since is None:
                                                    arrive_since = now_mono
                                            else:
                                                arrive_hits = 0
                                                arrive_since = None
                                            elapsed_in = (now_mono - arrive_since
                                                          if arrive_since is not None else 0.)
                                            arrived = ((crossed or arrive_hits >= 2) and
                                                       arrive_hold <= elapsed_in)
                                            timed_out = (stage_timeout > 0 and
                                                         now_mono - stage_start >= stage_timeout)
                                            if smooth_return and timed_out and not arrived:
                                                raise RuntimeError('Right touch point timeout')
                                            if arrived or timed_out:
                                                prev = target_mm
                                                stage += 1
                                                target_mm = sequence[stage]
                                                aim_mm = stage_aim(target_mm, ball_x)
                                                outer.set_target(aim_mm,
                                                                 brake=(stage == len(sequence) - 1))
                                                goal = outer.goal
                                                stage_start = now_mono
                                                arrive_since = None
                                                arrive_hits = 0
                                                prev_ball_x = ball_x
                                                print(f'Stage {stage + 1}/{len(sequence)}: target '
                                                      f'{target_mm:+.2f} mm (aim {aim_mm:+.2f} mm) '
                                                      f'at t={now_mono - start:.2f} s '
                                                      f'(ball {ball_x:+.2f} mm, previous {prev:+.2f} '
                                                      f'mm, {"arrived" if arrived else "timeout"})',
                                                      flush=True)
                                        prev_ball_x = ball_x
                                    # A soft fault frame (rail_missing/unconfirmed) has no
                                    # x, so hold the last shaft goal instead of leveling.
                                # A stationary centre hold holds its last
                                # shaft angle safely, so tolerate short rail
                                # detection dropouts longer there.
                                stale_limit = .45 if outer.phase == 'center' else .30
                                if time.monotonic() - last_frame > stale_limit:
                                    raise RuntimeError('Vision timeout during control')
                                ab, duty = angle()
                                pos = (ab - idle_ab) + start_pos
                                if abs(pos) > HARD_COUNTS:
                                    raise RuntimeError(f'Shaft travel guard: '
                                                       f'{pos * DEG_PER_COUNT:+.2f} deg')
                                dt = time.monotonic() - last_tick
                                if dt > .06:
                                    raise RuntimeError(f'Servo tick stall: {dt * 1000:.1f} ms')
                                dt = max(.004, dt)
                                last_tick = time.monotonic()
                                if smooth:
                                    outer.observe_shaft(last_tick, pos)
                                    goal = outer.shaft_goal(dt, last_tick - last_frame)
                                steps, sinfo = inner.command(dt, pos, goal)
                                burst_ms = 0.
                                if steps and now_mono - start < seconds - .02:
                                    b0 = time.monotonic()
                                    motor.burst(steps > 0, abs(steps))
                                    burst_ms = (time.monotonic() - b0) * 1000
                                    total_steps += abs(steps)
                                else:
                                    steps = 0
                                tick_ms = (time.monotonic() - last_tick) * 1000
                                if report_json:
                                    wall = time.time()
                                    if wall - report_last >= .05:
                                        report_last = wall
                                        rec = {'seq': frame_seq,
                                               't': round(now_mono - start, 3),
                                               'x': round(ball_x, 2),
                                               'v': round(ball_v, 1),
                                               'status': 'ok',
                                               'mode': 'balance',
                                               'phase': outer.phase,
                                               'goal_deg': round(goal * DEG_PER_COUNT, 2),
                                               'tilt_deg': round(pos * DEG_PER_COUNT, 2),
                                               'target_mm': round(target_mm, 2),
                                               'err_mm': round(ball_x - target_mm, 2),
                                               'stage': stage + 1,
                                               'stages': len(sequence),
                                               'aim_mm': round(aim_mm, 2),
                                               'bias': round(outer.bias, 2)}
                                        print('BALL ' + json.dumps(rec, separators=(',', ':')),
                                              flush=True)
                                rows.append((now_mono - start, pos, goal, ball_x))
                                log.writerow([round(now_mono - start, 4), round(pos, 2),
                                              round(pos * DEG_PER_COUNT, 3), round(goal, 2),
                                              round(goal * DEG_PER_COUNT, 3), steps,
                                              round(tick_ms, 3), round(burst_ms, 3),
                                              round(sinfo['vel'], 1), round(sinfo['err'], 2),
                                              outer.phase, round(ball_x, 3), round(ball_v, 2),
                                              frame_seq, fresh, round(target_mm, 2),
                                              round(outer.bias, 2), round(aim_mm, 2)])
                                next_tick += TICK_S
                                delay = next_tick - time.monotonic()
                                if delay > 0:
                                    time.sleep(delay)
                        finally:
                            signal.setitimer(signal.ITIMER_REAL, 0)
                            # Do not leave the rail tilted on stop/error: drive
                            # the shaft back to the level zero before release.
                            try:
                                level_end = time.monotonic() + .55
                                last_lvl = time.monotonic()
                                while time.monotonic() < level_end:
                                    ab_l, duty_l = angle()
                                    p_l = (ab_l - idle_ab) + start_pos
                                    if abs(p_l) > HARD_COUNTS:
                                        break
                                    now_l = time.monotonic()
                                    n_l, _ = inner.command(max(.004, now_l - last_lvl), p_l, 0.)
                                    last_lvl = now_l
                                    if n_l:
                                        motor.burst(n_l > 0, abs(n_l))
                                    if abs(p_l) * DEG_PER_COUNT < .15:
                                        break
                                    pause = .010 - (time.monotonic() - now_l)
                                    if pause > 0:
                                        time.sleep(pause)
                            except BaseException:
                                pass
                            gpio.output(EN, gpio.LOW)
                        for _ in range(10):
                            time.sleep(.03)
                            ab, duty = angle()
                            pos = (ab - idle_ab) + start_pos
                            log.writerow([round(time.monotonic() - start, 4), round(pos, 2),
                                          round(pos * DEG_PER_COUNT, 3), '', '', 0, '', '', '', '',
                                          'released', '', '', frame_seq, 0, '', '', ''])
                xs = [r[3] for r in rows]
                print(f'Balance trial done: {len(rows)} ticks, {total_steps} microsteps, '
                      f'max |shaft| {max(abs(r[1]) for r in rows) * DEG_PER_COUNT:.2f} deg')
                print(f'Ball x first {xs[0]:+.2f} mm, last {xs[-1]:+.2f} mm, '
                      f'range {min(xs):+.2f}..{max(xs):+.2f} mm, '
                      f'target {target_mm:+.2f} mm, last err {xs[-1] - target_mm:+.2f} mm')
                if len(sequence) > 1:
                    print('Sequence stages: ' + ' -> '.join(f'{t:+.2f}' for t in sequence))
                Path(logpath + '.status').write_text('Finished\n')


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--arm', action='store_true')
    parser.add_argument('--smooth-single', action='store_true',
                        help='Slew-limited single-target control with quiet hold')
    parser.add_argument('--smooth-return', action='store_true',
                        help='Smooth +50 to -50 passage and final hold (touch-ahead 0)')
    parser.add_argument('--fast-return', action='store_true',
                        help='Use predictive braking on the smooth +50 to -50 sequence')
    parser.add_argument('--bench-step', type=float, default=None,
                        help='Inner-loop bench step test, degrees (camera not used)')
    parser.add_argument('--hold', type=float, default=1.0, help='Bench hold seconds')
    parser.add_argument('--seconds', type=float, default=5.7)
    parser.add_argument('--carrier', type=int, default=2000, choices=(500, 1000, 2000, 4000))
    parser.add_argument('--start-max-mm', type=float, default=20.)
    parser.add_argument('--guard-mm', type=float, default=48.)
    parser.add_argument('--target-mm', type=float, default=0.,
                        help='balance point in camera x coordinates '
                             '(0 = center line, left negative, right positive, '
                             'range +-50 mm)')
    parser.add_argument('--targets', default='',
                        help='comma-separated balance point sequence, e.g. 50,-50; '
                             'each point advances when settled near it, the last is held')
    parser.add_argument('--arrive-mm', type=float, default=1.2,
                        help='touch tolerance around an intermediate sequence point')
    parser.add_argument('--arrive-hold', type=float, default=0.,
                        help='extra seconds to stay inside arrive-mm before advancing '
                             '(0 = advance on the second consecutive frame)')
    parser.add_argument('--stage-timeout', type=float, default=16.,
                        help='max seconds per non-final sequence point before advancing anyway '
                             '(0 disables)')
    parser.add_argument('--touch-ahead', type=float, default=4.,
                        help='mm past an intermediate sequence point to aim while travelling; '
                             'the stage still switches only when the point itself is touched')
    parser.add_argument('--brake-accel', type=float, default=0.,
                        help='mm/s^2; >0 enables the velocity-profile approach (0 keeps PD)')
    parser.add_argument('--brake-margin', type=float, default=2.,
                        help='mm before the target where the braking profile reaches zero')
    parser.add_argument('--brake-near', type=float, default=6.,
                        help='within this many mm of the target the PD/center law '
                             'replaces the velocity profile')
    parser.add_argument('--vmax-ball', type=float, default=35.,
                        help='cruise speed cap in mm/s for the velocity-profile approach')
    parser.add_argument('--kv-ball', type=float, default=4.,
                        help='velocity tracking gain 1/s for the profile approach')
    parser.add_argument('--roll-gain', type=float, default=1.8,
                        help='ball acceleration per shaft count, mm/s^2/count')
    parser.add_argument('--limit-deg', type=float, default=9.)
    parser.add_argument('--kick-start', type=float, default=44.)
    parser.add_argument('--kick-rate', type=float, default=150.)
    parser.add_argument('--kick-max', type=float, default=195.)
    parser.add_argument('--kick-move-mm', type=float, default=.6,
                        help='progress needed before a kick hands over to PD')
    parser.add_argument('--kick-move-vel', type=float, default=3.,
                        help='ball speed (mm/s) that ends a kick')
    parser.add_argument('--ki', type=float, default=8.,
                        help='slow integral bias gain in counts/(mm*s), 0 disables')
    parser.add_argument('--center-ki', type=float, default=0.,
                        help='slow integral bias gain while holding in center')
    parser.add_argument('--bias-max', type=float, default=55.,
                        help='integral bias clamp in shaft counts')
    parser.add_argument('--vision-speed', type=float, default=160.,
                        help='vision velocity outlier limit in mm/s')
    parser.add_argument('--kp', type=float, default=3.5)
    parser.add_argument('--kd', type=float, default=2.2)
    parser.add_argument('--lead', type=float, default=.06)
    parser.add_argument('--deadband', type=float, default=2.0)
    parser.add_argument('--hyst', type=float, default=1.0)
    parser.add_argument('--fr-ff', type=float, default=4.)
    parser.add_argument('--hybrid', action='store_true')
    parser.add_argument('--profile', default='medium', choices=('auto', 'medium', 'short'))
    parser.add_argument('--report-json', action='store_true',
                        help='print BALL JSON telemetry lines to stdout (about 20 Hz)')
    parser.add_argument('--preview-port', type=int, default=0,
                        help='serve annotated MJPEG preview on this port (0 disables)')
    args = parser.parse_args()
    if not (.5 <= args.seconds <= MAX_SECONDS):
        parser.error(f'Use 0.5..{MAX_SECONDS:.0f} seconds')
    if not isfinite(args.target_mm) or abs(args.target_mm) > MAX_TARGET_MM:
        parser.error(f'Use --target-mm within +-{MAX_TARGET_MM:.0f} mm')
    targets = None
    if args.targets.strip():
        try:
            targets = [float(p.strip()) for p in args.targets.split(',') if p.strip()]
        except ValueError:
            parser.error('--targets must be comma-separated numbers, e.g. 50,-50')
        if not targets or len(targets) > 6:
            parser.error('--targets needs 1..6 points')
        if any(not isfinite(t) or abs(t) > MAX_TARGET_MM for t in targets):
            parser.error(f'Use --targets within +-{MAX_TARGET_MM:.0f} mm')
    if not (.1 <= args.arrive_mm <= 10.):
        parser.error('Use --arrive-mm 0.1..10')
    if not (0. <= args.arrive_hold <= 5.) or not (0. <= args.stage_timeout <= 60.):
        parser.error('Use --arrive-hold 0..5 and --stage-timeout 0..60')
    if not (0. <= args.brake_accel <= 2000.) or not (0. <= args.brake_margin <= 20.):
        parser.error('Use --brake-accel 0..2000 and --brake-margin 0..20')
    if not (0. <= args.brake_near <= 20.):
        parser.error('Use --brake-near 0..20')
    if not (0. <= args.touch_ahead <= 10.):
        parser.error('Use --touch-ahead 0..10')
    if not (1. <= args.vmax_ball <= 120.) or not (.1 <= args.kv_ball <= 30.) or not (.1 <= args.roll_gain <= 10.):
        parser.error('Use --vmax-ball 1..120, --kv-ball 0.1..30, --roll-gain 0.1..10')
    name = ('servo_trial_' if args.arm else 'servo_preview_') + str(time.monotonic_ns()) + '.csv'
    try:
        if args.bench_step is not None:
            bench_step(args.bench_step, args.hold, args.arm, args.carrier, name)
        else:
            balance(args.arm, args.seconds, args.carrier, args.start_max_mm,
                    args.hybrid, args.profile, args.limit_deg,
                    args.kick_start, args.kick_rate, args.kick_max, name,
                    args.guard_mm, args.kp, args.kd, args.lead, args.deadband,
                    args.hyst, args.fr_ff, args.report_json, args.preview_port,
                    args.target_mm, args.vision_speed, args.kick_move_mm,
                    args.kick_move_vel, args.ki, args.center_ki, args.bias_max,
                    targets, args.arrive_mm, args.arrive_hold,
                    args.stage_timeout, args.brake_accel, args.brake_margin,
                    args.brake_near, args.vmax_ball, args.kv_ball,
                    args.roll_gain, args.touch_ahead, args.smooth_single, args.smooth_return,
                    args.fast_return)
            if args.arm and args.smooth_return:
                # Score after releasing all hardware. Do not block the feedback loop.
                try:
                    from tools.sequence_score import from_log
                    result = from_log(name)
                    print('SEQUENCE_SCORE ' + json.dumps(result, separators=(',', ':')), flush=True)
                except (ImportError, OSError, ValueError, KeyError, csv.Error) as exc:
                    print(f'Score unavailable: {exc}', flush=True)
    except BaseException as exc:
        Path(name + '.status').write_text(f'STOP {exc!r}\n')
        raise
    if not args.arm:
        Path(name + '.status').write_text('Finished\n')
