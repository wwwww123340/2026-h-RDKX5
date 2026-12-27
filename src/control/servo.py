"""Pure control logic for the fast shaft-angle servo trial.

Inner: encoder angle (counts) -> stepper microstep velocity.
Outer: ball position (mm) -> desired shaft angle (counts from level).

No I/O. Both classes are deterministic for offline tests.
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
from collections import deque
from math import copysign, isfinite
from statistics import median

COUNTS_PER_DEG = 4096 / 360
COUNTS_PER_STEP = 1.28
DEG_PER_COUNT = 360 / 4096


def clamp(value, limit):
    return max(-limit, min(limit, value))


def single_bias_limit(target_mm):
    """Local rail calibration. Allow extra compensation at the left end only."""
    fraction = min(1., max(0., (-target_mm - 40.) / 10.))
    return 55. + 23. * fraction


class InnerServo:
    """Velocity-form position loop around the measured shaft angle.

    command(dt, pos, goal) returns signed microsteps to emit during this tick.
    Positive steps increase encoder counts (existing trial convention).
    """
    def __init__(self, *, kp=45., kd=.20, vmax_steps=1000., max_burst=10,
                 deadband_counts=1.0, vel_tau=.035):
        self.kp = kp
        self.kd = kd
        self.vmax_counts = vmax_steps * COUNTS_PER_STEP
        self.max_burst = int(max_burst)
        self.deadband = deadband_counts
        self.vel_tau = vel_tau
        self.last_pos = None
        self.vel = 0.
        self.acc = 0.

    def reset(self, pos=None):
        self.last_pos = pos
        self.vel = 0.
        self.acc = 0.

    def command(self, dt, pos, goal):
        if not all(map(isfinite, (dt, pos, goal))) or dt <= 0:
            raise ValueError('Invalid servo input')
        if self.last_pos is None:
            raw_vel = 0.
        else:
            raw_vel = (pos - self.last_pos) / dt
        self.last_pos = pos
        alpha = dt / (dt + self.vel_tau)
        self.vel += alpha * (raw_vel - self.vel)
        err = goal - pos
        if abs(err) <= self.deadband:
            v_des = 0.
            self.acc = 0.
        else:
            v_des = clamp(self.kp * err - self.kd * self.vel, self.vmax_counts)
        steps_f = v_des / COUNTS_PER_STEP
        if steps_f == 0. or (self.acc and (self.acc > 0) != (steps_f > 0)):
            self.acc = 0.
        self.acc += steps_f * dt
        n = int(self.acc)
        if abs(n) > self.max_burst:
            n = int(copysign(self.max_burst, n))
            # Do not queue saturated steps for a future feedback tick.
            self.acc = 0.
        else:
            self.acc -= n
        return n, dict(err=err, v_des=v_des, vel=self.vel,
                       angle_deg=pos * DEG_PER_COUNT, goal_deg=goal * DEG_PER_COUNT)


class OuterLoop:
    """Ball position/speed -> shaft angle demand in counts from level.

    Sign: positive counts tilt the high-number end down, so the ball
    accelerates toward +x. Positive error x - target therefore demands
    negative counts. `target_mm` is the balance point (0 = center line,
    negative left, positive right, same coordinate as the camera x).

    Measured plant (2026-12-26): breakaway needs a large tilt (about 4.4-7.3
    deg of motor angle) but once rolling the ball coasts almost freely and
    accelerates only about 1.6 mm/s^2 per motor count. The loop is therefore
    PD on ball error with velocity lead, plus a breakaway kick when the
    ball is stuck outside the deadband:
      kick  - ramp tilt toward the target side from kick_start until the ball
              moves (speed or progress), then hand over to the PD law
      drive - u = -(kp*(e + lead*v) + kd*v) + fr_ff*sign(v), clamped to limit
      center- inside the deadband around target and nearly still; demand 0
    """
    def __init__(self, *, limit_counts=91., kp=3.5, kd=3.0, lead_s=.06,
                 deadband_mm=2.0, stop_speed=2.5, hyst_mm=1.0,
                 kick_min_mm=1.8, kick_vel=2.5, kick_start=44., kick_rate=150.,
                 kick_max=150., kick_move_vel=3., kick_move_mm=.6,
                 kick_dwell=.06, kick_cooldown=.08, kick_abort_vel=-8.,
                 fr_ff=4., speed_tau=.06, roll_counts=None,
                 brake_accel=None, brake_margin=None, brake_near_mm=6.,
                 vmax_ball=None, target_mm=0., ki=2., center_ki=0., bias_max=25.,
                 kv_ball=4., roll_gain=1.8, brake=True):
        if not isfinite(target_mm):
            raise ValueError('Invalid outer target')
        if not isfinite(ki) or ki < 0 or not isfinite(bias_max) or bias_max < 0:
            raise ValueError('Invalid outer bias')
        if not isfinite(center_ki) or center_ki < 0:
            raise ValueError('Invalid center integral bias')
        if brake_accel is not None and (not isfinite(brake_accel) or brake_accel <= 0):
            raise ValueError('Invalid brake_accel')
        if not isfinite(brake_near_mm) or brake_near_mm < 0:
            raise ValueError('Invalid brake_near_mm')
        if not isfinite(kv_ball) or kv_ball <= 0 or not isfinite(roll_gain) or roll_gain <= 0:
            raise ValueError('Invalid velocity loop gain')
        self.limit = limit_counts
        self.target = target_mm
        self.ki = ki
        self.center_ki = center_ki
        self.bias_max = bias_max
        self.bias = 0.
        self.kp = kp
        self.kd = kd
        self.lead = lead_s
        self.deadband = deadband_mm
        self.stop_speed = stop_speed
        self.hyst = hyst_mm
        self.kick_min = kick_min_mm
        self.kick_vel = kick_vel
        self.kick_max = min(kick_max, 220.)
        self.kick_start = min(kick_start, self.kick_max)
        self.kick_rate = kick_rate
        self.kick_move_vel = kick_move_vel
        self.kick_move_mm = kick_move_mm
        self.kick_dwell = kick_dwell
        self.cooldown = kick_cooldown
        self.abort_vel = kick_abort_vel
        self.fr_ff = fr_ff
        self.tau = speed_tau
        self.brake_accel = brake_accel
        self.brake_margin = deadband_mm if brake_margin is None else brake_margin
        self.brake_near = brake_near_mm
        self.brake = bool(brake)
        self.vmax_ball = 35. if vmax_ball is None else vmax_ball
        self.kv_ball = kv_ball
        self.roll_gain = roll_gain
        self.last_x = None
        self.last_t = None
        self.speed = 0.
        self.goal = 0.
        self.phase = 'idle'
        self.kick_t0 = 0.
        self.kick_x0 = 0.
        self.cool = 0.

    def reset(self):
        self.last_x = self.last_t = None
        self.speed = 0.
        self.goal = 0.
        self.phase = 'idle'
        self.bias = 0.

    def set_target(self, target_mm, brake=True):
        """Move the balance point without discarding the current speed
        estimate. The old integral bias belongs to the previous location, so
        it is cleared and the controller restarts from its drive phase.
        brake=False cruises through an intermediate point at the speed cap
        without slowing down early on the braking curve."""
        if not isfinite(target_mm):
            raise ValueError('Invalid outer target')
        self.target = target_mm
        self.brake = bool(brake)
        self.goal = 0.
        self.phase = 'idle'
        self.bias = 0.
        self.cool = 0.

    def _measure(self, x, stamp, now):
        if not all(map(isfinite, (x, stamp, now))):
            raise ValueError('Invalid outer input')
        if self.last_x is not None:
            dt = stamp - self.last_t
            jump = abs(x - self.last_x)
            if .005 <= dt <= .15 and jump <= 1 + 220 * dt:
                self.speed += dt / (dt + self.tau) * ((x - self.last_x) / dt - self.speed)
            else:
                self.speed = 0.
        else:
            dt = 0.
        self.last_x, self.last_t = x, stamp
        return dt

    def update(self, x, stamp, now):
        dt = self._measure(x, stamp, now)
        err = x - self.target
        direction = -1 if err > 0 else 1
        toward = self.speed * direction
        ax = abs(err)
        # Slow integral removes the fixed tilt bias (track slope / rolling
        # resistance) that a pure PD leaves as a steady-state offset. Only
        # accumulate while the ball is slow and not being kicked, so a launch
        # cannot wind the bias up.
        if (self.ki and dt and self.phase not in ('kick', 'center') and
                .5 < ax <= 12. and abs(self.speed) < 5.):
            self.bias = clamp(self.bias - self.ki * err * dt, self.bias_max)
        x_pred = err + self.speed * self.lead
        if self.phase == 'center':
            if ax <= self.deadband + self.hyst and abs(self.speed) <= self.stop_speed:
                # Hold actively with a gentle PD: level alone lets a
                # low-friction ball roll out of the deadband again. A slow
                # optional integral in the hold removes a capture offset
                # left by rail slope without the windup of the drive gain.
                if (self.center_ki and dt and .5 < ax <= self.deadband + self.hyst
                        and abs(self.speed) < 2.):
                    self.bias = clamp(self.bias - self.center_ki * err * dt,
                                      self.bias_max)
                u = -(self.kp * x_pred + self.kd * self.speed) + self.bias
                self.goal = clamp(u, self.limit)
                return self.goal, self.info(x)
            self.phase = 'idle'
        if ax <= self.deadband and abs(self.speed) <= self.stop_speed:
            u = -(self.kp * x_pred + self.kd * self.speed) + self.bias
            self.goal, self.phase = clamp(u, self.limit), 'center'
            return self.goal, self.info(x)
        if self.phase == 'kick':
            mag = min(self.kick_max, self.kick_start + self.kick_rate * (now - self.kick_t0))
            if now - self.kick_t0 < self.kick_dwell:
                self.goal = direction * mag
                return self.goal, self.info(x)
            if toward >= self.kick_move_vel or ax <= self.kick_x0 - self.kick_move_mm:
                self.phase = 'idle'
                self.cool = now + self.cooldown
            elif toward <= self.abort_vel:
                self.phase = 'idle'
                self.cool = now + self.cooldown
            else:
                self.goal = direction * mag
                return self.goal, self.info(x)
        if (self.phase in ('idle', 'drive', 'coast', 'level') and
                ax >= self.kick_min and abs(self.speed) <= self.kick_vel and
                now >= self.cool):
            self.phase = 'kick'
            self.kick_t0 = now
            self.kick_x0 = ax
            self.goal = direction * self.kick_start
            return self.goal, self.info(x)
        self.goal = self._drive(err)
        self.phase = 'drive'
        return self.goal, self.info(x)

    def _drive(self, err):
        ax = abs(err)
        direction = -1 if err > 0 else 1
        x_pred = err + self.speed * self.lead
        if self.brake_accel and (not self.brake or ax > self.brake_near):
            # Velocity-profile approach: cruise at a capped speed and slow
            # along a braking curve so a long trip carries enough momentum
            # over rough patches instead of stopping short of the target.
            # Inside brake_near the PD/center law below takes over so the
            # ball cannot orbit the target at the braking-curve speed.
            # An intermediate touch point (brake=False) cruises through at
            # the speed cap and is switched by the vision loop instead.
            if self.brake:
                room = max(0., ax - self.brake_margin)
                v_des = min(self.vmax_ball, (2. * self.brake_accel * room) ** .5)
            else:
                v_des = self.vmax_ball
            v_des *= direction
            u = self.kv_ball * (v_des - self.speed) / self.roll_gain + self.bias
        else:
            u = -(self.kp * x_pred + self.kd * self.speed) + self.bias
            if abs(self.speed) > 1.5:
                u += self.fr_ff * (1. if self.speed > 0 else -1.)
        return clamp(u, self.limit)

    def info(self, x):
        return dict(x=x, target=self.target, err=x - self.target,
                    speed=self.speed, goal=self.goal, phase=self.phase,
                    bias=self.bias)


class SmoothSingle(OuterLoop):
    """Single fixed point. Vision changes the demand, the shaft tick slews it."""
    def __init__(self, **kwargs):
        super().__init__(**kwargs)
        self.history = deque(maxlen=6)
        self.shaft = deque(maxlen=64)
        self.moving = deque(maxlen=16)
        self.reset()

    def reset(self, pos=0.):
        super().reset()
        self.history.clear()
        self.shaft.clear()
        self.moving.clear()
        self.applied = self.goal = pos
        self.cool = 0.
        self.anchor = None
        self.kick_dir = 0
        self.kick_t0 = 0.

    def set_target(self, target_mm, brake=True):
        super().set_target(target_mm, brake)
        self.reset()

    def _set(self, phase, value, x):
        self.phase = phase
        self.goal = clamp(value, self.kick_max if phase == 'kick' else self.limit)
        return self.goal, self.info(x)

    def observe_shaft(self, stamp, pos):
        """Measured encoder counts from level at each inner tick."""
        if not isfinite(stamp) or not isfinite(pos):
            raise ValueError('Invalid encoder measurement')
        self.shaft.append((stamp, pos))

    def _learn_load(self, stamp, err):
        # Estimate the local holding angle from a = gain * (shaft - bias).
        # Use rolling samples only. Static friction makes the model invalid
        # when stationary, and a change of direction changes friction sign.
        if not self.ki or abs(err) > 20 or self.phase == 'kick' or abs(self.speed) < 6:
            self.moving.clear()
            return
        if self.moving and self.speed * self.moving[-1][1] < 0:
            self.moving.clear()
        self.moving.append((stamp, self.speed))
        while stamp - self.moving[0][0] > .24:
            self.moving.popleft()
        start, v = self.moving[0]
        span = stamp - start
        if span < .16:
            return
        # The filtered velocity lags the shaft. Align by an estimated 80 ms.
        pos = [p for t, p in self.shaft if start - .08 <= t < stamp - .08]
        if len(pos) < 12:
            return
        load = sum(pos) / len(pos) - (self.speed - v) / (span * self.roll_gain)
        self.bias = .8 * self.bias + .2 * clamp(load, self.bias_max)

    def update(self, x, stamp, now):
        if not all(map(isfinite, (x, stamp, now))) or stamp > now:
            raise ValueError('Invalid measurement')
        if self.last_t is not None and stamp <= self.last_t:
            raise RuntimeError('Non-increasing camera timestamp')
        if now - stamp > .095:
            return self.goal, self.info(x)
        dt = self._measure(x, stamp, now)
        if not .005 <= dt <= .10:
            self.history.clear()
            self.moving.clear()
            dt = 0.
        self.history.append((stamp, x))
        points = [q for _, q in self.history]
        quiet = (len(points) >= 4 and stamp - self.history[0][0] >= .12
                 and abs(self.speed) < 4. and max(points) - min(points) <= .45)
        # Estimate stillness from distinct measurements, never repeated ticks.
        if quiet:
            self.speed = 0.
        err = (median(points) if quiet else x) - self.target
        ax = abs(err)
        direction = -1 if err > 0 else 1
        toward = self.speed * direction
        self._learn_load(stamp, err)

        # Keep a fixed preload through sub-millimetre vision noise. Do not
        # freeze a launch command when the ball first reaches the capture band.
        if self.anchor is not None:
            if (abs(x-self.anchor) <= .42 and abs(x-self.target) <= self.deadband+self.hyst
                    and abs(self.speed) <= 5.):
                return self.goal, self.info(x)
            self.anchor = None
        if quiet and ax <= self.deadband:
            self.anchor = median(points)
            return self._set('center', -self.kp*err + self.bias, x)

        if self.phase == 'kick':
            # Signed displacement, not one noisy derivative, ends breakaway.
            progress = (x - self.kick_x0) * self.kick_dir
            released = (direction != self.kick_dir or ax <= self.deadband or
                        progress >= self.kick_move_mm or
                        (toward >= self.kick_move_vel and progress >= .20) or
                        toward >= 9. or toward <= self.abort_vel)
            if not released:
                if now - self.kick_t0 > 2.5:
                    raise RuntimeError('No progress during single-point breakaway')
                # Only integrate fresh time. A missing frame cannot add preload.
                rate = self.kick_rate if ax > self.brake_near else .5 * self.kick_rate
                return self._set('kick', self.goal + direction*rate*min(dt,.05), x)
            self.cool = now + .30
            # Keep part of the local preload on a confirmed uphill restart.
            # Never learn from a long launch or from rolling away.
            if (self.ki and abs(self.kick_x0 - self.target) <= 12 and
                    progress >= .15 and self.kick_dir == direction):
                self.bias = clamp(.60 * self.bias + .15 * self.applied, self.bias_max)
        elif (quiet and ax > self.deadband and now >= self.cool
              and self.applied*direction >= 0):
            self.kick_t0 = now
            self.kick_x0 = x
            self.kick_dir = direction
            return self._set('kick', self.applied, x)

        if dt and self.deadband < ax <= 12 and abs(self.speed) < 5.:
            self.bias = clamp(self.bias - self.ki * err * min(dt,.05), self.bias_max)
        return self._set('drive', self._drive(err), x)

    def shaft_goal(self, dt, age):
        """Limit each 100 Hz command, including the first and the kick handoff."""
        if not (0 < dt <= .06 and 0 <= age <= .45):
            raise RuntimeError('Invalid servo timing')
        if age > .095:
            return self.applied
        unloading = self.goal * self.applied < 0 or abs(self.goal) < abs(self.applied)
        rate = 1050. if unloading else 520.
        self.applied += clamp(self.goal-self.applied, rate*min(dt,.012))
        return self.applied


class SmoothReturn(SmoothSingle):
    """Cruise to the right touch point, then capture the left fixed point."""
    return_speed = 38.

    def reset(self, pos=0.):
        super().reset(pos)
        self.short_approach = False

    def update(self, x, stamp, now):
        if self.last_x is None:
            self.short_approach = abs(self.target - x) <= 15.
        return super().update(x, stamp, now)

    def _drive(self, err):
        if self.brake:
            return super()._drive(err)
        # Allow room to roll through the mark while the shaft reverses.
        speed = min(self.vmax_ball, 24. + max(0., abs(err) - 12.) * 1.5)
        if self.short_approach:
            speed = min(speed, 12.)
        desired = -copysign(speed, err)
        return clamp(self.kv_ball * (desired - self.speed) / self.roll_gain
                     + self.bias, self.limit)

    def set_target(self, target_mm, brake=True):
        # Do not replay the handoff frame or issue a level pulse. Retain
        # measured velocity, timestamp and the last applied shaft command.
        OuterLoop.set_target(self, target_mm, brake)
        self.bias_max = single_bias_limit(target_mm)
        # Approach the rough left section with less energy. A smaller
        # deceleration estimate lengthens the speed profile's braking distance.
        self.vmax_ball = min(self.vmax_ball, self.return_speed)
        if self.brake_accel:
            self.brake_accel = min(self.brake_accel, 55.)
        self.history.clear()
        self.moving.clear()
        self.anchor = None
        self.kick_dir = 0
        self.kick_t0 = 0.
        if self.last_x is None:
            self.goal = self.applied
        else:
            self._set('drive', self._drive(self.last_x - target_mm), self.last_x)


class FastReturn(SmoothReturn):
    """Optional timed sequence. All motion and sensor limits remain in force."""
    return_speed = 58.

    def reset(self, pos=0.):
        super().reset(pos)
        self.tau = .04

    def _hill_assist(self, err):
        # In the measured outward run velocity collapsed near +37 mm.
        # Lead that patch, taper out 7 mm before the turn, and add nothing
        # when already cruising at 55 mm/s. Units are encoder counts.
        window = max(0., 1. - abs(err + 18.) / 11.)
        return 25. * window * max(0., min(1., (55. - self.speed) / 15.))

    def _brake_release(self, err, acceleration):
        # A strong rightward acceleration can persist through zero speed
        # during capture. Lead only the falling part of the PD demand.
        advance = .04 * max(0., min(1., (3. - abs(err)) / 3.,
                                    -self.speed / 12., (acceleration - 65.) / 45.))
        return advance * max(0., 3.2 * acceleration + 11. * self.speed)

    def _drive(self, err):
        if not self.brake and not self.short_approach:
            # Leave room for reversal at the marker, even on a long approach.
            speed = min(self.vmax_ball, 55., 22. + 1.8 * max(0., abs(err) - 11.))
            desired = -copysign(speed, err)
            # The right-hand incline slows the ball before load learning
            # catches up. Taper the extra effort to zero before the mark.
            assist = 10. * max(0., 1. - abs(err + 21.) / 11.)
            demand = clamp(self.kv_ball * (desired - self.speed) / self.roll_gain
                           + self.bias + assist, self.limit)
            return clamp(demand + self._hill_assist(err), self.limit)
        if self.brake and abs(err) < 20. and self.shaft:
            # Short lead for camera/actuator latency. Fade out the prediction
            # near standstill where static friction invalidates the rolling model.
            horizon = .03 * min(1., (20. - abs(err)) / 7., abs(self.speed) / 8.)
            acceleration = (self.shaft[-1][1] - self.bias) * self.roll_gain
            velocity = self.speed + horizon * acceleration
            future_err = err + horizon * self.speed
            # Avoid stalling just outside the left capture band. Apply only
            # while rolling toward it, fading out before reaching -50 mm.
            assist = 10. * max(0., min(1., (err - 1.) / 2., (10. - err) / 3.,
                                      -self.speed / 8.))
            demand = clamp(self.bias - 11. * future_err - 3.2 * velocity - assist, self.limit)
            return clamp(demand - self._brake_release(err, acceleration), self.limit)
        return super()._drive(err)
