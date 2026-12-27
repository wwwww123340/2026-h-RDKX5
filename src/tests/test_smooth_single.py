"""Offline tests for the optional single-point profile. No GPIO imports."""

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
FIXTURES = _ROOT / 'data' / 'fixtures'
SERVICES = _ROOT / 'services'
import runpy
import sys
import unittest
from pathlib import Path
from unittest.mock import patch

from control.servo import InnerServo, OuterLoop, SmoothSingle
from control.single_study import single, simulate


class SingleTests(unittest.TestCase):
    def test_saturated_tick_does_not_queue_another_burst(self):
        for direction in (1, -1):
            inner = InnerServo(kd=0.)
            self.assertEqual(inner.command(.03, 0, direction*100)[0], direction*10)
            self.assertEqual(inner.command(.01, 0, direction*2)[0], 0)

    def test_hold_ignores_noise_but_wakes_on_drift(self):
        for target in (0, -40, -50, 50):
            outer = single(target)
            held = []
            for i in range(60):
                t = i / 30
                outer.update(target + 1 + (-1)**i*.15, t, t)
                if i > 10:
                    held.append(outer.goal)
            self.assertEqual(outer.phase, 'center')
            self.assertEqual(len(set(held)), 1)
            outer.update(target + 2.6, 2., 2.)
            self.assertEqual(outer.phase, 'drive')
            self.assertLess(outer.goal, 0)

    def test_no_kick_at_momentary_stop(self):
        outer = single(-40)
        for i, x in enumerate((-32, -33, -34, -34, -34)):
            outer.update(x, i/30, i/30)
            self.assertEqual(outer.phase, 'drive')

    def test_kick_preserves_current_demand_and_releases(self):
        outer = single(-50)
        for i in range(23):
            t = i*.01
            if i % 4 == 0:
                prior = outer.applied
                outer.update(-42, t, t)
                if i == 12:
                    self.assertEqual(outer.phase, 'kick')
                    self.assertEqual(outer.goal, prior)
            outer.shaft_goal(.01, t-outer.last_t)
        self.assertLess(outer.applied, -44)
        outer.update(-42.8, .24, .24)
        self.assertEqual(outer.phase, 'drive')
        self.assertLess(outer.bias, 0)
        self.assertGreater(outer.cool, .50)
        for i in range(7, 13):
            outer.update(-42.8, i*.04, i*.04)
            self.assertNotEqual(outer.phase, 'kick')

    def test_unresponsive_ball_stops(self):
        outer = single(-50)
        with self.assertRaisesRegex(RuntimeError, 'No progress'):
            for i in range(300):
                t = i*.01
                if i % 4 == 0:
                    outer.update(0., t, t)
                self.assertLessEqual(abs(outer.shaft_goal(.01, t-outer.last_t)), 156)

    def test_slew_stale_frames_and_reset(self):
        outer = single(-40)
        outer.reset(33.)
        outer.update(0., 0., 0.)
        self.assertAlmostEqual(outer.shaft_goal(.01, .02), 22.5)
        self.assertAlmostEqual(outer.shaft_goal(.01, .15), 22.5)
        outer.update(-40, .01, .15)
        self.assertEqual(outer.last_t, 0.)
        with self.assertRaises(RuntimeError):
            outer.update(0., 0., .02)
        for dt, age in ((.061, .01), (.01, .5), (.01, -.01)):
            with self.assertRaises(RuntimeError):
                outer.shaft_goal(dt, age)
        outer.reset()
        self.assertEqual(outer.applied, 0.)
        self.assertFalse(outer.history)
        outer.update(0., 0., 0.)
        self.assertAlmostEqual(outer.shaft_goal(.01, 0.), -5.2)

    def test_real_profile_selection(self):
        with patch.dict(sys.modules, {'termios': object()}):
            config = runpy.run_path(str(Path(__file__).resolve().parents[1] / 'apps' / 'serial_control.py'))
        args = config['BALANCE_SINGLE_PARAMS']
        self.assertIn('--smooth-single', args)
        self.assertEqual(args[args.index('--kick-max')+1], '156')
        self.assertNotIn('--smooth-single', config['BALANCE_SEQ_PARAMS'])
        legacy = OuterLoop(target_mm=40)
        self.assertEqual(legacy.update(0., 0., 0.)[0], 44.)
        legacy.update(1., .03, .03)
        v = legacy.speed
        legacy.set_target(-40)
        self.assertEqual(v, legacy.speed)
        self.assertNotIsInstance(legacy, SmoothSingle)

    def test_left_limit_changes_only_the_bias_ceiling(self):
        for target, cap in ((50, 55), (0, 55), (-40, 55), (-45, 66.5), (-50, 78)):
            outer = single(target)
            self.assertEqual(outer.bias_max, cap)
            self.assertEqual(outer.bias, 0)
            self.assertEqual(outer.kick_max, 156)
            self.assertAlmostEqual(outer.limit * 360 / 4096, 9.5)

    def test_load_uses_encoder_only_while_rolling(self):
        for sign in (-1, 1):
            outer = single(0)
            for i in range(100):
                t = i * .01
                if i % 4 == 0:
                    # Constant velocity with a nonzero shaft angle.
                    outer.update(sign * (15 - 10*t), t, t)
                outer.observe_shaft(t, -sign * 42)
            self.assertAlmostEqual(outer.bias, -sign * 42, delta=3)
            before = outer.bias
            outer.speed = 0
            outer._learn_load(1., 1.)
            self.assertEqual(before, outer.bias)
            self.assertFalse(outer.moving)
            outer.reset()
            self.assertFalse(outer.shaft)
            self.assertEqual(outer.bias, 0)

    def test_load_excludes_missing_encoder_and_direction_change(self):
        outer = single(-40)
        outer.speed = -12
        for i in range(10):
            outer._learn_load(i/30, 8)
        self.assertEqual(outer.bias, 0)
        outer.speed = 8
        outer._learn_load(10/30, 8)
        self.assertEqual(len(outer.moving), 1)
        with self.assertRaises(ValueError):
            outer.observe_shaft(1., float('nan'))

    def test_virtual_rail(self):
        for target, start in ((-40, 3.84), (-50, 16.22), (40, -4), (50, -16)):
            result, _, flips, _, peak = simulate(target, start, 65, 1.6, 25, 4, True)
            self.assertIn(result, ('within2', 'within5'))
            self.assertLess(flips, 5)
            self.assertLess(peak, 14)


if __name__ == '__main__':
    unittest.main()
