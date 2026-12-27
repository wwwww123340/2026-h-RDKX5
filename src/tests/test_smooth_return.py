"""Return profile and serial dispatch. No hardware."""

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
from pathlib import Path
import runpy
import sys
import unittest
from unittest.mock import patch

from analysis.sequence_study import profile, simulate
from control.single_study import single


class ReturnTests(unittest.TestCase):
    def test_dispatch(self):
        with patch.dict(sys.modules, {'termios': object()}):
            args = runpy.run_path(str(Path(__file__).resolve().parents[1] / 'apps' / 'serial_control.py'))['target_args']
        a = args([50., -50.])
        self.assertIn('--smooth-return', a)
        self.assertNotIn('--smooth-single', a)
        for option, value in (('--targets', '50.00,-50.00'), ('--arrive-mm','3'),
                              ('--touch-ahead','0'), ('--kick-max','156'), ('--limit-deg','9.5')):
            self.assertEqual(a[a.index(option)+1], value)
        self.assertIn('--smooth-single', args([-50.]))
        for targets in ([-50.], [50., -49.], [50., -50., 0.], [0., -50.]):
            self.assertNotIn('--smooth-return', args(targets))

    def test_handoff_preserves_velocity_and_command(self):
        outer = profile(True)
        self.assertEqual((outer.vmax_ball, outer.brake_accel), (45, 70))
        for i in range(11):
            t = .04*i
            outer.update(38 + i, t, t)
            outer.shaft_goal(.01, 0)
        v, applied = outer.speed, outer.applied
        self.assertGreater(v, 0)
        outer.bias = 18
        outer.set_target(-50.)
        self.assertEqual(outer.speed, v)
        self.assertEqual(outer.last_t, .4)
        self.assertEqual(outer.applied, applied)
        self.assertEqual(outer.bias, 0)
        self.assertEqual(outer.bias_max, 78)
        self.assertEqual((outer.vmax_ball, outer.brake_accel), (38, 55))
        self.assertLess(outer.goal, 0)
        self.assertEqual(outer.phase, 'drive')
        self.assertLessEqual(abs(outer.shaft_goal(.01, 0)-applied), 10.501)
        self.assertEqual(outer.shaft_goal(.01, .12), outer.applied)
        with self.assertRaises(RuntimeError):
            outer.update(48, .4, .4)

    def test_final_behavior_matches_single(self):
        outer = profile(True)
        outer.set_target(-50.)
        fixed = single(-50)
        for i in range(60):
            t = i / 30
            x = -49.4 + (-1)**i * .1
            self.assertEqual(outer.update(x, t, t), fixed.update(x, t, t))
            self.assertEqual(outer.shaft_goal(.01, 0), fixed.shaft_goal(.01, 0))
        self.assertEqual(outer.phase, 'center')

    def test_short_approach_and_no_motion_timeout(self):
        outer = profile(True)
        outer.update(43, 0., 0.)
        self.assertTrue(outer.short_approach)
        self.assertAlmostEqual(outer.goal, 40.)
        with self.assertRaisesRegex(RuntimeError, 'No progress'):
            for i in range(1, 90):
                outer.update(43, i/30, i/30)
                outer.shaft_goal(.01, 0.)

    def test_crossing_and_hold(self):
        for start in (-.27, 27.):
            outcome, peak, flips, jump, overshoot = simulate(True, start, 1.8, 4, 25, 70)
            self.assertIn(outcome, ('within2', 'within5'))
            self.assertTrue(50 <= peak < 56)
            self.assertLess(jump, 1.)
            self.assertLess(flips, 5)
            self.assertLess(overshoot, 2.)
