"""No GPIO, camera or serial access."""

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

from analysis.sequence_study import profile, simulate
from tools.sequence_score import score


class FastTests(unittest.TestCase):
    def test_brake_release(self):
        loop = profile(True, True)
        loop.speed = -12.
        self.assertAlmostEqual(loop._brake_release(0., 110.), 8.8)
        for err, accel in ((-3., 110.), (3., 110.), (0., 65.), (0., -110.)):
            self.assertEqual(loop._brake_release(err, accel), 0.)
        for speed in (0., 10., -50.):
            loop.speed = speed
            self.assertEqual(loop._brake_release(0., 110.), 0.)

    def test_hill_assist(self):
        loop = profile(True, True)
        loop.speed = 40.
        self.assertEqual(loop._hill_assist(-18.), 25.)
        for err in (-50., -29., -7., 0., 20.):
            self.assertEqual(loop._hill_assist(err), 0.)
        loop.speed = 47.5
        self.assertEqual(loop._hill_assist(-18.), 12.5)
        loop.speed = 55.
        self.assertEqual(loop._hill_assist(-18.), 0.)
        loop.speed = 0.
        self.assertLessEqual(loop._drive(-18.), loop.limit)
        with patch.object(loop, '_hill_assist', side_effect=AssertionError):
            loop.short_approach = True
            loop._drive(-10.)
            loop.short_approach = False
            loop.set_target(-50)
            loop._drive(45.)

    def test_opt_in(self):
        with patch.dict(sys.modules, {'termios': object()}):
            args = runpy.run_path(str(Path(__file__).resolve().parents[1] / 'apps' / 'serial_control.py'))['target_args']
        before = args([50,-50])
        fast = args([50,-50], fast=True)
        self.assertIn('--fast-return', fast)
        self.assertNotIn('--fast-return', before)
        self.assertEqual(before, args([50,-50]))
        self.assertEqual(fast[fast.index('--vmax-ball')+1], '58')
        self.assertEqual(fast[fast.index('--arrive-mm')+1], '2.5')
        for target in ([-50], [50,0], [-50,50]):
            with self.assertRaises(ValueError):
                args(target, fast=True)

    def test_unchanged_limits(self):
        fast, stable = profile(True, True), profile(True)
        for loop in (fast, stable):
            loop.update(48, 0, 0)
            loop.set_target(-50)
        self.assertEqual((fast.vmax_ball, stable.vmax_ball), (58,38))
        self.assertEqual(fast.limit, stable.limit)
        self.assertEqual(fast.kick_max, stable.kick_max)
        fast.observe_shaft(.01, -90)
        fast.update(-42, .04, .04)
        self.assertLessEqual(abs(fast.goal), fast.limit)
        held = fast.shaft_goal(.01, 0)
        self.assertEqual(held, fast.shaft_goal(.01, .11))

    def test_simulation(self):
        timing = {}
        result, peak, _, _, overshoot = simulate(True, -1.08, 1.8, 4, 25, 45,
                                                fast=True, timing=timing)
        self.assertEqual(result, 'within2')
        self.assertTrue(50 <= peak <= 53)
        self.assertLessEqual(overshoot, 3)
        self.assertTrue(0 < timing['settled'] < 25)

    def test_fresh_only_and_rebound(self):
        def row(t, x, n=0, fresh=1):
            return dict(phase='drive', t_s=t, steps=n, fresh=fresh,
                        target_mm=-50 if t>3 else 50, x_mm=x)
        trace = [row(0,0),row(.1,0,1),row(2,50),row(4,-49),row(4.5,-54,0,0),
                 row(5.7,-50,-1),row(6,-49)]
        good = score(trace)
        self.assertEqual((good['pass5'],good['settled_s'],good['last_step_s']), (1,3.9,5.6))
        for bad in (trace+[row(7,-45),row(8,-49),row(10,-50)],
                    trace[:2]+trace[3:],trace[:4],trace+[row(7,-54)]):
            self.assertEqual(score(bad)['pass5'],0)
