"""Controller checks without a camera, PWM output or GPIO access."""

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
from types import SimpleNamespace
import unittest

from control.cascade import Cascade
from control.handoff import travel,start_check
from hardware.shaft import LEVEL_DUTY
from vision.vision_stream import Latest


class CascadeTests(unittest.TestCase):
    def test_extra_degree_is_local_to_94_launch(self):
        for x in (-32,-31,-30):
            p=Cascade(x,plus_one=True)
            p.observe(x,0,47,1.9,3.,1.,1.02,True)
            self.assertAlmostEqual((p.goal-39)*360/4096,1.)
            self.assertEqual(p.tick(47,1.9,3.,1.02),2)
            p.observe(x+.4,4,49,1.93,3.,1.03,1.05,True)
            self.assertLessEqual(p.goal,0)
            self.assertLess(p.tick(49,1.93,3.,1.05),0)
        for x in (-32.01,-29.99,-35,-19,31):
            with self.assertRaises(RuntimeError):
                Cascade(x,plus_one=True)
        self.assertEqual(Cascade(-35,nine=True).limit,39)
        self.assertEqual(Cascade(-19).limit,39)
        with self.assertRaises(RuntimeError):
            Cascade(-31,plus_one=True,nine=True)

    def test_plus_one_positive_reserve_and_encoder_history(self):
        def check(ab,step=0,origin=0,peak=None,plus=True):
            angle=SimpleNamespace(low=min(0,ab),high=max(0,ab) if peak is None else peak)
            travel(angle,origin,ab,LEVEL_DUTY+(ab+origin)/4096,False,
                   balancing=True,steps=step,plus_one=plus)
        check(47,2)
        check(53,-3)
        for args in [(48,2),(47,2,1),(54,0),(52,0,2),(10,0,0,54),(-46,0),(-40,-2)]:
            with self.assertRaises(RuntimeError):
                check(*args)
        with self.assertRaises(RuntimeError):
            check(47,plus=False)
        with self.assertRaises(RuntimeError):
            start_check(-2.01,False,plus_one=True)
        start_check(4.,False,plus_one=True)
        with self.assertRaises(RuntimeError):
            start_check(8.01,False,plus_one=True)
        check(43,2,4)
        with self.assertRaises(RuntimeError):
            check(44,2,4)

    def test_shaft_uses_live_feedback_without_advancing_vision(self):
        p=Cascade(-19)
        p.observe(-19,0,0,.2,5,1.,1.02,True)
        self.assertEqual(p.tick(0,.2,5,1.02),3)
        self.assertEqual(p.tick(3,.24,4.96,1.06),0)
        self.assertEqual(p.stamp,1.)
        self.assertEqual(p.goal,4)
        with self.assertRaises(RuntimeError):
            p.observe(-19,0,0,.26,4.9,1.,1.08,True)
        with self.assertRaises(RuntimeError):
            p.tick(3,.3,4.9,1.096)

    def test_early_release_and_braking(self):
        for start in (-35, -19, 19):
            direction=1 if start<0 else -1
            p=Cascade(start,nine=start==-35)
            p.observe(start,0,25*direction,1.,4.,1.,1.02,True)
            self.assertGreater(p.goal*direction,0)
            p.observe(start+.4*direction,2*direction,27*direction,1.03,4.,1.03,1.05,True)
            self.assertIn(p.phase,('brake','unload'))
            self.assertLess(p.tick(27*direction,1.03,4.,1.05)*direction,0)
            p.observe(-8*direction,24*direction,10*direction,1.1,4.,1.1,1.12,True)
            self.assertEqual(p.phase,'brake')
            self.assertGreater(p.stop_mm,8)
            self.assertLess(p.goal*direction,0)
            p.observe(0,0,0,1.14,4.,1.14,1.16,True)
            self.assertEqual((p.goal,p.phase,p.stop_mm),(0,'hold',None))

    def test_age_and_limits(self):
        p=Cascade(-35,nine=True)
        p.observe(-35,0,0,.2,5,1.,1.02,True)
        self.assertEqual(p.tick(0,.25,4.95,1.07),2)
        self.assertEqual(p.tick(0,.26,4.94,1.08),0)
        for bad in (float('nan'),46,-46):
            with self.assertRaises(RuntimeError):
                p.tick(bad,.21,5,1.03)
        for x,speed in [(-38.01,0),(8.01,0),(-35,60.1)]:
            with self.assertRaises(RuntimeError):
                Cascade(-35,nine=True).observe(x,speed,0,.2,5,1.,1.02,True)

    def test_timeout_cannot_relaunch(self):
        p=Cascade(-35,nine=True)
        p.observe(-35,0,36,2.24,3.,1.,1.02,True)
        self.assertLess(p.tick(36,2.26,3.,1.04),0)
        p.observe(-33,4,33,2.27,3.,1.03,1.05,True)
        self.assertEqual((p.goal,p.phase),(0,'no_motion'))

    def test_nonblocking_camera_keeps_first_fault(self):
        slot=Latest()
        self.assertIsNone(slot(0,optional=True))
        with self.assertRaises(TimeoutError):
            slot(0)
        fail=SimpleNamespace(ball=None)
        slot.put(fail)
        slot.put(SimpleNamespace(ball=(0,)))
        self.assertTrue(slot.pending())
        self.assertIs(slot(0,optional=True),fail)
        self.assertFalse(slot.pending())
        slot.abort(RuntimeError('camera stopped'))
        with self.assertRaisesRegex(RuntimeError,'camera stopped'):
            slot(0,optional=True)
