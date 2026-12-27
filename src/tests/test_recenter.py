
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
import unittest
import recenter as rc
from control.simulate_return import run


class RecoveryTests(unittest.TestCase):
    def test_isolated_nine_cm_window(self):
        for x in (-37,-36.65,-35,-33):
            with self.assertRaises(RuntimeError):
                rc.Return(x)
            p=rc.Return(x,nine=True)
            self.assertEqual(p.update(x,0,0,2,3),(39,'start'))
            self.assertEqual(p.update(x,0,38,2.3,3),(0,'no_motion'))
            for bad in (x-3.01,8.01):
                with self.assertRaises(RuntimeError):
                    p.update(bad,0,0,2,3)
        for x in (-37.01,-32.99,-19,35,float('nan')):
            with self.assertRaises(RuntimeError):
                rc.Return(x,nine=True)
        with self.assertRaises(RuntimeError):
            rc.check_start([-35,-34.1],nine=True)

    def test_predictive_frame_age_and_guards(self):
        for sign in (-1,1):
            p=rc.PredictiveReturn(sign*18)
            args=(sign*8,-sign*18,-sign*12,1.,4.)
            target,phase=p.update(*args,age=.02)
            self.assertGreater(target*sign,0)
            self.assertEqual(phase,'brake')
            short=p.stop_mm
            p.update(*args,age=.09)
            self.assertGreater(p.stop_mm,short)
            self.assertEqual(p.update(sign,0,0,2,3),(0,'hold'))
            self.assertIsNone(p.stop_mm)
            for age in (-.01,.096,float('nan')):
                with self.assertRaises(RuntimeError):
                    p.update(*args,age=age)
            for v,pos in ((61,0),(0,-46)):
                with self.assertRaises(RuntimeError):
                    p.update(sign*10,v,pos,1,3)

    def test_start_and_corridor(self):
        for side in (-1,1):
            self.assertEqual(rc.check_start([side*12]*5),side*12)
            for offset in (6,21):
                with self.assertRaises(RuntimeError):
                    rc.check_start([side*offset])
            for pos in (15.01,-8.01):
                self.assertTrue(rc.outside(side*pos,side*12))
            self.assertFalse(rc.outside(side*4,side*12))
            with self.assertRaises(RuntimeError):
                rc.Return(12*side).update(12*side,61,0,.2,5)
        for samples in ([8,-8],[9,10],[float('nan')]):
            with self.assertRaises(RuntimeError):
                rc.check_start(samples)

    def test_direction_and_braking(self):
        for side in (-1,1):
            p=rc.Return(side*15)
            target,phase=p.update(side*15,0,0,.2,5)
            self.assertLess(side*target,0)
            target,phase=p.update(side*8,-side*18,-side*12,1,4)
            self.assertGreater(side*target,0)
            self.assertEqual(phase,'brake')
            self.assertEqual(p.update(side,0,0,2,3),(0,'hold'))

    def test_crossing_and_gaps_are_not_stability(self):
        pts=[(i*.05,-12 if i<10 else 0 if i<50 else 6) for i in range(80)]
        stats=rc.metrics(pts)
        self.assertEqual(stats['overshoot_mm'],6)
        self.assertEqual(stats['first_entry_s'],.5)
        self.assertFalse(stats['stable'])
        with self.assertRaises(ValueError):
            rc.metrics(pts[:30]+pts[31:])

    def test_simulated_recovery_and_stiction(self):
        for start in (-20,-12,12,20):
            for threshold in (8,18,28,38):
                h=run(start,threshold)
                result=rc.metrics([(row[0],row[1]) for row in h])
                self.assertEqual(result['stable'],threshold<=28)
                if threshold>30:
                    self.assertEqual(h[-1][4],'no_motion')
                    self.assertLess(abs(h[-1][3]),2.5)
                self.assertLessEqual(h[-1][5],135)

    def test_left_release_ramp(self):
        self.assertEqual(rc.launch_limit(-14),30)
        self.assertEqual(rc.launch_limit(18),30)
        policy=rc.Return(-16)
        self.assertEqual(policy.update(-16,0,0,1.8,3.9),(39,'start'))
        target,phase=policy.update(-15.7,3,37,2.,3.7)
        self.assertLess(target,0)
        self.assertEqual(phase,'brake')
        self.assertEqual(rc.Return(-16).update(-16,0,37,2.3,3.4),(0,'no_motion'))
