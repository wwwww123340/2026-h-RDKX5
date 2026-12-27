"""Single-enable integration with a fake clock, camera, encoder and drive."""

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
from contextlib import nullcontext
import csv
import tempfile
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import control.handoff as handoff
import apps.trial as trial
import tools.balance_report as balance_report
import tools.response_report as response_report
from tests.test_home import Feedback


class Tests(unittest.TestCase):
    def test_original_limit_survives_handoff(self):
        f=Feedback(83)
        f.low=-101
        with self.assertRaisesRegex(RuntimeError,'Combined travel'):
            handoff.travel(f,83,-83,trial.LEVEL_DUTY,True,balancing=True)
        f.low=-93
        with self.assertRaisesRegex(RuntimeError,'reserve'):
            handoff.travel(f,83,-93,trial.LEVEL_DUTY-10/4096,True,steps=-4,balancing=True)
        with self.assertRaises(RuntimeError):
            handoff.start_check(83,False)
        with self.assertRaises(RuntimeError):
            handoff.start_check(-83,True)

    def cycle(self,fault=None,long_run=False,recovery=0,rolling=False,**options):
        clock=SimpleNamespace(t=0.)
        def advance(t):
            clock.t+=t
        clock.sleep=advance
        clock.monotonic=lambda:clock.t
        origin=-2 if recovery else 6 if long_run else 83
        shaft=Feedback(origin)
        events=[]
        gpio=SimpleNamespace(HIGH=1,LOW=0,output=lambda pin,value:events.append(value))
        def step(g,w,high,n):
            self.assertEqual(events,[1])
            shaft.step(n if high else -n)
            advance(.0045+(n-.5)/80 if options.get('cascade') else .046)
        next_at=0.
        def read(wait=None):
            nonlocal next_at
            if wait is not None and (clock.t+wait<next_at or fault=='freeze'):
                advance(wait)
                return None
            advance(.033 if wait is None else max(0.,next_at-clock.t))
            next_at=clock.t+.033
            if fault=='timeout' and events==[1]:
                advance(7.)
            if fault=='encoder' and events==[1]:
                shaft.ab=50 if options.get('cascade') else 1
            fail=(fault=='lost' and events==[1]) or (fault=='late_loss' and clock.t>4.5)
            x=recovery
            if rolling:
                # Measured-position input only. A smooth 2 s roll to the line.
                fraction=max(0.,min(1.,(clock.t-2.2)/2))
                x*=1-fraction**2*(3-2*fraction)
            return SimpleNamespace(stamp=clock.t-.02,done=clock.t,seq=round(clock.t*30),
                                   x=None if fail else x,status='prediction' if fail else 'ok',
                                   velocity=0.,source='cv',track=SimpleNamespace(marks=(0,1,2),edge=float))
        read.pending=lambda:clock.t>=next_at and fault!='freeze'
        with tempfile.TemporaryDirectory() as tmp, patch('apps.trial.signal'),patch('builtins.print'), \
             patch('apps.trial.time',clock),patch('hardware.home.time',clock),patch('control.handoff.time',clock), \
             patch('apps.trial.outputs',return_value=nullcontext((gpio,None))), \
             patch('apps.trial.burst',side_effect=step),patch('apps.trial.log_release',return_value=nullcontext()), \
             patch('apps.trial.stream',return_value=nullcontext(read)),patch('apps.trial.encoder',return_value=nullcontext(shaft)):
            path=Path(tmp)/'run.csv'
            with path.open('x',newline='') as log:
                with self.assertRaises((RuntimeError,TimeoutError)) if fault else nullcontext():
                    trial.trial(True,log,combined=not recovery,wide=not (long_run or recovery),
                                balance30=long_run,recovery=bool(recovery),**options)
            self.assertEqual(events,[1,0])
            with path.open() as file:
                rows=list(csv.DictReader(file))
            if fault in ('lost','timeout','encoder'):
                self.assertFalse(rows)
            else:
                self.assertTrue(rows)
                if options.get('cascade'):
                    self.assertTrue(any(r['new_frame']=='0' for r in rows))
                    self.assertTrue(all(abs(int(r['burst']))<=3 for r in rows))
                    self.assertLessEqual(sum(abs(int(r['burst'])) for r in rows),135)
                    if fault=='freeze':
                        self.assertFalse(any(int(r['burst']) for r in rows))
                        return
                if recovery:
                    self.assertEqual('stop_mm' in rows[0],bool(options.get('predictive') or options.get('cascade')))
                    phases={r['return_phase'] for r in rows}
                    if rolling:
                        self.assertTrue({'start','brake','hold'}<=phases,phases)
                        self.assertNotIn('no_motion',phases)
                        self.assertTrue(any(r['stop_mm'] for r in rows))
                        for old,new in zip(rows,rows[1:]):
                            if new['new_frame']=='0':
                                for key in ('seq','control_v_mm_s','steady'):
                                    self.assertEqual(old[key],new[key])
                    else:
                        self.assertIn('no_motion',phases)
                    self.assertLess(float(rows[-1]['t']),10)
                self.assertLess(abs(shaft.ab+origin),4)
                if long_run:
                    self.assertGreater(float(rows[-1]['t'])-float(rows[0]['t']),30)
                    self.assertLess(float(rows[-1]['t']),38)

    def test_timed_run(self):
        self.cycle(long_run=True)
        with self.assertRaises(ValueError):
            trial.trial(False,None,balance30=True,wide=True)

    def test_cascade_handoff_and_failures(self):
        self.cycle(recovery=-35,nine=True,cascade=True)
        self.cycle(recovery=14,cascade=True)
        for fault in ('lost','freeze','encoder','timeout'):
            self.cycle(fault=fault,recovery=-19,cascade=True)
        for options in (dict(),dict(recovery=True,predictive=True),dict(recovery=True,balance30=True)):
            with self.assertRaises(ValueError):
                trial.trial(False,None,cascade=True,**options)

    def test_cascade_rolling(self):
        for start in (-35,14,-14):
            self.cycle(recovery=start,nine=start==-35,cascade=True,rolling=True)

    def test_extra_degree_mode(self):
        for rolling in (False,True):
            self.cycle(recovery=-31,plus_one=True,cascade=True,rolling=rolling)
        for opts in ({},{'recovery':True},{'recovery':True,'cascade':True,'nine':True}):
            with self.assertRaises(ValueError):
                trial.trial(False,None,plus_one=True,**opts)

    def test_recovery(self):
        self.cycle(recovery=-36.65,nine=True)
        self.cycle(recovery=-35,nine=True,fault='lost')
        self.cycle(recovery=-15,predictive=True)
        for options in (dict(nine=True),dict(predictive=True),dict(nine=True,recovery=True,predictive=True)):
            with self.assertRaises(ValueError):
                trial.trial(False,None,**options)
        for start in (-12,12):
            self.cycle(recovery=start)
            self.cycle(recovery=start,fault='lost')
        for mode in ({'combined':True},{'wide':True},{'balance30':True}):
            with self.assertRaises(ValueError):
                trial.trial(False,None,recovery=True,**mode)

    def test_scoring(self):
        rows=[dict(seq=i,read_s=i/30,x_mm='4.9',status='ok',source='cv',age_ms=20)
              for i in range(901)]
        self.assertTrue(balance_report.score(rows)['met_duration'])
        self.assertFalse(balance_report.score(rows[:450]+rows[451:])['met_duration'])
        for change in [dict(source='prediction'),dict(x_mm=5.01),dict(status='lost'),dict(age_ms=96)]:
            bad=rows.copy()
            bad[450]=dict(rows[450],**change)
            self.assertFalse(balance_report.score(bad)['met_duration'])

    def test_response_excludes_homing_and_unexecuted_last_burst(self):
        home=[dict(phase='move',step='2'),dict(phase='verify',step='0')]
        timing=[dict(steps='2'),dict(steps='4')]
        rows=[dict(t='0',burst='4',x_mm='-3',ab='0'),
              dict(t='1',burst='2',x_mm='-2',ab='4')]
        result=response_report.response(rows,home,timing)
        self.assertEqual(result['control_window_steps'],4)
        self.assertEqual(result['reduction_mm'],1.)
        with self.assertRaises(ValueError):
            response_report.response(rows,home,timing[1:])

    def test_successful_handoff(self):
        self.cycle()

    def test_abort_during_return_or_hold(self):
        for fault in ('lost','late_loss','timeout','encoder'):
            with self.subTest(fault=fault):
                self.cycle(fault)
