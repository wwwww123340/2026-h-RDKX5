"""Synthetic GPIO and shaft responses only."""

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
import csv
import tempfile
import unittest
from pathlib import Path
from statistics import median
from unittest.mock import Mock, patch
import hardware.home as home


class Feedback:
    def __init__(self,origin):
        self.origin=origin
        self.low=self.high=self.ab=0

    def __call__(self):
        return self.ab,home.LEVEL_DUTY+(self.origin+self.ab)/4096

    def step(self,n):
        self.ab+=round(1.28*n)
        self.low=min(self.low,self.ab)
        self.high=max(self.high,self.ab)


class HomeTest(unittest.TestCase):
    @patch('hardware.home.time.sleep',return_value=None)
    def test_recorded_return_then_simulated_tail(self,_):
        base=FIXTURES / 'home_2202748504801'
        with base.with_suffix('.csv').open() as file:
            rows=list(csv.DictReader(file))
        pwm,ab,lost,bad=home.decode(base.with_suffix('.edges').read_text().splitlines())
        self.assertEqual((lost,bad),(0,0))
        origin=home.error(median(d for t,d in pwm if t<ab[0][0]))
        f=Feedback(origin)
        calls=[]
        def read():
            if rows:
                row=rows.pop(0)
                f.ab=int(row['ab'])
                f.low=min(f.low,f.ab)
                return f.ab,home.LEVEL_DUTY+float(row['offset_counts'])/4096
            if len(calls)==32:
                f.ab=f.low=ab[-1][1]
                return f.ab,median(d for _,d in pwm[-40:])
            return f()
        read.low=-6
        read.high=0
        def step(n):
            calls.append(n)
            if len(calls)<=32:
                self.assertEqual(n,-4)
            else:
                # No measurements beyond burst 32. Simulate lower response.
                f.ab+=-4 if n==-4 else -1
                read.low=min(read.low,f.ab)
        home.move(read,origin,step,Mock())
        self.assertFalse(rows)
        self.assertGreater(len(calls),32)
        self.assertLessEqual(sum(map(abs,calls)),172)
        self.assertLessEqual(abs(home.error(f()[1])),home.TOLERANCE)

    def test_budget_requires_both_sensors(self):
        for sign in (-1,1):
            def budget(used,ab_progress,pwm_progress):
                return home.pulse_budget(152*sign,-5*sign,used,
                                         (-5-ab_progress)*sign,(152-pwm_progress)*sign)
            self.assertEqual(budget(28,26,26),131)
            self.assertEqual(budget(128,122,121.8),172)
            with self.assertRaises(RuntimeError):
                budget(32,25,28)
            with self.assertRaises(RuntimeError):
                budget(32,28,25)
            with self.assertRaises(RuntimeError):
                budget(32,-32,-32)

    @patch('hardware.home.time.sleep',return_value=None)
    def test_readonly_power_return(self,_):
        duty=.64481596
        cycle=home.Cycle()
        for _ in range(12):
            self.assertIsNone(cycle.feed('quiet',None))
        for _ in range(3):
            self.assertIsNone(cycle.feed('stable',duty))
        detected=cycle.feed('stable',duty)
        self.assertEqual(detected,duty)
        with patch('hardware.home.encoder') as enc, patch('hardware.motor.drive') as drive, patch('builtins.print'):
            enc.return_value.__enter__.return_value=Feedback(home.error(duty))
            home.run(False,detected)
            drive.assert_not_called()
            enc.return_value.__enter__.return_value=Feedback(245)
            with self.assertRaises(RuntimeError):
                home.run(True)
            drive.assert_not_called()

    def test_cycle(self):
        cycle=home.Cycle()
        def feed(states):
            return [v for s in states if (v:=cycle.feed(
                {'q':'quiet','s':'stable','u':'unstable'}[s],.6057)) is not None]
        self.assertFalse(feed('ssssssssqqqqussssssss'))
        self.assertFalse(feed('qqqqqssusss'))
        self.assertEqual(feed('ssssssssss'),[.6057])
        self.assertFalse(feed('qqqqq'+'u'*11+'s'*5))

    def test_bad_data_is_not_off(self):
        self.assertEqual(home.classify(['start 0'])[0],'quiet')
        self.assertEqual(home.classify(['start 0','12 8 1 2'])[0],'unstable')
        self.assertEqual(home.classify(['start 0','12 8 1 1'])[0],'unstable')
        with self.assertRaises(RuntimeError):
            home.classify([])

    @patch('hardware.home.time.sleep',return_value=None)
    def test_boot_skips_out_of_range_or_unstable(self,_):
        for f,need in ((Feedback(245),False),(Feedback(0),True)):
            with patch('hardware.home.encoder') as enc, patch('hardware.home.run') as run, patch('builtins.print'):
                enc.return_value.__enter__.return_value=f
                self.assertEqual(home.boot_once(True),need)
                run.assert_not_called()

    @patch('hardware.home.time.sleep',return_value=None)
    def test_boot_arms_only_when_needed(self,_):
        with patch('hardware.home.encoder') as enc, patch('hardware.home.run') as run, patch('builtins.print'):
            enc.return_value.__enter__.return_value=Feedback(120)
            self.assertTrue(home.boot_once(True,2))
            run.assert_called_once_with(True,home.LEVEL_DUTY+120/4096,2,automatic=True)

    @patch('hardware.home.time.sleep',return_value=None)
    def test_auto_start_reserve_and_recheck(self,_):
        with patch('hardware.home.encoder') as enc, patch('hardware.motor.drive') as drive:
            for counts in (-200,200):
                enc.return_value.__enter__.return_value=Feedback(counts)
                with self.assertRaisesRegex(RuntimeError,'automatic start range'):
                    home.run(True,home.LEVEL_DUTY+counts/4096,3,automatic=True)
            enc.return_value.__enter__.return_value=Feedback(100)
            with self.assertRaisesRegex(RuntimeError,'Position changed'):
                home.run(True,home.LEVEL_DUTY+110/4096,3,automatic=True)
            drive.assert_not_called()

    def test_service_hold_and_drift(self):
        unit=(SERVICES / 'beam-home.service').read_text(encoding='utf8')
        cmd=next(line for line in unit.splitlines() if line.startswith('ExecStart=')).split()
        self.assertEqual(cmd[cmd.index('--hold-seconds')+1],'3')
        self.assertTrue({'--boot','--watch','--repeat','--arm'} <= set(cmd))
        with patch('hardware.home.time') as clock:
            clock.monotonic.side_effect=lambda:clock.sleep.call_count*.05
            log=Mock()
            home.hold(Feedback(2),2,(-16,16),log,3)
            self.assertEqual(log.writerow.call_count,60)
            clock.sleep.reset_mock()
            with self.assertRaisesRegex(RuntimeError,'while holding'):
                home.hold(Feedback(4),4,(-16,16),log,3)

    @patch('hardware.home.time.sleep',return_value=None)
    def test_release_rebound_within_rest_tolerance(self,_):
        class Shaft:
            done=False
            def __init__(self):
                self.ab=self.low=self.high=0
            def __call__(self):
                if self.done:
                    self.ab=-15
                    self.low=-15
                    self.high=0
                    return self.ab,home.LEVEL_DUTY+5/4096
                self.low=self.high=0
                return 0,home.LEVEL_DUTY+20/4096
        shaft=Shaft()
        class FakeEncoder:
            def __enter__(self):
                return shaft
            def __exit__(self,*_):
                return False
        class FakeDrive:
            def __enter__(self):
                return Mock(),Mock()
            def __exit__(self,*_):
                return False
        def fake_move(read,origin,step,log):
            shaft.done=True
            return (-16,40)
        with tempfile.TemporaryDirectory() as tmp, patch('hardware.home.ROOT',Path(tmp)), \
                patch('hardware.home.encoder',return_value=FakeEncoder()), \
                patch('hardware.home.move',side_effect=fake_move), \
                patch('hardware.home.signal',Mock()), \
                patch('hardware.motor.drive',return_value=FakeDrive()), \
                patch('builtins.print'):
            home.run(True)

    @patch('hardware.home.time.sleep',return_value=None)
    def test_return_both_directions(self,_):
        for pos in range(-227,228):
            f=Feedback(pos)
            origin=home.initial(f)
            home.move(f,origin,f.step,Mock())
            self.assertLessEqual(abs(home.error(f()[1])),home.TOLERANCE)
            self.assertLessEqual(max(abs(pos+f.low),abs(pos+f.high)),home.ANGLE_LIMIT)
            plan,residual=home.preview(pos)
            self.assertLessEqual(abs(residual),home.TOLERANCE)
            self.assertTrue(all(0<abs(n)<=4 and n*pos<0 for n in plan))

    @patch('hardware.home.time.sleep',return_value=None)
    def test_large_return_with_enable_shift(self,_):
        for duty in (.64481596,2*home.LEVEL_DUTY-.64481596):
            x=home.error(duty)
            for shift in (-36,-13,0,13,36):
                f=Feedback(x)
                f.ab=shift
                f.low=min(shift,0)
                f.high=max(shift,0)
                home.move(f,x,f.step,Mock())
                self.assertLessEqual(abs(home.error(f()[1])),home.TOLERANCE)
        f=Feedback(160)
        f.low=-20
        with self.assertRaisesRegex(RuntimeError,'enable'):
            home.move(f,160,f.step,Mock())

    @patch('hardware.home.time.sleep',return_value=None)
    def test_recorded_engagement_then_simulated_feedback(self,_):
        lines=(FIXTURES / 'home_2025477550373.edges').read_text().splitlines()
        pwm,ab,lost,invalid=home.decode(lines)
        self.assertEqual((lost,invalid),(0,0))
        origin=home.error(median(d for t,d in pwm if t<ab[0][0]))
        f=Feedback(origin)
        f.high=max(n for t,n in ab)
        f.ab=ab[-1][1]
        self.assertEqual((f.high,f.ab),(34,28))
        # Actual recording stops here. Simulate the same shaft remaining
        # stable for the extra observation window and responding to steps.
        log=Mock()
        bounds=home.move(f,origin,f.step,log)
        self.assertEqual([c.args[0][0] for c in log.writerow.call_args_list[:3]],['engage']*3)
        self.assertEqual(log.writerow.call_args_list[3].args[0][-1],-4)
        self.assertLessEqual(abs(home.check(f,origin,bounds)[1]),home.TOLERANCE)

    @patch('hardware.home.time.sleep',return_value=None)
    def test_unstable_or_excessive_enable_never_steps(self,_):
        class Unstable(Feedback):
            def __call__(self):
                self.ab=3-self.ab
                return super().__call__()
        for f in (Feedback(120),Unstable(120)):
            f.high=37 if type(f)==Feedback else 3
            step=Mock()
            with self.assertRaises(RuntimeError):
                home.move(f,120,step,Mock())
            step.assert_not_called()

    @patch('hardware.home.time.sleep',return_value=None)
    def test_refuse_faults(self,_):
        for pos in [-245,-228,228,245,float('nan')]:
            with self.assertRaises(RuntimeError):
                home.initial(Feedback(pos))
        f=Feedback(20)
        for action in (lambda n:None,lambda n:f.step(-n)):
            with self.assertRaises(RuntimeError):
                home.move(f,20,action,Mock())
        f=Feedback(20)
        f.low=-46
        with self.assertRaises(RuntimeError):
            home.check(f,20)
        with self.assertRaises(RuntimeError):
            home.check(Feedback(20),10)
