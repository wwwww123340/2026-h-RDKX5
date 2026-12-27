"""No camera, GPIO or BPU required."""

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
import json
import math
import unittest
from pathlib import Path
import cv2
import numpy as np
from control.controller import PD
from apps.measure import decode
from vision.vision import rail


def read(name):
    return cv2.imdecode(np.fromfile(FIXTURES / name,np.uint8),1)


class Checks(unittest.TestCase):
    def test_center_noise_and_release(self):
        from collections import deque
        from apps.trial import center_feedback
        window=deque(maxlen=5)
        for x in (1.4,1.29,1.45,1.38):
            self.assertFalse(center_feedback(window,x,1.2)[2])
        self.assertEqual(center_feedback(window,1.43,1.3),(1.4,0.,True))
        self.assertEqual(center_feedback(window,1.95,6.),(1.95,6.,False))

    def test_level_reference_and_sign(self):
        import csv, statistics
        from apps.trial import LEVEL_DUTY,approach
        with (FIXTURES / 'level_capture.csv').open() as file:
            sample=list(csv.DictReader(file))
        self.assertEqual(len(sample),120)
        self.assertEqual({r['ab'] for r in sample},{'0'})
        self.assertAlmostEqual(statistics.median(float(r['duty']) for r in sample),LEVEL_DUTY,places=7)
        def center(x,v=0):
            return approach(x,v,LEVEL_DUTY,LEVEL_DUTY,0,False,True)
        self.assertEqual(center(0),(0,0))
        self.assertLess(center(4)[1],0)
        self.assertGreater(center(-4)[1],0)
        self.assertLess(center(0,6)[1],0)

    def test_control_latches_unsafe_frames(self):
        from control.controller import vision_fault
        from vision.vision_stream import Latest,Result
        def frame(x,velocity=0.,done=.03):
            return Result(1,0,done,None,None,(x,20,20,None),'ok',1,'both',x,velocity)
        for bad,reason in [(frame(40.01),'outside_zone'),(frame(-41),'outside_zone'),
                           (frame(0,-96),'speed_limit'),(frame(0,0,.096),'stale'),
                           (frame(float('nan')),'invalid_measurement')]:
            slot=Latest(vision_fault)
            slot.put(bad)
            slot.put(frame(0))
            self.assertIs(slot.read(),bad)
            self.assertEqual(vision_fault(bad,bad.done),reason)
        self.assertIsNone(vision_fault(frame(40),.04))
        self.assertEqual(vision_fault(frame(8.1),.04,8),'outside_zone')
        pred=Result(4,0,.02,None,None,None,'prediction',0,'prediction',0,0)
        self.assertEqual(vision_fault(pred,.02),'prediction')
        self.assertEqual(vision_fault(frame(0),.2),'stale')

    def test_hybrid_rail_motion_frames(self):
        from vision.silver import silver
        for name,x in [('hybrid_roll.fault.jpg',-29.3),
                       ('hybrid_motion.rail_missing.jpg',70.1)]:
            frame=read(name)
            r=rail(frame,100,clean=True)
            self.assertIsNotNone(r)
            self.assertAlmostEqual(silver(frame,r)[0],x,delta=1)
            middle=r.marks[1]
            frame[:,middle-14:middle+14]=0
            self.assertIsNone(rail(frame,100,clean=True))
        blank=read('hybrid_roll.no_detection.jpg')
        r=rail(blank,100,clean=True)
        self.assertIsNotNone(r)
        self.assertIsNone(silver(blank,r))

    def test_hybrid_position_prediction_and_expiry(self):
        from control.tracking import BallTrack
        k=BallTrack()
        self.assertIsNone(k.update(0.,5.,None))
        self.assertEqual(k.update(.03,5.,5.1),5.)
        for i in range(1,5):
            self.assertIsNotNone(k.update(.03+i*.03,5+i,None))
        self.assertAlmostEqual(k.state[1],100/3,delta=3)
        for ts in (.18,.21):
            self.assertIsNone(k.update(ts,None,None))
            self.assertEqual(k.source,'prediction')
        self.assertIsNone(k.update(.24,None,None))
        self.assertIsNone(k.state)
        self.assertIsNone(k.update(.27,18,None))
        self.assertEqual(k.update(.3,18,18.5),18)
        self.assertEqual(k.state[1],0)

    def test_hybrid_check_reject_and_reacquire(self):
        from control.tracking import BallTrack
        k=BallTrack()
        k.update(0.,0.,.1)
        self.assertFalse(k.needs_yolo(.03,.2))
        self.assertTrue(k.needs_yolo(.03,18))
        self.assertIsNone(k.update(.03,18,-15))
        self.assertEqual(k.source,'conflict')
        self.assertIsNone(k.update(.06,18,None))
        self.assertEqual(k.update(.09,18,18),18)
        self.assertIsNone(k.update(.12,18,18,rail_ok=False))
        self.assertIsNone(k.state)
        k.update(.15,10,10)
        self.assertIsNone(k.update(.18,None,None,ambiguous=True))
        self.assertIsNone(k.state)

    def test_silver_comparison(self):
        from vision.cv_compare import silver
        ball=read('with_ball.jpg')
        empty=read('empty.jpg')
        self.assertIsNone(silver(empty,rail(empty)))
        self.assertIsNone(silver(ball,None))
        self.assertAlmostEqual(silver(ball,rail(ball))[0],35,delta=1)
        # Simulate horizontal motion blur on a real camera frame.
        blur=cv2.blur(ball,(33,1))
        self.assertAlmostEqual(silver(blur,rail(ball))[0],35,delta=1)

    def test_latest_result_preserves_detection_loss(self):
        from vision.vision_stream import Latest,Result
        slot=Latest()
        def send(seq,ok):
            slot.put(Result(seq,0,0,None,None,(5,0,0,.8) if ok else None,
                            'ok' if ok else 'no_detection',int(ok)))
        send(1,True)
        send(2,True)
        self.assertEqual(slot.read().seq,2)
        send(3,False)
        send(4,True)
        self.assertEqual(slot.read().status,'no_detection')
        with self.assertRaises(TimeoutError):
            slot.read(.001)
        slot.abort(IOError('camera disconnected'))
        with self.assertRaises(IOError):
            slot.read()

    def test_vision_reasons(self):
        from vision.vision_stream import detect_frame
        img=read('with_ball.jpg')
        class Detector:
            def detect(self,frame):
                return self.boxes,[.89]*len(self.boxes)
        model=Detector()
        ball=[992,411,1073,494]
        for boxes,reason in [([], 'no_detection'),([[360,266,402,310]],'filtered'),
                             ([ball,ball],'ambiguous'),([ball],'ok')]:
            model.boxes=boxes
            self.assertEqual(detect_frame(model,1,0,img).status,reason)
        self.assertEqual(detect_frame(model,1,0,np.zeros_like(img)).status,'rail_missing')

    def test_release_record_after_shutdown(self):
        from contextlib import contextmanager
        import tempfile
        import time
        from apps.trial import log_release
        state=[]
        @contextmanager
        def mock_drive():
            try:
                yield
            finally:
                state.append('off')
        def snapshot():
            self.assertEqual(state,['off'])
            return time.monotonic(),2.7
        def lost():
            raise RuntimeError('test missing signal')
        with tempfile.TemporaryDirectory() as tmp:
            file=Path(tmp)/'run.csv'
            with file.open('w') as log,self.assertRaisesRegex(RuntimeError,'original stop'):
                with log_release(True,log,snapshot,lost),mock_drive():
                    raise RuntimeError('original stop')
            self.assertIn('test missing signal',Path(str(file)+'.post.csv').read_text())

    def test_approach_bounds(self):
        from apps.trial import approach
        for offset in range(-55,56):
            duty=.60985+offset/4096
            for speed in (0,8):
                if abs(offset)>45:
                    with self.assertRaises(RuntimeError):
                        approach(-10,speed,.60985,duty,offset,False)
                else:
                    _,n=approach(-10,speed,.60985,duty,offset,False)
                    self.assertLess(abs(offset+1.28*n)*360/4096,4.1)
        self.assertGreater(approach(-11,0,.60985,.60985,0,False)[1],0)
        self.assertLess(approach(-11,8,.60985,.60985,0,False)[1],0)

    def test_event_order_and_loss(self):
        from apps.trial import ordered
        self.assertEqual([e[3] for e in ordered([b'120 8 2 5',b'100 1 1 4'],3)],[4,5])
        for lines in [[b'120 8 2 5'],[b'120 8 2 4']*2]:
            with self.assertRaises(RuntimeError):
                ordered(lines,3)

    def test_trial_limits(self):
        from apps.trial import plan
        self.assertEqual(plan(18,0,0),4)
        self.assertEqual(plan(-18,0,0),-4)
        self.assertEqual(plan(18,15,16),0)
        for args in [(0,23,15),(0,-23,-15),(12,0,10)]:
            with self.assertRaises(RuntimeError):
                plan(*args)

    def test_real_frame(self):
        r=rail(read('with_ball.jpg'))
        self.assertAlmostEqual(r.marks[1],781,delta=3)
        matches=list(r.candidates([[992,411,1073,494],[360,266,402,310]],[.77,.9]))
        self.assertEqual(len(matches),1)
        self.assertAlmostEqual(matches[0][0],35,delta=1)
        for x,d in zip(r.marks,(-50,0,50)):
            self.assertAlmostEqual(r.project(x,r.edge(x)),d)

    def test_occlusion(self):
        img=read('with_ball.jpg')
        img[:,700:840]=0
        self.assertIsNone(rail(img))
        self.assertIsNone(rail(np.zeros_like(img)))

    def test_reject_stale_missing_and_jumps(self):
        for bad in (None,float('nan'),46,-46,-30):
            p=PD()
            self.assertIsNone(p.update(8,0,0))
            self.assertIsNone(p.update(8,.05,.05))
            self.assertGreater(p.update(8,.10,.10),0)
            self.assertIsNone(p.update(bad,.15,.16))
            self.assertIsNone(p.update(8,.20,.20))
            self.assertIsNone(p.update(8,.26,.5))
            self.assertEqual(p.streak,0)

    def test_ideal_rolling_ball(self):
        for fps in (15,30):
            for x in (-35,0,35):
                dt=1/fps
                p=PD()
                v=tilt=0
                last=[]
                for i in range(6*fps):
                    target=p.update(x,i*dt,i*dt+.035)
                    a=-7000*math.sin(math.radians(tilt))
                    x+=v*dt+.5*a*dt**2
                    v+=a*dt
                    tilt=target or 0
                    self.assertLessEqual(abs(tilt),1.25)
                    last.append(abs(x))
                self.assertLess(max(last[-fps:]),1)

    def test_encoder_recording(self):
        root=FIXTURES
        stamps=json.loads((root/'jog_5025712667536.json').read_text())
        pwm,ab,lost,invalid=decode((root/'jog_5025712667536.txt').read_text().splitlines())
        self.assertEqual((lost,invalid),(0,0))
        self.assertGreater(len(pwm),2000)
        self.assertEqual([p for t,p in ab if t<stamps['enabled']][-1],-8)
        self.assertFalse(any(stamps['enabled']<=t<=stamps['held'] for t,p in ab))
        self.assertEqual(ab[-1][1],0)


if __name__=='__main__':
    unittest.main()
