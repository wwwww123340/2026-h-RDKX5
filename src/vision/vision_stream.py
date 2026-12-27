"""Independent camera and BPU workers. This module never drives the motor."""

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
from collections import Counter
from contextlib import contextmanager
import csv
from dataclasses import dataclass
import json
from pathlib import Path
from threading import Condition, Event, Thread
import time
import cv2
import numpy as np
from observe import latest_camera, annotate
from vision.vision import detector, rail, PROFILES
from control.tracking import BallTrack
from silver import silver


@dataclass
class Result:
    seq: int
    stamp: float
    done: float
    frame: object
    track: object
    ball: object
    status: str
    raw: int
    source: str='yolo'
    estimate: float=None
    velocity: float=None
    cv_x: float=None
    yolo_x: float=None

    @property
    def x(self):
        return self.ball[0] if self.ball else None


def detect_frame(model,seq,stamp,frame,tracker=None,profile='auto'):
    track=rail(frame,PROFILES[profile][2],clean=tracker is not None)
    if track is None and tracker is not None:
        track=rail(frame,90 if profile=='short' else 115,clean=True)
    candidate=silver(frame,track) if tracker is not None else None
    cx=candidate[0] if candidate else None
    run=tracker is None or (track is not None and tracker.needs_yolo(stamp,cx))
    boxes,scores=model.detect(frame) if run else ([],[])
    valid=list(track.candidates(boxes,scores)) if track else []
    if tracker is not None:
        yx=valid[0][0] if len(valid)==1 else None
        measurement=tracker.update(stamp,cx,yx,rail_ok=track is not None,ambiguous=len(valid)>1)
        state=tracker.state
        ball=None
        reason=tracker.source
        if measurement is not None:
            ball=(*candidate,None) if candidate else valid[0]
            reason='ok'
        elif track is None:
            reason='rail_missing'
        elif len(valid)>1:
            reason='ambiguous'
        elif tracker.source=='lost':
            reason='unconfirmed' if cx is not None else ('filtered' if len(boxes) else 'no_detection')
        return Result(seq,stamp,time.monotonic(),frame,track,ball,reason,len(boxes) if run else -1,
                      tracker.source,*(state if state is not None else (None,None)),cx,yx)
    if track is None:
        status='rail_missing'
    elif not len(boxes):
        status='no_detection'
    elif not valid:
        status='filtered'
    elif len(valid)>1:
        status='ambiguous'
    else:
        status='ok'
    return Result(seq,stamp,time.monotonic(),frame,track,
                  valid[0] if status=='ok' else None,status,len(boxes))


class Latest:
    """Single consumer. A failed detection cannot be hidden by a newer good one."""
    def __init__(self,guard=None):
        self.guard=guard
        self.cv=Condition()
        self.latest=None
        self.failure=None
        self.error=None

    def put(self,item):
        with self.cv:
            self.latest=item
            if self.failure is None and (item.ball is None or
                    (self.guard and self.guard(item,item.done))):
                self.failure=item
            self.cv.notify_all()

    def abort(self,exc):
        with self.cv:
            self.error=exc
            self.cv.notify_all()

    def pending(self):
        with self.cv:
            return self.latest is not None or self.error is not None

    def read(self,timeout=.15,*,optional=False):
        with self.cv:
            if not self.cv.wait_for(lambda:self.latest is not None or self.error is not None,timeout):
                if optional:
                    return None
                raise TimeoutError('No fresh vision result')
            if self.error is not None:
                raise self.error
            item=self.failure or self.latest
            self.latest=self.failure=None
            return item

    __call__=read


@contextmanager
def results(model,on_capture,on_result,hybrid=False,profile='auto',guard=None):
    slot=Latest(guard)
    stop=Event()
    def infer():
        try:
            tracker=BallTrack() if hybrid else None
            with latest_camera(on_capture,profile) as get:
                while not stop.is_set():
                    item=detect_frame(model,*get(),tracker=tracker,profile=profile)
                    on_result(item)
                    slot.put(item)
        except Exception as exc:
            slot.abort(exc)
    worker=Thread(target=infer,daemon=True,name='ball-inference')
    worker.start()
    try:
        yield slot
    finally:
        stop.set()
        worker.join(5)
        if worker.is_alive():
            raise TimeoutError('Vision shutdown timeout')
        if slot.error is not None:
            raise slot.error


class Trace:
    def __init__(self):
        self.captures=[]
        self.rows=[]
        self.last=None
        self.fault=None
        self.motion=None
        self.max_speed=0.
        self.examples={}

    def capture(self,seq,ts):
        self.captures.append((seq,ts))

    def result(self,item):
        gap=item.seq-(self.last.seq if self.last else 0)-1
        self.rows.append((item.seq,item.stamp,item.done,1000*(item.done-item.stamp),
                          gap,item.status,item.raw,item.x,item.ball[3] if item.ball else None,
                          item.source,item.estimate,item.velocity,item.cv_x,item.yolo_x))
        if item.ball is None and self.fault is None:
            self.fault=item
        if item.ball is None:
            self.examples.setdefault(item.status,item)
        if item.ball and self.last and self.last.ball and gap==0:
            dt=item.stamp-self.last.stamp
            if .02<dt<.06:
                speed=abs(item.x-self.last.x)/dt
                if self.max_speed<speed<800:
                    self.max_speed=speed
                    self.motion=item
        self.last=item

    def save(self,prefix):
        with open(prefix+'.capture.csv','w',newline='') as file:
            out=csv.writer(file)
            out.writerow(('seq','read_monotonic_s'))
            out.writerows(self.captures)
        with open(prefix+'.vision.csv','w',newline='') as file:
            out=csv.writer(file)
            out.writerow(('seq','read_s','done_s','age_ms','skipped','status','raw_boxes','x_mm','score',
                          'source','estimate_mm','velocity_mm_s','cv_mm','yolo_mm'))
            out.writerows(self.rows)
        if not self.rows:
            return {}
        def rate(ts):
            return round((len(ts)-1)/(ts[-1]-ts[0]),2) if len(ts)>1 else None
        reads=[row[1] for row in self.captures]
        done=[row[2] for row in self.rows]
        x=[row[7] for row in self.rows if row[7] is not None]
        meta=dict(captured=len(reads),inferred=len(done),camera_fps=rate(reads),
                  sources=dict(Counter(row[9] for row in self.rows)),
                  yolo_calls=sum(row[6]>=0 for row in self.rows),
                  p50_read_to_result_ms=round(float(np.median([r[3] for r in self.rows])),2),
                  inference_fps=rate(done),status=dict(Counter(row[5] for row in self.rows)),
                  skipped_before_inference=sum(row[4] for row in self.rows),
                  pending_at_shutdown=len(reads)-self.last.seq,
                  capture_gaps_over_50ms=int(sum(np.diff(reads)>.050)),
                  p95_read_to_result_ms=round(float(np.percentile([r[3] for r in self.rows],95)),2),
                  median_mm=round(float(np.median(x)),3) if x else None,
                  std_mm=round(float(np.std(x)),3) if x else None)
        shots=[(self.last,'.jpg'),(self.fault,'.fault.jpg')]
        if self.max_speed>30:
            shots.append((self.motion,'.motion.jpg'))
        shots.extend((v,'.'+k+'.jpg') for k,v in self.examples.items() if v is not self.fault)
        for item,suffix in shots:
            if item:
                img=annotate(item.frame.copy(),item.track,item.ball)
                if item.velocity is not None and item.ball:
                    cv2.rectangle(img,(650,0),(1280,54),(27,32,38),-1)
                    cv2.putText(img,f'{item.source.upper()}    KF {item.estimate:+.1f} mm    {item.velocity:+.1f} mm/s',
                                (665,36),0,.77,(174,244,215),2,cv2.LINE_AA)
                cv2.putText(img,f'Frame {item.seq}   {item.status}   {(item.done-item.stamp)*1000:.0f} ms',
                            (20,695),cv2.FONT_HERSHEY_SIMPLEX,.74,(25,25,25),5,cv2.LINE_AA)
                cv2.putText(img,f'Frame {item.seq}   {item.status}   {(item.done-item.stamp)*1000:.0f} ms',
                            (20,695),cv2.FONT_HERSHEY_SIMPLEX,.74,(245,255,255),2,cv2.LINE_AA)
                if not cv2.imwrite(prefix+suffix,img):
                    raise IOError(prefix+suffix)
        return meta


@contextmanager
def stream(prefix,delay_ms=0,hybrid=False,profile='auto',guard=None):
    model=detector()
    trace=Trace()
    consumed=[]
    try:
        with results(model,trace.capture,trace.result,hybrid,profile,guard) as read:
            def receive(wait=None):
                if wait is None:
                    item=read(.15 if consumed else 5)
                else:
                    item=read(wait,optional=True)
                if item is not None:
                    consumed.append((item.seq,time.monotonic()))
                return item
            receive.pending=read.pending
            yield receive
    finally:
        meta=trace.save(prefix)
        meta.update(consumer_reads=len(consumed),simulated_delay_ms=delay_ms,hybrid=hybrid,profile=profile)
        Path(prefix+'.json').write_text(json.dumps(meta,indent=2))
        print(json.dumps(meta),flush=True)


if __name__=='__main__':
    ap=argparse.ArgumentParser()
    ap.add_argument('--seconds',type=float,default=10)
    ap.add_argument('--delay-ms',type=int,default=0)
    ap.add_argument('--out',default='recognition')
    ap.add_argument('--hybrid',action='store_true')
    ap.add_argument('--profile',choices=PROFILES,default='auto')
    args=ap.parse_args()
    if not 1<=args.seconds<=300 or not 0<=args.delay_ms<=500:
        ap.error('Use 1..300 seconds and 0..500 ms delay')
    with stream(args.out,args.delay_ms,args.hybrid,args.profile) as read:
        first=read()
        start=last=time.monotonic()
        while time.monotonic()-start<args.seconds:
            if args.delay_ms:
                time.sleep(args.delay_ms/1000)
            r=read()
            now=time.monotonic()
            if now-last>=1:
                print(r.seq,r.status,round(r.x,2) if r.ball else None,flush=True)
                last=now
