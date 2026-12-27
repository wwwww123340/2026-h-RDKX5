"""Read-only vision and control preview, no motor import or GPIO access."""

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
import csv
import time
from threading import Thread, Event, Condition
from contextlib import contextmanager
import cv2
import numpy as np
from control.controller import PD
from vision.vision import camera, detector, rail


@contextmanager
def latest_camera(on_capture=None,profile='auto'):
    stop=Event()
    cond=Condition()
    slot=[]
    def worker():
        try:
            with camera(profile) as read:
                seq=0
                while not stop.is_set():
                    frame=read()
                    stamp=time.monotonic()
                    seq+=1
                    if on_capture:
                        on_capture(seq,stamp)
                    with cond:
                        slot[:]=[(seq,stamp,frame) if on_capture else (stamp,frame)]
                        cond.notify()
        except Exception as exc:
            with cond:
                slot[:]=[exc]
                cond.notify()
    def get():
        with cond:
            if not cond.wait_for(lambda: bool(slot),timeout=3):
                raise RuntimeError('Camera timeout')
            item=slot.pop()
            if isinstance(item,Exception):
                raise item
            return item
    thread=Thread(target=worker,daemon=True)
    thread.start()
    try:
        yield get
    finally:
        stop.set()
        thread.join(2)
        if thread.is_alive():
            raise TimeoutError('Camera shutdown timeout')
        if slot and isinstance(slot[0],Exception):
            raise slot[0]


def annotate(img,r,ball):
    if r:
        for i,x in enumerate(r.marks):
            color=(0,205,255) if i==1 else (255,230,120)
            y=r.edge(x)
            cv2.line(img,(x,round(y)),(round(x+r.width*r.slope),round(y-r.width)),color,3)
            cv2.putText(img,('-50','0 mm','+50')[i],(x-26,round(y+32)),0,.75,color,2)
    msg='STOP - no valid ball' if r else 'STOP - rail missing'
    if ball:
        pos,x,y,score=ball
        cv2.circle(img,(round(x),round(y)),44,(255,180,45),3)
        msg=f'x = {pos:+.1f} mm'
        if score is not None:
            msg+=f'    confidence {score:.2f}'
    cv2.rectangle(img,(0,0),(640,54),(27,32,38),-1)
    cv2.putText(img,'PREVIEW   '+msg,(15,36),0,.8,(255,255,255),2,cv2.LINE_AA)
    return img


def run(args):
    model=detector()
    pd=PD()
    samples=[]
    first=None
    with open(args.out+'.csv','w',newline='') as log:
        writer=csv.writer(log)
        writer.writerow(['t_s','age_ms','rail','raw_boxes','valid_ball','x_mm','speed_mm_s','preview_deg'])
        def process(stamp,img):
            nonlocal first
            if first is None:
                first=stamp
            r=rail(img)
            boxes,scores=model.detect(img)
            valid=list(r.candidates(boxes,scores)) if r else []
            ball=valid[0] if len(valid)==1 else None
            pos=ball[0] if ball else None
            now=time.monotonic()
            demand=pd.update(pos,stamp,now)
            age=1000*(now-stamp)
            row=(stamp-first,age,int(r is not None),len(boxes),int(bool(ball)),pos,pd.speed,demand)
            writer.writerow(row)
            samples.append(row)
            return ball,r
        if args.image:
            img=cv2.imread(args.image)
            if img is None or img.shape[:2]!=(720,1280):
                raise ValueError('Expected a 1280x720 image')
            ball,r=process(time.monotonic(),img)
        else:
            with latest_camera() as read:
                for i in range(args.frames):
                    stamp,img=read()
                    ball,r=process(stamp,img)
    if not cv2.imwrite(args.out+'.jpg',annotate(img.copy(),r,ball)):
        raise IOError(args.out)
    a=np.array(samples,dtype=float)
    print('Frames, rail, raw boxes, accepted:',len(samples),*a[:,2:5].sum(0).astype(int))
    if len(samples)>1:
        print('fps %.2f, p95 read-to-result %.1f ms'%((len(samples)-1)/a[-1,0],np.percentile(a[:,1],95)))
    if np.any(a[:,4]):
        print('median position %+.2f mm'%np.nanmedian(a[:,5]))


if __name__=='__main__':
    ap=argparse.ArgumentParser()
    ap.add_argument('--frames',type=int,default=120)
    ap.add_argument('--image')
    ap.add_argument('--out',default='preview')
    args=ap.parse_args()
    if not 1<=args.frames<=10000:
        ap.error('frames must be in 1..10000')
    run(args)
