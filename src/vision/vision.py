"""Track the three 50 mm marks and reject off-track YOLO candidates."""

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
from dataclasses import dataclass
from math import atan, degrees, hypot
from pathlib import Path
from contextlib import contextmanager
import subprocess
import cv2
import numpy as np

ROOT = Path(__file__).resolve().parent


def detector():
    from x5_detector import SteelBallDetector
    cv2.setNumThreads(3)
    return SteelBallDetector(ROOT / 'data' / 'model' / 'steel_ball_yolo11n_640_nv12.bin', .35)


PROFILES = {'auto': (None,1.,60),'short': (100,4.25,120),'medium': (125,3.3,100)}


@contextmanager
def camera(profile='auto'):
    exposure,scale,_=PROFILES[profile]
    cam = cv2.VideoCapture(0, cv2.CAP_V4L2)
    ctl = ['v4l2-ctl', '-d', '/dev/video0']
    flag = 'exposure_dynamic_framerate'
    old = None
    restore=None
    def get(key):
        return int(subprocess.check_output(ctl+['-C',key]).split(b':')[-1].split()[0])
    def set_value(key,value):
        subprocess.run(ctl+['-c',key+'='+str(value)], check=True)
    try:
        if not cam.isOpened():
            raise RuntimeError('USB camera not available')
        # Two V4L2 buffers allow capture while the previous MJPEG is decoded.
        for key, val in [(6, cv2.VideoWriter_fourcc(*'MJPG')), (3,1280), (4,720), (5,30), (38,2)]:
            cam.set(key,val)
        old=get(flag)
        set_value(flag,0)
        if exposure is not None:
            restore=[(key,get(key)) for key in ('gain','exposure_time_absolute','auto_exposure')]
            for key,val in [('auto_exposure',1),('gain',128),('exposure_time_absolute',exposure)]:
                set_value(key,val)
                if get(key)!=val:
                    raise RuntimeError(f'Camera rejected {key}={val}')

        def frame():
            ok, img = cam.read()
            if not ok or img.shape[:2] != (720,1280):
                raise RuntimeError('Camera frame missing or unexpected resolution')
            return img if scale==1 else cv2.convertScaleAbs(img,alpha=scale)

        for _ in range(12):
            frame()
        yield frame
    finally:
        errors=[]
        try:
            for key,val in (restore or [])+([(flag,old)] if old is not None else []):
                try:
                    set_value(key,val)
                except (OSError,subprocess.CalledProcessError):
                    errors.append(key)
        finally:
            cam.release()
        if errors:
            raise RuntimeError(f'Camera controls not restored: {errors}')


@dataclass
class Rail:
    slope: float
    intercept: float
    width: float
    marks: tuple

    @property
    def angle(self):
        return degrees(atan(self.slope))  # image angle, positive clockwise

    def edge(self,x):
        return self.slope*x+self.intercept

    def project(self,x,y):
        # Perpendicular projection onto the marked edge.
        u = x + self.slope*(y-self.edge(x))/(1+self.slope**2)
        a,b,c = self.marks
        return 50*(u-b)/((c-b) if u>b else (b-a))

    def candidates(self, boxes, scores):
        for box,score in zip(boxes,scores):
            x1,y1,x2,y2 = map(float,box)
            x,y = (x1+x2)/2,(y1+y2)/2
            size = self.width
            if (score >= .45 and .4*size < x2-x1 < .95*size and
                    .4*size < y2-y1 < .95*size and
                    .25*size < self.edge(x)-y < .85*size):
                yield (self.project(x,y),x,y,float(score))


def rail(img,saturation=60,*,clean=False):
    # Fit the edge at quarter size, but read the thin marks at full resolution.
    small = cv2.resize(img,(320,180))
    mask = cv2.inRange(cv2.cvtColor(small,cv2.COLOR_BGR2HSV),(45,saturation,40),(100,255,255))
    if clean:
        # Remove thin connections to the background, then bridge ball-sized
        # gaps along the rail only. Read all three marks from the original.
        mask = cv2.morphologyEx(mask,cv2.MORPH_OPEN,np.ones((3,5),np.uint8))
        mask = cv2.morphologyEx(mask,cv2.MORPH_CLOSE,np.ones((1,25),np.uint8))
    contours = cv2.findContours(mask,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)[0]
    if not contours:
        return None
    main = max(contours,key=cv2.contourArea)
    if cv2.contourArea(main)<95000/16:
        return None
    strip = cv2.drawContours(np.zeros_like(mask),[main],-1,255,-1)
    bottom = 719-4*strip[::-1].argmax(0)
    width = bottom-4*strip.argmax(0)
    x = np.arange(320)*4+1.5
    good = (width>90)&(width<145)
    for _ in range(2):
        if good.sum()<275:
            return None
        if clean:
            u,v = x[good],bottom[good]
            du = u-u.mean()
            k = du.dot(v)/du.dot(du)
            b = v.mean()-k*u.mean()
        else:
            k,b = np.polyfit(x[good],bottom[good],1)
        good &= abs(bottom-k*x-b)<9
    if good.sum()<275 or abs(k)>.4:
        return None
    x = np.arange(1280)
    y = np.rint(k*x+b).astype(int)
    if y.min()<24 or y.max()>710:
        return None
    intensity = img[y[None,:]+np.arange(-7,4)[:,None],x,1].mean(0)
    contrast = (np.convolve(intensity,np.ones(41)/41,'same')
                -np.convolve(intensity,np.ones(4)/4,'same'))
    marks = []
    for _ in range(3):
        j = int(contrast.argmax())
        if contrast[j]<32 or j<24 or j>1274:
            return None
        if clean:
            # A broad occlusion can have a high-contrast edge. A narrow
            # marker must have a brighter rim; the rightmost mark may sit
            # against the frame edge with only its left rim visible.
            rims = [intensity[j-14:j-8].mean()]
            if j+14 <= 1280:
                rims.append(intensity[j+8:j+14].mean())
            if min(rims)-intensity[j-2:j+2].mean()<12:
                return None
        marks.append(j)
        contrast[j-20:j+21] = 0
    marks.sort()
    dx = np.diff(marks)*hypot(1,k)
    if min(dx)<310 or max(dx)>435 or abs(dx[0]-dx[1])>32:
        return None
    return Rail(k,b,float(np.median(width[good])),tuple(marks))
