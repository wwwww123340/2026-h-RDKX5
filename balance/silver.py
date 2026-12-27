"""Independent OpenCV steel-ball candidate in the green rail."""
import cv2
import numpy as np


def silver(frame,r):
    if r is None:
        return None
    # Rectify only the inner part of the green channel. The steel ball has
    # a near-neutral dark rim and a brighter specular centre, even with blur.
    xx=np.arange(0,1280,2)
    mid=np.rint(r.edge(xx)-.56*r.width).astype(int)
    half=round(.35*r.width)
    yy=np.arange(-half,half,2)[:,None]
    if mid.min()<half or mid.max()+half>=720:
        return None
    patch=frame[mid+yy,xx].astype(np.int16)
    b,g,red=cv2.split(patch)
    m=((g-red<39)&(g-b<38)&(np.abs(red-b)<50)&(red-g<26))
    occupancy=m.mean(0)
    active=occupancy>.22
    # Close small holes caused by specular highlights.
    filled=cv2.morphologyEx(active.astype(np.uint8)[None,:],cv2.MORPH_CLOSE,
                            np.ones((1,4),np.uint8)).ravel().astype(bool)
    spans=np.flatnonzero(np.diff(np.r_[False,filled,False])).reshape(-1,2)
    candidates=[]
    for a,z in spans:
        if a<3 or z>len(xx)-3 or not .26*r.width<2*(z-a)<1.08*r.width:
            continue
        region=m[:,a:z]
        if occupancy[a:z].max()<.48 or region.mean()<.33:
            continue
        intensities=g[:,a:z][region]
        if not intensities.size or intensities.max()-intensities.min()<50:
            continue
        rows,cols=np.nonzero(region)
        x=float(xx[a+cols].mean())
        y=float((mid[a+cols]+rows*2-half).mean())
        if abs(y-r.edge(x)+.56*r.width)>.13*r.width:
            continue
        candidates.append((r.project(x,y),x,y))
    return candidates[0] if len(candidates)==1 else None
