"""Compare against YOLO on identical images. No control or actuation."""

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
import csv
import json
import sys
import time
import cv2
import numpy as np
from observe import annotate
from vision.vision import detector
from silver import silver
from vision_stream import Trace,results


def run(prefix,seconds):
    model=detector()
    trace=Trace()
    rows=[]
    shots=[]
    def compare(item):
        trace.result(item)
        match=silver(item.frame,item.track)
        val=match[0] if match else None
        rows.append((item.seq,item.stamp,item.status,item.x,val,
                     1000*(time.monotonic()-item.stamp)))
        if match and item.ball is None and len(shots)<10 and (
                not shots or item.seq-shots[-1][0].seq>=6):
            shots.append((item,match))

    try:
        with results(model,trace.capture,compare) as get:
            get(5)
            start=last=time.monotonic()
            print('READY',flush=True)
            while time.monotonic()-start<seconds:
                get(.5)
                if time.monotonic()-last>1:
                    last=time.monotonic()
                    print(rows[-1][:5],flush=True)
    finally:
        summary=trace.save(prefix)
        with open(prefix+'.json','w') as summary_file:
            json.dump(summary,summary_file,indent=2)
        print(summary)
        with open(prefix+'.compare.csv','w',newline='') as f:
            w=csv.writer(f)
            w.writerow(('seq','stamp','status','yolo_mm','cv_mm','age_ms'))
            w.writerows(rows)
        for item,(x,cx,cy) in shots:
            img=annotate(item.frame.copy(),item.track,None)
            cv2.rectangle(img,(0,0),(900,55),(25,32,38),-1)
            cv2.putText(img,f'#{item.seq}  YOLO: {item.status}    CV: {x:+.1f} mm',
                        (15,36),0,.83,(225,250,255),2,cv2.LINE_AA)
            cv2.circle(img,(round(cx),round(cy)),45,(40,200,255),3)
            cv2.imwrite(f'{prefix}.cv_{item.seq}.jpg',img)
        both=[abs(v-u) for _,_,_,u,v,_ in rows if u is not None and v is not None]
        print('Both',len(both),'P50/P95 abs difference',np.percentile(both,[50,95]) if both else None)
        print('CV only',sum(u is None and v is not None for _,_,_,u,v,_ in rows))


if __name__=='__main__':
    run(sys.argv[1],min(120,max(1,int(sys.argv[2]))))
