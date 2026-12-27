"""Single-class raw DFL head decoder for the exported steel-ball X5 model.

Uses the board image's hbm_runtime and official tensor dequantizer. Supports
NHWC/NCHW by actual tensor channels and spatial dimensions, never output order.
"""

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
import sys
from pathlib import Path
import cv2
import numpy as np
from scipy.special import expit, softmax

def letterbox(image,size=640):
    h,w=image.shape[:2];scale=min(size/h,size/w)
    nh,nw=round(h*scale),round(w*scale)
    top,left=(size-nh)//2,(size-nw)//2
    out=np.full((size,size,3),114,np.uint8)
    out[top:top+nh,left:left+nw]=cv2.resize(image,(nw,nh))
    return out,scale,left,top

def decode_heads(outputs,original_hw,confidence=.25,iou=.45):
    heads={}
    for name,array in outputs.items():
        arr=np.asarray(array)
        if arr.ndim!=4 or arr.shape[0]!=1: raise ValueError(f'Unexpected tensor {name}: {arr.shape}')
        if arr.shape[-1] in (1,64) and arr.shape[1]==arr.shape[2]:
            hw=arr.shape[1:3]; c=arr.shape[-1]; arr=arr[0]
        elif arr.shape[1] in (1,64) and arr.shape[2]==arr.shape[3]:
            hw=arr.shape[2:4];c=arr.shape[1];arr=arr[0].transpose(1,2,0)
        else: raise ValueError(f'Cannot bind raw DFL head {name}: {arr.shape}')
        heads.setdefault(hw,{})[c]=arr
    if len(heads)!=3 or any(set(v)!={1,64} for v in heads.values()):
        raise ValueError('Need three matching classification(1) and box(64) pairs')
    all_boxes=[];all_scores=[]
    for (h,w),pair in heads.items():
        logits=pair[1].reshape(-1)
        indices=np.flatnonzero(logits>np.log(confidence/(1-confidence)))
        if not len(indices): continue
        dist=pair[64].reshape(-1,4,16)[indices]
        ltrb=(softmax(dist,axis=-1)*np.arange(16,dtype=np.float32)).sum(axis=-1)
        stride=640/h
        x=(indices%w+.5)*stride;y=(indices//w+.5)*stride
        all_boxes.append(np.column_stack((x-ltrb[:,0]*stride,y-ltrb[:,1]*stride,x+ltrb[:,2]*stride,y+ltrb[:,3]*stride)))
        all_scores.append(expit(logits[indices]))
    if not all_boxes: return np.empty((0,4),np.float32),np.empty(0,np.float32)
    boxes=np.concatenate(all_boxes).astype(np.float32);scores=np.concatenate(all_scores).astype(np.float32)
    xywh=boxes.copy();xywh[:,2:]-=xywh[:,:2]
    keep=np.asarray(cv2.dnn.NMSBoxes(xywh.tolist(),scores.tolist(),confidence,iou)).reshape(-1).astype(int)
    boxes=boxes[keep];scores=scores[keep]
    oh,ow=original_hw;scale=min(640/oh,640/ow)
    nh,nw=round(oh*scale),round(ow*scale)
    boxes[:,[0,2]]=(boxes[:,[0,2]]-(640-nw)//2)/scale
    boxes[:,[1,3]]=(boxes[:,[1,3]]-(640-nh)//2)/scale
    boxes[:,[0,2]]=boxes[:,[0,2]].clip(0,ow)
    boxes[:,[1,3]]=boxes[:,[1,3]].clip(0,oh)
    return boxes,scores

class SteelBallDetector:
    def __init__(self,model_path,confidence=.25,iou=.45):
        import hbm_runtime
        sys.path.insert(0,'/app/pydev_demo')
        from utils.postprocess_utils import dequantize_outputs
        self.dequant=dequantize_outputs
        self.model=hbm_runtime.HB_HBMRuntime(str(model_path))
        self.name=self.model.model_names[0]
        self.input=self.model.input_names[self.name][0]
        self.quant=self.model.output_quants[self.name]
        self.confidence=confidence
        self.iou=iou
        self.model.set_scheduling_params(priority={self.name:0},bpu_cores={self.name:[0]})
    def pre_process(self,image):
        canvas,_,_,_=letterbox(image)
        yuv=cv2.cvtColor(canvas,cv2.COLOR_BGR2YUV_I420).reshape(-1)
        plane=640*640
        uv=np.empty(plane//2,np.uint8)
        uv[0::2]=yuv[plane:plane+plane//4];uv[1::2]=yuv[plane+plane//4:]
        nv12=np.concatenate((yuv[:plane],uv)).reshape(1,960,640,1)
        return {self.name:{self.input:nv12}}
    def forward(self,inputs):
        return self.model.run(inputs)[self.name]
    def post_process(self,output,width,height):
        boxes,scores=decode_heads(self.dequant(output,self.quant),(height,width),self.confidence,self.iou)
        return boxes,np.zeros(len(boxes),dtype=np.int32),scores
    def detect(self,image):
        output=self.forward(self.pre_process(image))
        boxes,_,scores=self.post_process(output,image.shape[1],image.shape[0])
        return boxes,scores

if __name__=='__main__':
    import argparse
    ap=argparse.ArgumentParser();ap.add_argument('--model',required=True);ap.add_argument('--image',required=True);ap.add_argument('--output',default='steel_ball_result.jpg');args=ap.parse_args()
    image=cv2.imread(args.image)
    if image is None: raise SystemExit('Cannot read input image')
    detector=SteelBallDetector(args.model)
    boxes,scores=detector.detect(image)
    for b,s in zip(boxes,scores):
        x1,y1,x2,y2=b.astype(int)
        cv2.rectangle(image,(x1,y1),(x2,y2),(0,255,0),2)
        cv2.putText(image,f'steel_ball {s:.2f}',(x1,max(15,y1-5)),cv2.FONT_HERSHEY_SIMPLEX,.5,(0,255,0),1)
    cv2.imwrite(args.output,image)
    print({'detections':len(boxes),'scores':scores.tolist(),'output':args.output})
