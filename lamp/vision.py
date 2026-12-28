"""Read-only SO101 target estimator. Does not send any servo commands."""
import os
from pathlib import Path
import cv2, time, numpy as np, argparse, json
from rknnlite.api import RKNNLite
ROOT=Path(__file__).resolve().parent
CAM=os.environ.get('LAMP_CAMERA', '/dev/v4l/by-id/usb-Avaota_Avaota_F2_OV13850-video-index0')

def target(outputs,ratio,w,h,ox,oy,mode):
    if len(outputs)!=4 or outputs[-1].shape!=(1,17,3,8400): raise RuntimeError('Unexpected pose model')
    scores=np.concatenate([x[0,64].ravel() for x in outputs[:3]])
    ids=[5,6] if mode=='shoulder' else [0]
    joints=outputs[-1][0,ids,:,:]
    valid=np.all(joints[:,2,:]>.5,axis=0) & (scores>0)
    if not valid.any(): return None
    i=int(np.argmax(np.where(valid,scores,-np.inf)))
    x,y=np.mean(joints[:,:2,i],axis=0)
    x,y=(float(x)-ox)/ratio/w,(float(y)-oy)/ratio/h
    if not (0<=x<=1 and 0<=y<=1):return None
    return np.array([x,y]),round(float(1/(1+np.exp(-scores[i]))),3)

def predict(r,frame,mode):
    h,w=frame.shape[:2]
    ratio=min(640/w,640/h)
    rw,rh=round(w*ratio),round(h*ratio)
    x,y=(640-rw)//2,(640-rh)//2
    a=np.full((640,640,3),114,dtype=np.uint8)
    a[y:y+rh,x:x+rw]=cv2.cvtColor(cv2.resize(frame,(rw,rh)),cv2.COLOR_BGR2RGB)
    outputs=r.inference(inputs=[a[None,...]])
    return target(outputs,ratio,w,h,x,y,mode)

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--frames',type=int,default=60)
    p.add_argument('--mode',choices=['shoulder','nose'],default='shoulder')
    p.add_argument('--sample',action='store_true')
    args=p.parse_args()
    cam=None
    r=RKNNLite()
    try:
        if r.load_rknn(str(ROOT/'yolov8_pose.rknn'))!=0 or r.init_runtime()!=0:raise RuntimeError('RKNN init failed')
        if args.sample:
            image=cv2.imread(str(ROOT/'bus.jpg'))
        else:
            cam=cv2.VideoCapture(str(Path(CAM).resolve()),cv2.CAP_V4L2)
            if not cam.isOpened():raise RuntimeError('OV13850 not open')
            for prop,v in [(6,cv2.VideoWriter_fourcc(*'MJPG')),(3,1280),(4,720),(5,30),(38,2)]:cam.set(prop,v)
        n=0
        ema=None
        t=time.monotonic()
        count=1 if args.sample else max(1,args.frames)
        for i in range(count):
            if cam is not None:
                ok,image=cam.read()
                if not ok:raise RuntimeError('camera frame failed')
            hit=predict(r,image,args.mode)
            if hit:
                pt,score=hit
                n+=1
                ema=pt if ema is None else ema*.85+pt*.15
            else:ema=None
            if i%15==0:
                print(json.dumps({'frame':i,'target':None if ema is None else ema.round(3).tolist()}),flush=True)
        print('pixels',image.shape,'frames',count,'hits',n,'fps',round(count/(time.monotonic()-t),1))
    finally:
        if cam is not None:cam.release()
        r.release()
if __name__=='__main__':main()
