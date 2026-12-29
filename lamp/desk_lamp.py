#!/usr/bin/env python3
"""Local smart lamp. Process camera frames on RK3576. No image storage."""
import sys,time,os,json,signal,fcntl,math,threading
from pathlib import Path
import cv2,numpy as np
from vision import CAM,RKNNLite,ROOT

cv2.setNumThreads(2)
import socket
import moods
from startup_light import StartupLight
from light_program import program,Fade,rgb
from optic_witness4 import CameraTap
class Preview:
    def __init__(self):
        self.path=str(ROOT/'.preview.sock')
        Path(self.path).unlink(missing_ok=True)
        self.sock=socket.socket(socket.AF_UNIX,socket.SOCK_STREAM)
        self.sock.bind(self.path)
        os.chmod(self.path,0o600)
        self.sock.listen(2)
        self.sock.setblocking(False)
    def send(self,frame,pt):
        try:conn,_=self.sock.accept()
        except BlockingIOError:return
        with conn:
            if frame is None:return
            img=cv2.resize(frame,(576,324))
            cv2.drawMarker(img,(288,162),(230,230,230),cv2.MARKER_CROSS,18,1)
            if pt is not None:cv2.circle(img,(int(pt[0]*576),int(pt[1]*324)),11,(68,222,120),3)
            conn.settimeout(.025)
            try:conn.sendall(cv2.imencode('.jpg',img,[cv2.IMWRITE_JPEG_QUALITY,76])[1].tobytes())
            except OSError:pass
    def close(self):
        self.sock.close()
        Path(self.path).unlink(missing_ok=True)
STATE=ROOT/'state.json'
CFG=ROOT/'options.json'
DEFAULT={'mode':'auto','brightness':15,'color':'warm','dim_after':30,'off_after':60,'track':False,'yaw':[.40,.9165]}
COLORS={'warm':(255,171,90),'white':(255,240,212),'night':(255,105,26),'cool':(205,227,255)}
def save(p,obj):
    t=p.with_suffix('.'+str(os.getpid())+'.tmp')
    t.write_text(json.dumps(obj,ensure_ascii=False,indent=2)+'\n')
    t.replace(p)
def config_snapshot():
    with CFG.open(encoding='utf-8') as stream:
        c={**DEFAULT,**json.load(stream)}
        stat=os.fstat(stream.fileno())
    if c['mode'] not in ['auto','on','off'] or c['color'] not in COLORS or not 1<=c['brightness']<=35:raise ValueError('invalid settings')
    if not 0<c['dim_after']<c['off_after']<=3600:raise ValueError('timeout')
    return c,(stat.st_ino,stat.st_mtime_ns)

def config():
    return config_snapshot()[0]
def light(fd,c,l):
    r,g,b=COLORS[c]
    buf=bytes(round(x*l/100) for x in [g,r,b])*35
    if os.write(fd,buf)!=len(buf):raise IOError('short LED write')
def wake_level(t,level):
    # Two soft blinks with a longer second rise, then a gentle guiding glow.
    knots=((0,0),(.85,.56),(1.52,.09),(2.83,1),(3.67,.14),(4.2,.22))
    for (a,x),(b,y) in zip(knots,knots[1:]):
        if t<=b:
            u=max(0.,min(1.,(t-a)/(b-a)))
            return min(level,round(level*(x+(y-x)*u*u*(3-2*u))))
    return min(3,level)
def daily_level(act,t,level):
    # The lamp is close to eye level during the greeting.
    key=act['light']
    base=min(5,level)
    if key=='wake':return wake_level(t-act['wake_at'],min(10,level))
    if key=='curious':
        return min(level,base+round((1+math.cos((t-act['wake_at'])*2.5))*.7))
    if key=='greet':
        dt=t-act['greet_at']
        wink=math.exp(-((dt-1.68)/.26)**2)
        glow=math.exp(-((dt-3.3)/.80)**2)
        return max(1,min(level,round(base*(1-.72*wink+.70*glow))))
    if key=='settle':
        target=act['start'][3] if act['profile']=='compact' else 3110
        raised=2340 if act['profile']=='compact' else 2484
        if act.get('taught_cycle'):
            target,raised=(2601,2340) if act.get('short_reach') else (3171,2668)
        ratio=max(0,min(1,(act['ticks'][3]-raised)/max(1,target-raised)))
        return round(base+(level-base)*ratio*ratio*(3-2*ratio))
    return level
class StationaryHello:
    # Independent of the serial controller. No saved command replay at startup.
    def __init__(self,boot):
        self.start=boot.get('hello_at')
        self.phase=''
        self.found=False
    def camera(self,c,t):
        stamp=c.get('hello_at')
        if c.get('intent')!='hello' or c['mode']!='on':
            self.phase=''
            return False
        if stamp is not None and stamp!=self.start:
            self.start=stamp
            self.phase='wake' if 0<=t-stamp<1.5 else ''
            self.found=False
        if not self.phase:return False
        dt=t-self.start
        return 3.3<=dt<10 and self.phase in ('wake','seek')
    def tick(self,c,t,seen):
        level=c['brightness']
        dt=t-self.start
        if dt<4.2:return 'warm',wake_level(dt,min(level,10))
        if self.phase=='wake':self.phase='seek'
        if self.phase=='seek' and (seen or dt>=10):
            self.found=bool(seen)
            self.phase='wink' if self.found else 'rise'
            self.changed=t
        base=min(level,5)
        if self.phase=='seek':return 'warm',min(level,round(base*(.85-.15*math.cos((dt-4.2)*3))))
        if self.phase=='wink':
            u=t-self.changed
            if u<1.5:return 'warm',max(1,min(level,round(base*(1-.75*math.exp(-((u-.4)/.22)**2)+.65*math.exp(-((u-.98)/.25)**2)))))
            self.changed=t
            self.phase='rise'
        x=min(1.,(t-self.changed)/1.6)
        if x>=1:self.phase=''
        return c['color'],round(base+(level-base)*x*x*(3-2*x))

class People:
    def __init__(self):
        self.r=RKNNLite()
        if self.r.load_rknn(str(ROOT/'yolov8_pose.rknn')) or self.r.init_runtime(core_mask=RKNNLite.NPU_CORE_0_1):raise RuntimeError('NPU init')
        self.rot=3
        self.misses=0
        self.nonpreferred=0
    def _infer(self,im,k):
        f=np.rot90(im,k)
        h,w=f.shape[:2]
        ratio=640/max(w,h)
        ww,hh=round(w*ratio),round(h*ratio)
        x,y=(640-ww)//2,(640-hh)//2
        a=np.full((640,640,3),114,dtype=np.uint8)
        a[y:y+hh,x:x+ww]=cv2.cvtColor(cv2.resize(f,(ww,hh)),cv2.COLOR_BGR2RGB)
        out=self.r.inference(inputs=[a[None,...]])
        scores=np.concatenate([v[0,64].ravel() for v in out[:3]])
        # Rank only candidates with a usable pose. A partial foreground
        # detection must not hide a valid pair of shoulders further back.
        J=out[-1][0]
        valid=(np.minimum(J[5,2],J[6,2])>.48) | (J[0,2]>.60)
        i=int(np.argmax(np.where(valid,scores,-np.inf))) if valid.any() else int(scores.argmax())
        conf=1/(1+math.exp(-float(scores[i])))
        joints=out[-1][0,:,:,i]
        self.raised=moods.raised(joints,conf)
        self.lowered=moods.hands_down(joints,conf)
        pts=[5,6] if min(joints[[5,6],2])>.48 else ([0] if joints[0,2]>.60 else [])
        self.nose=None
        self.nose_score=float(joints[0,2])
        if self.nose_score>.65 and conf>=.7:
            u,v=(float(joints[0,0])-x)/ww,(float(joints[0,1])-y)/hh
            if .02<u<.98 and .02<v<.98:self.nose=[(u,v),(1-v,u),(1-u,1-v),(v,1-u)][k]
        xy=None
        if pts and conf>.52:
            tx,ty=joints[pts,:2].mean(axis=0)
            u,v=(float(tx)-x)/ww,(float(ty)-y)/hh
            if 0.01<u<.99 and .01<v<.99:
                xy=np.array([(u,v),(1-v,u),(1-u,1-v),(v,1-u)][k])
        return xy,conf,k,'shoulders' if len(pts)==2 else 'nose',self.nose,self.nose_score
    def predict(self,im,attention=False):
        # When the head is raised, the upper body lies near the portrait image's top edge.
        best=self._infer(im,3 if attention else self.rot)
        first_hand=self.raised,self.lowered
        self.focused=False
        if attention and (best[0] is None or best[1]<.76):
            w=im.shape[1]
            span=round(w*.68)
            pt,c,r,kind,nose,score=self._infer(im[:,:span],3)
            if pt is not None and (best[0] is None or c>best[1]):
                pt[0]*=span/w
                if nose is not None:nose=(nose[0]*span/w,nose[1])
                best=pt,c,r,kind,nose,score
                self.focused=True
            else:self.raised,self.lowered=first_hand
        xy,conf,k,kind,self.nose,self.nose_score=best
        self.misses=0 if xy is not None else self.misses+1
        self.nonpreferred=self.nonpreferred+1 if k!=3 else 0
        if self.nonpreferred>=24:
            self.rot=3
            self.misses=0
        elif self.misses>=6:
            self.rot=(self.rot+1)%4
            self.misses=0
        return xy,conf,k,kind
class Presence:
    def __init__(self):
        self.seen=None
        self.n=0
        self.pt=None
        self.kind=''
        self.last_good=None
        self.one_gap=False
    def update(self,pt,kind,t,tracking=False):
        # Preserve the filter across ONE missed detection. A miss is always
        # published as invalid. Only a new nearby measurement can resume it.
        if tracking and pt is None and self.n>=3 and not self.one_gap and self.last_good is not None and 0<=t-self.last_good<.28:
            self.one_gap=True
            return
        if self.one_gap:
            if not (tracking and pt is not None and kind==self.kind and 0<=t-self.last_good<.36
                    and np.linalg.norm(pt-self.pt)<.105):
                self.pt=None
                self.n=0
            self.one_gap=False
        if pt is not None:self.last_good=t
        if pt is None:
            self.n=0
            self.pt=None
        else:
            if self.kind!=kind or self.pt is None or np.linalg.norm(pt-self.pt)>.22:
                self.pt=pt
                self.n=1
            else:
                self.n+=1
                self.pt=.7*self.pt+.3*pt
            self.kind=kind
            if self.n>=3:self.seen=t
    def level(self,c,t):
        if c['mode']=='off':return 0
        if c['mode']=='on':return c['brightness']
        delay=t-self.seen if self.seen is not None else 1e6
        if delay>=c['off_after']:return 0
        if delay>=c['dim_after']:return min(3,c['brightness'])
        return c['brightness']
def head_status():
    try:
        h=json.loads((ROOT/'head-state.json').read_text())
        if h['holding'] and abs(time.time()-h['at'])<1.2:return h
    except (ValueError,OSError,KeyError):pass
    return {}
def scene_status():
    try:
        s=json.loads((ROOT/'scene-state.json').read_text())
        if s['active'] and abs(time.time()-s['at'])<1.2:return s
    except (ValueError,OSError,KeyError):pass
    return {}
def camera():
    cam=cv2.VideoCapture(str(Path(CAM).resolve()),cv2.CAP_V4L2)
    if not cam.isOpened():raise RuntimeError('OV13850 offline')
    for prop,v in [(6,cv2.VideoWriter_fourcc(*'MJPG')),(3,1280),(4,720),(5,30),(38,2)]:cam.set(prop,v)
    return cam
class Latest:
    def __init__(self):
        self.end=False
        self.frame=None
        self.error=''
        self.worker=threading.Thread(target=self.loop,daemon=True)
        self.worker.start()
    def loop(self):
        cap=None
        try:
            cap=camera()
            while not self.end:
                ok,f=cap.read()
                if not ok:raise IOError('no camera frames')
                self.frame=(time.monotonic(),f)
        except Exception as e:self.error=str(e)
        finally:
            if cap is not None:cap.release()
    def close(self):
        self.end=True
        self.worker.join(timeout=2)
def show_owner(c,act):
    if act.get('controller')=='V4':return True
    return (act.get('controller')=='cold-start4' and act.get('show_after_rise') is True
            and act.get('style')=='greet' and c.get('show4_style')=='greet'
            and act.get('seq') is not None and act['seq']==c.get('show4_token'))

def light_policy(c,act,now):
    """Return camera requirement and optional constant brightness override."""
    if c['mode']!='auto':return False,None
    phase=act.get('phase')
    if c.get('intent')=='show4':
        if c.get('show4_style')=='lift-return':
            return False,c['brightness']
        if not show_owner(c,act) or phase in ('fault_hold','pause') or not act.get('active'):
            return False,c['brightness']
        if phase=='read':
            return bool(act.get('ready4') and c.get('show4_token')!=act.get('seq')
                        and 0<=now-c.get('preflight',0)<6),c['brightness']
        if c.get('show4_token')!=act.get('seq'):return False,c['brightness']
        # The cold owner takes geometry measurements before the wake effect.
        # Presence-based dimming here would extinguish the lamp precisely
        # when the camera needs a steady, illuminated background.
        if act.get('controller')=='cold-start4' and act.get('light')=='sensor':
            return True,c['brightness']
        return True,min(c['brightness'],3) if phase=='recheck' else None
    timed=program(c,now)
    if timed is not None:return timed[0] in moods.CAM,timed[2]
    if phase in ('fault_hold','recheck'):return False,0 if c.get('intent') in ('home','standby') else c['brightness']
    if 0<=now-c.get('preflight',0)<6:
        return True,None
    if phase in ('read','pan_bench') and act.get('mode') in ('smart','read'):
        return False,c['brightness']
    if c.get('intent')=='auto' and phase in (None,'pause','dark','home','standby'):
        return True,None
    if phase in ('home','standby','dark','to_home','to_standby'):
        return False,0
    if phase in (None,'pause'):
        return False,0 if c.get('intent') in ('home','standby') else c['brightness']
    return True,None

def watchdog():
    path=os.getenv('NOTIFY_SOCKET')
    if path:
        if path.startswith('@'):path='\0'+path[1:]
        with socket.socket(socket.AF_UNIX,socket.SOCK_DGRAM) as sock:
            sock.sendto(b'WATCHDOG=1',path)

def main():
    stop=threading.Event()
    for sig in (signal.SIGTERM,signal.SIGINT):signal.signal(sig,lambda *_:stop.set())
    fd=os.open('/dev/ws2812-leds',os.O_WRONLY)
    fcntl.flock(fd,fcntl.LOCK_EX|fcntl.LOCK_NB)
    preview=Preview()
    camera_tap=CameraTap()

    model=cap=None
    p=Presence()
    prior=None
    t0=last_report=0
    n=hits=0
    last_frame=0
    err=''
    start=time.monotonic()
    next_try=0
    tap_retry=0
    boot,boot_revision=config_snapshot()
    hello=StationaryHello(boot)
    fade=Fade()
    current_pixels=None
    reaction=moods.Greeting()
    pattern_writes=0
    boot_mood=boot.get('mood_start')
    previous_mood=None
    startup_scene=os.environ.get('LAMP_STARTUP_SCENE','')
    welcome=StartupLight(startup_scene,ROOT,Path('/proc/sys/kernel/random/boot_id').read_text().strip(),
                         boot,boot_revision,start,time.time())
    if welcome.arm:
        light(fd,boot['color'],0)
    opening=not startup_scene and (boot['mode']=='on' or (
        boot['mode']=='auto' and not scene_status() and boot.get('intent') in ('smart','read')))
    try:
        while not stop.is_set():
            c,revision=config_snapshot()
            # Never replay a timed interaction or reopen its camera on service restart.
            if c.get('intent') in moods.DUR and c.get('mood_start')==boot_mood:
                c=dict(c,intent='normal')
            t=time.monotonic()
            frame_start=t
            xy=None
            focus=False
            conf=0
            kind=''
            rot=0
            act=scene_status()
            c=welcome.apply(c,revision,act,time.monotonic(),time.time())
            # Use monotonic elapsed time for the ephemeral scene's wall-clock API.
            wall=welcome.wall+(t-welcome.start) if welcome.scene else time.time()
            need_camera,_=light_policy(c,act,wall)
            if welcome.arm and not welcome.arm.done.is_set():
                need_camera=welcome.arm.camera
            if welcome.scene=='meet' and t-welcome.start<4.:
                need_camera=False
            need_camera=hello.camera(c,t) or need_camera
            sample_background=camera_tap.demand(t)
            if not need_camera:
                err=''
                next_try=0
                last_frame=0
            if need_camera and t>=next_try:
                try:
                    if model is None:model=People()
                    if cap is None:
                        cap=Latest()
                        t0=time.monotonic()
                    if cap.error:raise IOError(cap.error)
                    frame=cap.frame
                    if frame is None:
                        if time.monotonic()-t0>3:raise IOError('camera timeout')
                    else:
                        stamp,f=frame
                        if t-stamp>.65:raise IOError('stale frame')
                        if last_frame==stamp:
                            stop.wait(.008)
                            continue
                        last_frame=stamp
                        act=scene_status()
                        focus=act.get('phase') in ('waiting_person','look','scan','to_follow','follow','to_peek_left','peek_left','to_peek_right','peek_right','to_peek_back','peek_back','notice') and (act.get('profile')=='compact' or act.get('taught_cycle',False))
                        xy,conf,rot,kind=model.predict(f,focus)
                        if time.monotonic()-stamp>.45:xy=None
                        n+=1
                        hits+=int(xy is not None)
                        err=''
                except Exception as e:

                    if cap:cap.close()
                    cap=None
                    err=str(e)
                    print('Camera/AI:',err,flush=True)
                    next_try=time.monotonic()+4
            elif sample_background and not need_camera:
                if cap is not None and cap.error:
                    cap.close()
                    cap=None
                    tap_retry=t+1.
                if cap is None and t>=tap_retry:
                    cap=Latest()
                    t0=t
            elif cap:
                cap.close()
                cap=None
            t=time.monotonic()
            if sample_background and cap:camera_tap.send(cap.frame)
            preview.send(cap.frame[1] if need_camera and cap and cap.frame else None,xy)
            p.update(xy,kind,t,tracking=bool(focus and cap and not err))
            level=p.level(c,t)
            if c['mode']=='auto' and p.seen is None and t-start<12:level=5
            if err and c['mode']=='auto':level=5
            act=scene_status()
            tint=c['color']
            if c['mode']=='auto' and act:
                if act.get('mode')=='smart' and act['light'] in ('wake','curious','greet','settle'):
                    if act['light']!='settle':tint='warm'
                    level=daily_level(act,t,c['brightness'])
                elif act['light']=='dark':level=0
                elif act['light']=='wake':
                    tint='warm'
                    level=wake_level(t-act['wake_at'],c['brightness'])
                elif act['light']=='attention':level=max(min(3,c['brightness']),level)
                elif act['light']=='full':level=c['brightness']
                elif act['light']=='dim':level=min(3,c['brightness'])
            _,fixed=light_policy(c,act,wall)
            if fixed is not None:level=fixed
            if opening and (t-start>=5.2 or c!=boot or need_camera):opening=False
            if opening and level:
                dt=t-start
                low=min(3,level)
                if dt<4.2:level=wake_level(dt,min(level,10))
                else:level=round(low+(level-low)*(dt-4.2))
            if hello.phase:tint,level=hello.tick(c,t,p.n>=3 and bool(cap) and not err and 0<=t-last_frame<=.45)
            if act and act['light'] in ('full','curious','settle') and prior and level>prior[1]:
                level=min(level,prior[1]+2)
            timed=program(c,wall)
            if timed is not None:_,tint,level,_=timed
            if welcome.arm and welcome.arm.dark:level=0
            smooth=bool(timed or (c['mode']=='on' and not hello.phase and not opening))
            pixels=fade.update(rgb(tint,level,COLORS),t,smooth)
            wall=welcome.wall+(t-welcome.start) if welcome.scene else time.time()
            key=moods.mode(c,wall)
            present=bool(cap and not err and xy is not None and p.n>=3 and 0<=t-last_frame<.45)
            if key=='meet':
                # Never re-arm a wave on missing wrists or a lost camera frame.
                present=bool(present and conf>=.70)
                hand=True if present and model.raised else False if present and model.lowered else None
                horizontal=moods.horizontal(p.pt,rot) if present else None
                reaction.update(c,wall,t,present,hand,horizontal)
            else:
                reaction.update(c,wall,t,present,bool(present and getattr(model,'raised',False)))
            if previous_mood!=reaction.start:
                previous_mood=reaction.start
                pattern_writes=0
            if (show_owner(c,act) and act.get('active') and act.get('seq')==c.get('show4_token')
                    and act.get('phase')=='gesture' and act.get('gesture_at') is not None
                    and c.get('intent')=='show4' and c.get('mode')=='auto'):
                pattern={'greet':'cheer','tilt':'curious','listen':'curious','shy':'nap','agree':'stretch','disagree':'curious','delight':'cheer','farewell':'cheer'}
                buf=moods.render(pixels,pattern.get(act.get('style'),'cheer'),max(0.,t-act['gesture_at']),1e3)
            else:buf=moods.render(pixels,key,wall-c.get('mood_start',wall),t-reaction.event,reaction)
            buf=welcome.first_light(buf,t)
            if buf!=current_pixels:
                if os.write(fd,buf)!=len(buf):raise IOError('short LED write')
                current_pixels=buf
                pattern_writes+=1
            if prior!=(tint,level):
                prior=tint,level
                print('Light',prior,flush=True)
            h=act or head_status()
            save(ROOT/'target.json',dict(frame=n,stamp=last_frame,point=None if p.pt is None else p.pt.tolist(),
                   focused=bool(xy is not None and model.focused),nose=model.nose if xy is not None else None,nose_score=model.nose_score if xy is not None else 0,
                   count=p.n,confidence=round(conf,3),rotation=rot*90,kind=kind,valid=bool(cap and not err and xy is not None)))

            if t-last_report>.4:
                last_report=t
                watchdog()
                save(STATE,dict(at=time.time(),startup_scene=welcome.scene,opening=opening,hello=hello.phase,welcomed=hello.found and c.get('intent')=='hello',intent=c.get('intent',c['mode']),mode=c['mode'],brightness=level,color=tint,frames=n,hits=hits,
                   detected=xy is not None and p.n>=3,confidence=round(conf,3),rotation=rot*90,target=kind if xy is not None else None,
                   seen_seconds_ago=None if p.seen is None else round(t-p.seen,1),
                   program=timed[0] if timed else '',remaining=timed[3] if timed else 0,
                   scene=act.get('phase','idle'),camera_open=bool(cap),following=h.get('following',h.get('moving_pan',False)),tracking_enabled=h.get('tracking',False),moves=h.get('moves',0),
                   mood=key,reactions=reaction.count,pixel_updates=pattern_writes,
                   meet_phase=reaction.phase,meet_greeted=reaction.greeted,
                   pixels_varied=buf!=buf[:3]*35,pose_hand=bool(present and getattr(model,'raised',False)),
                   motion_fault=h.get('reason','') if h.get('phase')=='fault_hold' else h.get('pan_fault',''),camera_fault=err,
                   **(welcome.arm.report(t) if welcome.arm else {})))
            # During attention, include inference in the frame budget.
            if cap and focus:
                stop.wait(max(.005,.045-(time.monotonic()-frame_start)))
            else:
                if key=='meet':
                    # Include inference time in the existing 25 Hz LED budget.
                    stop.wait(max(.005,.04-(time.monotonic()-frame_start)))
                else:
                    stop.wait(max(.005,(.04 if opening or hello.phase or key in ('stretch','curious','cheer','nap','breathe') or 0<=t-reaction.event<4 or t-fade.start<1.3 else .09 if cap else .18)-(time.monotonic()-t)))
    finally:
        try:light(fd,"warm",0)
        finally:
            os.close(fd)
            preview.close()
            camera_tap.close()
            if cap:cap.close()
            if model:model.r.release()
if __name__=='__main__':main()
