"""Run the taught lamp scene on the current serial owner and the existing camera service."""
import threading
import time

from lamp_arm import guard,load,store
from light_program import select
from powerwatch4 import sample
from start4 import dispatch
from trajectory4 import DESK,LOOK,READ,diff


class HeadView:
    """Measure motion of the whole lamp head without delaying servo updates."""
    def __init__(self):
        self.phase='working_camera'
        self.stop=threading.Event()
        self.rows=[]
        self.worker=threading.Thread(target=self.observe,daemon=True)

    def observe(self):
        try:
            from optic_witness4 import _capture,compare
            first=previous=None
            while not self.stop.is_set() and self.phase.startswith('working_'):
                frame=_capture(self.phase)
                if first is None:first=frame
                else:
                    fit=compare(first,frame)
                    if not fit['ok'] and previous is not first:
                        fit['from_previous']=compare(previous,frame)
                    self.rows.append(dict(fit,phase=self.phase))
                previous=frame
                if self.stop.wait(.17):break
        except Exception as exc:
            self.rows.append(dict(ok=False,reason=str(exc)))


def run_from_desk(fd,initial,publish,check):
    from scene4 import Show
    from witness4 import WitnessArm,WitnessSession

    check()
    guard(initial['raw_goals']==initial['goals']==READ and diff(initial['ticks'],DESK)<=22,
          '日常演示需要示教桌面照明实位')
    arm=WitnessArm(fd,initial,check)
    arm.retain_sensor_scan=True
    claim=dict(seq=initial['seq'],session='desk-show')
    session=WitnessSession(arm,claim,lambda ctrl,t:Show(ctrl,t,'greet',initial.get('seconds',60),False))
    def current():
        check()
        return claim
    def target():
        if session.c.phase not in ('look','scan','notice'):return {}
        frame=load('target.json')
        guard(0<=time.monotonic()-frame.get('stamp',-1)<.45,'找人时缺少新的相机画面')
        return frame
    while not session.finished:
        t=time.monotonic()
        session.tick(current,target)
        row=session.report(time.monotonic())
        publish(row,row['phase'])
        if not session.finished:time.sleep(max(.001,t+.020-time.monotonic()))
    check()
    final=sample(fd)
    guard(session.c.phase=='read' and row.get('show_outcome') in ('followed','no_person','lost_person') and
          final['raw_goals']==final['goals']==READ and diff(final['ticks'],DESK)<=22 and
          final['torque_on']==[1]*5 and all(r[0]==g and not r[1] and not any(r[4:])
          for r,g in zip(final['feedback'],READ)),'桌面照明位实测未确认')
    return final,dict(completed=True,show_outcome=row['show_outcome'],track_samples=row.get('track_samples',0))


def run(fd, initial_frame, publish, check):
    from working_rise4 import run as perform
    seq=initial_frame['seq']
    check()
    with dispatch():
        check()
        prior=load('options.json')
        options=dict(prior,mode='auto',intent='show4',track=False,
                     show4_style='greet',show4_token=seq,preflight=time.time())
        store('options.json',options)
    view=HeadView()
    at_look=False
    done=False
    try:
        def report(frame,phase,reason=''):
            nonlocal at_look
            if phase in ('waking','look_hold') and not at_look:
                guard(len(frame.get('ticks',[]))==5 and diff(frame['ticks'],LOOK)<=22,
                      '缺少示教看人位实际到位读数')
                at_look=True
            if phase in ('look','scan','notice','gesture','waking'):
                guard(at_look,'灯效或跟随早于看人位实测')
            view.phase=phase
            row=dict(frame)
            if not at_look:row.update(light='full',mode='smart')
            publish(row,phase,reason)

        start=time.monotonic()
        while True:
            check()
            frame=sample(fd)
            guard(frame['raw_goals']==initial_frame['raw_goals'] and
                  frame['torque_on']==frame['locked']==[1]*5 and
                  diff(frame['ticks'],initial_frame['ticks'])<=3,'相机启动期间承重姿势改变')
            report(frame,'working_camera')
            state,target=load('state.json'),load('target.json')
            if (state.get('camera_open') and not state.get('camera_fault') and
                state.get('at',0)>=options['preflight'] and
                start<=target.get('stamp',0)<=time.monotonic() and
                time.monotonic()-target['stamp']<.45):break
            guard(time.monotonic()-start<20,'灯头相机未传回新的画面')
            time.sleep(.10)
        view.worker.start()
        check()
        frame=dict(frame,seq=seq,seconds=initial_frame.get('seconds',60))
        if initial_frame.get('from_desk') is True:
            final,receipt=run_from_desk(fd,frame,report,check)
        else:
            final,receipt=perform(fd,dict(frame,pickup_assist=initial_frame.get('pickup_assist') is True,
                               pickup_current_review=initial_frame.get('pickup_current_review') is True,
                               taught_support=initial_frame.get('taught_support') is True,
                               side_observed=initial_frame.get('side_observed') is True,
                               alignment_only=initial_frame.get('alignment_only') is True,
                               elbow_start_assist=initial_frame.get('elbow_start_assist') is True,
                               coupled_lift=initial_frame.get('coupled_lift') is True),report,check)
        done=(at_look and final['raw_goals']==final['goals']==READ and
              diff(final['ticks'],DESK)<=22 and final['torque_on']==[1]*5 and
              receipt.get('show_outcome') in ('followed','lost_person','no_person'))
        return final,dict(receipt,look_reached=at_look,desk_reached=done,
                          head_view=view.rows)
    finally:
        view.stop.set()
        if view.worker.is_alive():view.worker.join(timeout=4.5)
        with dispatch():
            if load('options.json')==options:
                store('options.json',select(prior,'normal',time.time()) if done else prior)
