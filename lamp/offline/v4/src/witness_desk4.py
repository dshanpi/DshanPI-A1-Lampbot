"""Adopt a witnessed desk arrival on the same open, five-axis bus."""
from lamp_arm import guard
from owner4 import Held, serve_recorded
from scene4 import DESK, READ, diff
from witness_entry4 import IDS, REQUEST, STATE, monitor


def watch_desk(fd, claim, outcome, get, put, *, stopped, clock, snapshot, wrists):
    """Drop-in worker watch callback. Only a subsequent request can start a show."""
    trial={key:outcome.get(key) for key in ('phase','reason','moves','look_reached')}
    trial['seq']=claim['seq']
    def publish(name,value):
        put(name,dict(value,last_witness=trial) if name==STATE else value)

    current=dict(outcome)
    if outcome.get('phase')=='read':
        handed_over=False
        def ownership():
            guard(not stopped() and get(REQUEST)==claim,'控制请求已变化或已停止')
        def read(name):
            value=get(name)
            if name==REQUEST and not handed_over:
                guard(not stopped() and value==claim,'控制请求已变化或已停止')
            return value
        def save(name,value):
            nonlocal handed_over
            if name==STATE and value.get('active') and not handed_over:
                ownership()
                handed_over=True
            publish(name,value)
        try:
            guard(outcome.get('look_reached') is True and not outcome.get('reason'),'看人位到位未确认')
            ownership()
            arm=Held(fd)
            guard(list(arm.ids)==IDS and arm.torque[:5]==[1]*5 and arm.stock_verified
                  and arm.active_caps==[1000]*5 and arm.goal==READ and diff(arm.pos,DESK)<=22
                  and len(arm.feedback)==5 and all(len(ref)==6 and ref[0]==q and not ref[1]
                      and not any(ref[4:]) for ref,q in zip(arm.feedback,READ)),
                  '桌面照明位置或承重反馈未确认')
            ownership()
            serve_recorded(arm,get=read,save=save,clock=clock.monotonic,sleep=clock.sleep,abort=stopped)
            return
        except Exception as exc:
            current=dict(outcome,phase='fault_hold',mode='pause',reason='桌面照明控制交接中断：'+str(exc))
    elif outcome.get('phase')!='fault_hold':
        current=dict(outcome,phase='fault_hold',mode='pause',reason='示教动作结果未确认')
    monitor(fd,claim,current,get,publish,stopped=stopped,clock=clock,snapshot=snapshot,wrists=wrists)
