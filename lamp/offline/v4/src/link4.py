"""Client-side V4 checks. No serial access. No automatic command replay."""
import time
from contextlib import nullcontext
STYLES=('greet','tilt','listen','shy','agree','disagree','delight','farewell','lift-return')

def needs_cold_owner(state,now):
    """Only a hint for the panel. The worker verifies unit, bus and raw power-on state."""
    return not state.get('active') or now-state.get('at',now)>=2

def check_five(state,now,read_bus):
    """Report held feedback without competing for the serial port."""
    if state.get('active') and 0<=now-state.get('at',0)<1.5:
        if not state.get('five_only') or state.get('ids')!=list(range(1,6)) or not state.get('feedback_valid'):
            raise RuntimeError('控制器尚未提供有效的五轴反馈')
        sample=state
    else:
        sample=read_bus()
    keys=('ticks','goals','torque_on','actual_caps','volts','temps','feedback')
    if any(len(sample.get(k) or [])!=5 for k in keys) or any(len(row or [])<5 for row in sample['feedback']):
        raise RuntimeError('五轴反馈不完整')
    alarms=[r[4] for r in sample['feedback']]
    return {**{k:sample[k] for k in keys[:-1]},'ids':list(range(1,6)),'alarm_flags':alarms,
            'controller':sample.get('controller','direct_read'),'phase':sample.get('phase','inspection'),
            'detail':sample.get('reason','')}
def elbow_status(h):
    """Distinguish the stop sample from the latest owner feedback."""
    if h.get('phase') != 'fault_hold':
        return None
    trigger = h.get('fault_trigger') or {}
    caught = trigger.get('axis') == 3 and trigger.get('reason') == 'elbow did not catch up'
    reason = h.get('reason')
    relief = h.get('relief_status')
    relieved = relief == 'verified' or reason == '已减小肘部偏差，保持承重'
    if not (caught or relieved or reason == 'elbow did not catch up'):
        return None
    if caught:
        detail = f"停止时目标 {trigger['target']}，实测 {trigger['position']}，驱动占空比 {trigger['load']/10:.1f}%。"
    else:
        detail = '缺少停止时的关节读数。'
    if relieved:
        title = '3 号肘部目标已回调'
    elif relief == 'interrupted':
        title = '3 号肘部回调中断'
    elif relief == 'review':
        title = '正在复核肘部回调'
    else:
        title = '3 号肘部未跟上'
    if caught and relief:
        detail = '肘部未跟上。' + detail
    if h.get('feedback_valid') and all(len(h.get(key) or []) >= 3 for key in ('goals','ticks','load')):
        detail += f"\n当前目标 {h['goals'][2]}，实测 {h['ticks'][2]}，驱动占空比 {h['load'][2]/10:.1f}%。"
    else:
        detail += '\n当前关节反馈未确认。'
    return title, detail

def reason(h,now):
    if not h.get('active') or not 0<=now-h.get('at',0)<.8:return '没有新鲜的关节反馈'
    if h.get('phase')=='fault_hold':
        elbow = elbow_status(h)
        return '\n'.join(elbow) if elbow else '关节处于保护保持，未发送运动指令'
    if h.get('controller')!='V4' or not h.get('five_only') or h.get('ids')!=[1,2,3,4,5]:
        return '五轴 V4 控制器未接管'
    if h.get('phase')!='read' or h.get('reason') or not h.get('ready4') or not h.get('session'):
        return '等待静止复测或动作结束'
    if h.get('torque_on')!=[1]*5 or h.get('actual_caps')!=[1000 if h.get('stock_verified') else 900]*5:return '扭矩状态已变化'
    try:
        if not all(len(h[k])==5 for k in ('temps','volts','ticks','goals','feedback')):return '反馈不完整'
        if not 0<min(h['temps'])<=max(h['temps'])<40:return '温度不满足运动条件'
        if not 5<=min(h['volts'])<=max(h['volts'])<=5.9:return '电压需复测'
        if not all(r[0]==v and r[4:]==[0,0] for r,v in zip(h['feedback'],h['goals'])):return '关节仍在运动或报警'
    except (KeyError,IndexError,TypeError,ValueError):return '反馈格式异常'
    return ''

def submit(get,put,style,seconds,fold,clock=time,dispatch=nullcontext,expected_request=None):
    if style not in STYLES or type(seconds)!=int or not 12<=seconds<=60 or type(fold)!=bool:raise SystemExit('参数错误')
    h=get('scene-state.json')
    fail=reason(h,clock.time())
    if fail:raise SystemExit(fail)
    before=get('scene-request.json')
    if expected_request is not None and before!=expected_request:raise SystemExit('冷启动已取消')
    if before.get('seq')!=h.get('seq'):raise SystemExit('前一个请求已变化')
    key=h['session']
    def check():
        current=get('scene-state.json')
        fail=reason(current,clock.time())
        if fail or current.get('session')!=key or get('scene-request.json')!=before:
            raise SystemExit(fail or '请求已取消')
    # Preflight uses a non-moving intent. If cancelled or timed out, return
    # immediately to the prior lamp mode without touching any newer settings.
    orig=get('options.json')
    token=clock.time_ns()
    cfg=dict(orig,mode='auto',intent='show4',preflight=clock.time(),track=False,show4_token=token,
             show4_style=style)
    with dispatch():
        check()
        if get('options.json')!=orig:raise SystemExit('灯光设置已变化')
        put('options.json',cfg)
    accepted=False
    refused=False
    q=None
    try:
        for i in range(65):
            check()
            if style=='lift-return':break
            st=get('state.json')
            target=get('target.json')
            if (st.get('camera_open') and not st.get('camera_fault') and
                0<=clock.time()-st.get('at',0)<1. and st['at']>=cfg['preflight']
                and 0<=clock.monotonic()-target.get('stamp',0)<.35):break
            clock.sleep(.065)
        else:raise SystemExit('镜头未就绪')
        with dispatch():
            if get('options.json')!=cfg:raise SystemExit('灯光设置已变化')
            check()
            q=dict(cmd='show4',session=key,seq=token,stamp=clock.monotonic(),style=style,seconds=seconds,fold_first=fold)
            put('scene-request.json',q)
        for _ in range(28):
            v=get('scene-state.json')
            if get('scene-request.json')!=q:raise SystemExit('已取消')
            if v.get('session')==key and v.get('seq')==token and 0<=clock.time()-v.get('at',0)<.8:
                if v.get('phase') in ('fold','rise','to_look','waking'):
                    accepted=True
                    return q
                if v.get('phase')=='fault_hold':
                    detail=elbow_status(v)
                    raise SystemExit('\n'.join(detail) if detail else v.get('reason') or '已保护')
                if v.get('phase')=='read' and v.get('start_refused'):
                    refused=True
                    raise SystemExit(v['start_refused'])
            clock.sleep(.05)
        raise SystemExit('未收到启动回执')
    finally:
        if not accepted:
            with dispatch():
                if get('scene-request.json')==(q if q is not None else before):
                    if q is not None and not refused:
                        put('scene-request.json',dict(cmd='stop',session=key,seq=clock.time_ns(),stamp=clock.monotonic()))
                    if get('options.json')==cfg:put('options.json',orig)
