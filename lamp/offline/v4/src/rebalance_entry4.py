"""Recover only acknowledged position packets between a held rise and its last support."""
import hashlib
import json
from itertools import groupby

from lamp_arm import guard

TEMP_PROBE = 'ID 3 independent support temperature or alarm'
COOL_TIMEOUT = '退回先前承重包后肘温仍未稳定到运动范围，保持当前扭矩'
COORD_RESTORED = 'support effort, temperature or encoder direction changed'
PAIR_NO_FOLLOW = 'measured wrist or shoulder did not follow the inward support curve'
LATE_ELBOW = '向减小肘部偏差的方向调整后，肘部实位不足以改变肩部受力姿势，保持当前承重目标'
RECOVERABLE = (TEMP_PROBE, COOL_TIMEOUT, COORD_RESTORED, PAIR_NO_FOLLOW, LATE_ELBOW)

OPTICAL_NO_FOLLOW='灯头相机未确认肩部带动上臂，保持扭矩'
OPTICAL_OUTER_STOP='invalid servo feedback or unsettled reference'
PITCH_LOADED='肩腕联动承重、位置或电流变化'

def verify_pitch_relief_hold(h,source,*,review_wrist=False):
    """Check a stationary loaded support for withdrawal only."""
    from rise_entry4 import reviewed_wrist_axis
    from scene4 import valid_joint_temperatures
    proof=source['relieve_pitch']
    q=proof['held_goals']
    guard(h['raw_goals']==h['goals']==q and h['locked']==h['torque_on']==[1]*5 and h['actual_caps']==[1000]*5 and
          all(len(h[k])==5 for k in ('feedback','ticks','load','volts','temps')) and
          all(abs(p-b)<=2 for p,b in zip(h['ticks'],proof['ticks'])) and
          all(len(f)==6 and f[0]==g and not f[1] and not any(f[4:]) for f,g in zip(h['feedback'],q)) and
          h['load']==[f[2]&1023 for f in h['feedback']] and
          all(v<=m for v,m in zip(h['load'],(156,272,300,144,145))) and
          h['feedback'][1][3]&32767<=proof['trigger_current'] and valid_joint_temperatures(h['temps'],True) and
          (all(5<=v<=5.9 for v in h['volts']) or review_wrist and reviewed_wrist_axis(h['volts'],True)==5),
          '肩部撤回前五轴持位、供电或负载发生变化')

def pitch_relief_entry(previous,h,rows,src):
    from rise_entry4 import display_hold
    from scene4 import valid_joint_temperatures
    trace=rows[1:]
    origin=previous['goals']
    prior=previous['pitch_assisted_shoulder']
    stages=[(k,list(v)) for k,v in groupby(trace,key=lambda r:r['phase'])]
    guard(h['reason']==PITCH_LOADED and not previous.get('relieve_pitch') and
          origin==prior['goals']==[2037,1739,2195,3146,2588] and
          [k for k,_ in stages]==['recheck','pitch_assist_entry','pitch_assist_wrist','pitch_assist_baseline',
                                   'pitch_assist_shoulder','fault_hold'],'未核实腕部支撑与肩部受阻的完整过程')
    _,entry,wrist,baseline,shoulder,stopped=[v for _,v in stages]
    bad,end=shoulder[-1],stopped[0]
    held=end['goals']
    target=baseline[-1]['goals']
    packets=[v for v,_ in groupby(r['goals'][1] for r in shoulder)]
    guard(len(stopped)==1 and entry[0]['goals']==origin and target[1]==1739 and target[3]==held[3]==3089 and
          [k for k,_ in groupby(r['goals'][3] for r in wrist)]==list(range(3146,3088,-1)) and
          packets==list(range(1739,1724,-1)) and all(r['goals'][1]==1739 for r in entry+wrist+baseline) and
          all(r['goals'][3]==3089 and r['ticks'][3]==3098 for r in shoulder+stopped) and
          bad['raw_goals']==end['raw_goals']==held and bad['ticks']==end['ticks'] and
          bad['feedback'][1][3]&32767==34 and bad['load'][1]==264 and end['reason']==PITCH_LOADED and
          not any(r['feedback'][1][3]&32767>32 for r in trace[:-2]),'未确认肩部停位及逐包撤回区间')
    last=origin
    changes=0
    for r in trace:
        q=r['goals']
        changes+=q!=last
        last=q
        guard(r['pid']==h['pid'] and r['seq']==h['seq'] and r['ids']==[1,2,3,4,5] and r['feedback_valid'] and
              r['locked']==r['torque_on']==[1]*5 and r['actual_caps']==[1000]*5 and
              q==r['raw_goals'] and q[::2]==origin[::2] and r['moves']==changes and
              all(len(f)==6 and f[0]==v and not f[4] for f,v in zip(r['feedback'],q)) and
              len(r['feedback'])==len(r['volts'])==len(r['ticks'])==5 and r['load']==[f[2]&1023 for f in r['feedback']]
              and all(5<=v<=5.9 for v in r['volts']) and valid_joint_temperatures(r['temps'],True) and
              r['ticks'][0:3]==prior['ticks'][0:3] and abs(r['ticks'][4]-prior['ticks'][4])<=1,
              '联动原始包回显或承重关节反馈不符')
    guard(changes==h['moves'] and end['ticks'][1]==1757 and end['ticks'][3]==3098,'受阻后实位与终点不符')
    proof=dict(seq=h['seq'],held_goals=held,end_goals=target,packets=packets,ticks=end['ticks'],trigger_current=34)
    src.update(goals=held,ticks=h['ticks'],trigger_ticks=end['ticks'],relieve_pitch=proof,
               pair_handoff_review=dict(seq=h['seq'],goals=held))
    verify_pitch_relief_hold(h,src)
    display_hold(h,src)
    return src

def optical_retry_reason(reason):
    return (reason in ('起立演示未收到新的相机画面','静止画面未能建立肩部观察基准',OPTICAL_NO_FOLLOW)
            or isinstance(reason,str) and reason.startswith('肩部相机静止画面读取失败'))

def pitch_assist_entry(previous,h,rows,src):
    """Accept a fully returned diagnostic where the shoulder encoder stayed outside."""
    from rise_entry4 import display_hold
    from scene4 import valid_joint_temperatures
    outer=previous['optical_return']
    home=outer['home_goals']
    p=outer['outward_ticks']
    trace=rows[1:]
    result=trace[-2].get('optical_shoulder') or {}
    stages=[k for k,_ in groupby(r['phase'] for r in trace if r['phase']!='rebalance_wrist_review')]
    trials=result.get('inward_trials',[])
    guard(previous.get('optical_shoulder') is True and not previous.get('pitch_assisted_shoulder') and
          h['reason']==trace[-1]['reason']==OPTICAL_NO_FOLLOW and home==[2037,1739,2195,3146,2588] and
          previous['goals']==outer['outer_goals'] and outer['packets']==list(range(1739,1752)) and
          stages==['recheck','optical_shoulder_baseline','optical_shoulder_retrace','optical_shoulder_restored',
                   'optical_shoulder_result','fault_hold'] and
          result.get('restored') is True and result.get('verified') is False and result.get('encoder_ok') is False and
          result.get('optical',{}).get('ok') is False and result.get('goals')==home and
          result.get('start_ticks')==result.get('inner_ticks')==result.get('end_ticks')==p and len(trials)==1,
          '缺少单肩试验完整回程及原位未内收的回执')
    trial=trials[0]
    lowered=trial['packets'][-1]
    stroke=list(range(home[1],lowered-1,-1))
    packets=[v for v,_ in groupby(r['goals'][1] for r in trace)]
    guard(1724<=lowered<home[1] and trial['packets']==stroke and trial['ticks']==p and
          packets==outer['packets'][::-1]+stroke[1:]+stroke[-2::-1] and
          h['moves']==trace[-1]['moves']==len(packets)-1,'肩部试验实际下发和复归包不完整')
    last=packets[0]
    changes=0
    for i,r in enumerate(trace):
        g=r['goals']
        changes+=g[1]!=last
        last=g[1]
        guard(r['pid']==h['pid'] and r['seq']==h['seq'] and r['ids']==[1,2,3,4,5] and r['feedback_valid'] and
              r['torque_on']==r['locked']==[1]*5 and r['actual_caps']==[1000]*5 and
              r['raw_goals']==g and g[:1]+g[2:]==home[:1]+home[2:] and r['moves']==changes and r['ticks']==p and
              all(len(f)==6 and f[0]==v and not any(f[4:]) for f,v in zip(r['feedback'],g)) and
              r['load']==[f[2]&1023 for f in r['feedback']] and
              len(r['feedback'])==len(r['volts'])==5 and valid_joint_temperatures(r['temps'],True),
              '肩腕减载来源出现邻轴移动、无回显位置包或异常状态')
        if min(r['volts'])<5:
            groups=r.get('independent_support',{}).get('5',[])
            guard(r['phase']=='rebalance_wrist_review' and all(5<=v<=5.9 for v in r['volts'][:4])
                  and 4.1<=r['volts'][4]<5 and len(groups)==1 and len(groups[0])==3
                  and all(len(s)==4 and 5<=s[0]<=5.9 and 0<s[1]<38 and s[2:]==[0,0] for s in groups[0])
                  and i+1<len(trace) and trace[i+1]['goals']==g and all(5<=v<=5.9 for v in trace[i+1]['volts']),
                  '5号电压没有在同一持位上独立复核恢复')
        else:guard(max(r['volts'])<=5.9,'持位总线电压超出记录范围')
    peak=max(r['feedback'][1][3]&32767 for r in trace)
    guard(peak==trial['current']<=32 and any(r['goals'][1]==lowered and r['load'][1]==trial['duty'] and
          r['feedback'][1][3]&32767==peak for r in trace) and
          h['goals']==h['raw_goals']==home and h['torque_on']==h['locked']==[1]*5 and h['actual_caps']==[1000]*5 and
          len(h['ticks'])==len(h['load'])==len(h['volts'])==len(h['feedback'])==5 and
          all(abs(x-y)<=1 for x,y in zip(h['ticks'],p)) and all(f[0]==v and not f[1] and not any(f[4:]) for f,v in zip(h['feedback'],home)) and
          h['load']==[f[2]&1023 for f in h['feedback']] and
          all(abs(x-y)<=24 for x,y in zip(h['load'],trace[-1]['load'])) and
          all(5<=v<=5.9 for v in h['volts']) and valid_joint_temperatures(h['temps'],True),'原包承重或肩部电流记录发生变化')
    src.pop('optical_return')
    src.update(ticks=h['ticks'],goals=home,trigger_ticks=p,pair_handoff_review=dict(seq=h['seq'],goals=home),
               pitch_assisted_shoulder=dict(seq=h['seq'],goals=home,ticks=p,load=h['load'],
                                            minimum_shoulder_goal=lowered,peak_shoulder_current=peak))
    display_hold(h,src)
    return src

def optical_outward_entry(previous,h,rows,src):
    """Recover the completed optical outward leg after one base encoder tick at rest."""
    from rise_entry4 import display_hold
    from scene4 import valid_joint_temperatures
    observed=previous['watch_shoulder_optical']
    home,origin=previous['goals'],previous['ticks']
    groups=[(k,list(g)) for k,g in groupby(rows[1:],lambda r:r['phase'])]
    guard(previous.get('optical_shoulder') is True and not previous.get('optical_return') and
          home==observed['goals']==[2037,1739,2195,3146,2588] and observed['end']==origin and
          [k for k,_ in groups]==['recheck','optical_shoulder_baseline','optical_shoulder_relax',
                                   'optical_shoulder_outward','support_review_failed','fault_hold'] and
          len(groups[-2][1])==len(groups[-1][1])==1,'未记录完整的肩部相机出程')
    _,baseline,relax,outward,failed,final=[g for _,g in groups]
    q,p=final[0]['goals'],final[0]['ticks']
    packets=list(range(home[1],home[1]+13))
    guard([v for v,_ in groupby(r['goals'][1] for r in relax)]==packets and
          len(outward)>=3 and q[1]==packets[-1] and len(p)==5 and 6<=p[1]-origin[1]<=16 and
          outward[-1]['optical_shoulder']['packets']==packets and
          outward[-1]['optical_shoulder']['baseline']['ok'] is True and
          outward[-1]['optical_shoulder']['start_ticks']==origin and
          baseline[-1]['goals']==home and baseline[-1]['ticks']==origin and
          all(r['goals']==q and r['ticks'][1]==p[1] for r in outward),
          '肩部实位或逐包出程回显不完整')
    last=home[1]
    changes=0
    for r in rows[1:]:
        g=r['goals']
        changes+=g[1]!=last
        last=g[1]
        guard(r['seq']==h['seq'] and r['pid']==h['pid'] and r['ids']==[1,2,3,4,5] and r['feedback_valid'] and
              r['torque_on']==r['locked']==[1]*5 and r['actual_caps']==[1000]*5 and r['raw_goals']==g and
              g[:1]+g[2:]==home[:1]+home[2:] and r['moves']==changes and
              len(r['feedback'])==len(r['volts'])==len(r['ticks'])==5 and
              all(len(f)==6 and f[0]==a and not any(f[4:]) for f,a in zip(r['feedback'],g)) and
              r['load']==[f[2]&1023 for f in r['feedback']] and all(5<=v<=5.9 for v in r['volts']) and
              valid_joint_temperatures(r['temps'],True) and r['ticks'][2:]==origin[2:] and
              abs(r['ticks'][0]-origin[0])<=1 and origin[1]<=r['ticks'][1]<=p[1],
              '肩部出程存在其他指令、报警或邻轴位移')
    bad,end=failed[0],final[0]
    guard(bad['reason']==end['reason']==h['reason']==OPTICAL_OUTER_STOP and
          bad['ticks'][0]-outward[-1]['ticks'][0] in (-1,1) and bad['ticks']==end['ticks'] and
          bad['feedback'][0][1]&32767==50 and all(not f[1] for f in bad['feedback'][1:]) and
          all(not f[1] for f in end['feedback']) and end['moves']==h['moves']==12,
          '端点停止原因不是随后静止的底座单格反馈')
    guard(h['goals']==h['raw_goals']==q and
          len(h['ticks'])==len(h['feedback'])==5 and all(abs(v-w)<=1 for v,w in zip(h['ticks'],p)) and
          h['locked']==h['torque_on']==[1]*5 and h['actual_caps']==[1000]*5 and
          all(f[0]==g and not f[1] and not any(f[4:]) for f,g in zip(h['feedback'],q)) and
          h['load']==[f[2]&1023 for f in h['feedback']] and h['load'][1]<=144 and h['load'][2]<=300 and
          all(5<=v<=5.9 for v in h['volts']) and valid_joint_temperatures(h['temps'],True),
          '肩部外端的实际持位或供电已变化')
    src.update(ticks=h['ticks'],goals=q,trigger_ticks=p,pair_handoff_review=dict(seq=h['seq'],goals=q),
               optical_return=dict(seq=h['seq'],start_ticks=origin,start_load=baseline[-1]['load'],
                                   outward_ticks=p,home_goals=home,outer_goals=q,packets=packets))
    display_hold(h,src)
    return src

def optical_retry_entry(previous,h,rows,src):
    """Recover an unused or fully retraced optical observation at the same support."""
    from rise_entry4 import display_hold
    from scene4 import valid_joint_temperatures
    proof=previous['watch_shoulder_optical']
    outer=previous.get('optical_return')
    paired=previous.get('pitch_assisted_shoulder')
    q=previous['goals']
    p=previous['ticks']
    anchor=outer['outward_ticks'] if outer else paired['ticks'] if paired else proof['end']
    shoulder_limit=paired['load'][1]+24 if paired else 144
    guard(previous.get('optical_shoulder') is True and not previous.get('watch_shoulder_confirmed') and
          optical_retry_reason(h['reason']) and proof['goals']==[2037,1739,2195,3146,2588] and
          (not paired or not outer and q==paired['goals'] and h['reason']!=OPTICAL_NO_FOLLOW) and
          (q==proof['goals'] if outer is None else h['reason']!=OPTICAL_NO_FOLLOW and
           q==outer['outer_goals'] and outer['home_goals']==proof['goals']) and
          all(abs(x-y)<=2 for x,y in zip(p,anchor)),'相机重试缺少原始承重记录')
    trace=rows[1:]
    phases=[r['phase'] for r in trace]
    guard(phases[-1]=='fault_hold' and 'fault_hold' not in phases[:-1] and
          all(r.get('seq')==h['seq'] and r.get('pid')==h['pid'] and r.get('ids')==[1,2,3,4,5] and
              r.get('torque_on')==r.get('locked')==[1]*5 and r.get('actual_caps')==[1000]*5 and
              r.get('feedback_valid') and r.get('raw_goals')==r.get('goals') and len(r['goals'])==5 and
              r['goals'][:1]+r['goals'][2:]==q[:1]+q[2:] and len(r.get('feedback',()))==5 and
              all(len(f)==6 and not f[4] for f in r['feedback']) for r in trace),
          '相机试验有未核实的关节状态或目标')
    packets=[v for v,_ in groupby(r['goals'][1] for r in trace)]
    guard(trace[-1]['moves']==h['moves']==len(packets)-1 and packets[0]==packets[-1]==q[1],
          '相机试验包计数或最终目标不符')
    stages=[r for r in phases[:-1] if r not in ('recheck','rebalance_thermal_review','rebalance_wrist_review')]
    if h['reason']==OPTICAL_NO_FOLLOW:
        maxima=max(packets)
        expected=list(range(q[1],maxima+1))
        receipt=trace[-2].get('optical_shoulder') or {}
        guard([v for v,_ in groupby(stages)]==['optical_shoulder_baseline','optical_shoulder_relax',
              'optical_shoulder_outward','optical_shoulder_retrace','optical_shoulder_restored','optical_shoulder_result'] and
              q[1]<maxima<=q[1]+12 and packets==expected+expected[-2::-1] and
              receipt.get('verified') is False and receipt.get('restored') is True and
              receipt.get('goals')==q and receipt.get('packets')==expected and
              len(receipt.get('end_ticks',()))==5 and all(abs(x-y)<=2 for x,y in zip(receipt['end_ticks'],p)),
              '相机试验缺少完整回程或持位回执')
        for _,group in groupby(trace,lambda r:r['goals'][1]):
            guard(any(r['feedback'][1][0]==r['goals'][1] for r in group),'相机试验缺少肩部实际目标回读')
    else:
        guard(packets==[q[1]] and all(v=='optical_shoulder_baseline' for v in stages),
              '相机采样失败前已经下发运动目标')
    for row in (trace[-1],h):
        guard(row['raw_goals']==row['goals']==q and len(row['ticks'])==len(row['load'])==len(row['volts'])==5 and
              all(abs(x-y)<=2 for x,y in zip(row['ticks'],p)) and all(abs(x-y)<=2 for x,y in zip(row['ticks'],anchor)) and
              row['load']==[f[2]&1023 for f in row['feedback']] and
              all(not f[1] and not any(f[4:]) and f[0]==g for f,g in zip(row['feedback'],q)) and
              row['load'][1]<=shoulder_limit and row['load'][2]<=300 and (row['feedback'][1][3]&32767)<=32 and
              all(5<=v<=5.9 for v in row['volts']) and valid_joint_temperatures(row['temps'],True),
              '相机试验后肩肘腕未恢复原承重点')
    src.update(ticks=h['ticks'],trigger_ticks=trace[-1]['ticks'],pair_handoff_review=dict(seq=h['seq'],goals=q))
    if paired:src['pitch_assisted_shoulder']=dict(paired,seq=h['seq'])
    display_hold(h,src)
    return src

def observed_shoulder_entry(previous,h,rows,src,*,optical=False):
    """Require a real inward stroke, all return packets, and the attained encoder pose."""
    from rise_entry4 import display_hold
    from scene4 import valid_joint_temperatures
    phases=[(name,list(group)) for name,group in groupby(rows[1:],lambda r:r['phase'])]
    guard([name for name,_ in phases]==['recheck','watch_shoulder_start','watch_shoulder_inward',
          'watch_shoulder_retrace','support_review_failed','fault_hold'] and
          all(len(phases[k][1])==1 for k in (1,4,5)) and previous.get('assist_next') is True and
          previous.get('support_rebalance') and previous.get('elbow_balance',{}).get('end_goal')==2195,
          '缺少连续的肩部现场观察与完整撤回')
    checked,starts,inward,retrace,failed,final=[group for _,group in phases]
    begin,bad,end=starts[0],failed[0],final[0]
    q,p=begin['goals'],begin['ticks']
    after=end['ticks']
    guard(len(checked)>=12 and checked[-1]['fresh_wrist4_seconds']>=4 and
          q==previous['goals']==[2037,1739,2195,3146,2588] and
          len(inward)>=3 and len(retrace)>=3 and
          max(abs(x-y) for x,y in zip(p,previous['ticks']))<=2,'肩部试验起点不符')
    trace=[*checked,begin,*inward,*retrace,bad,end]
    count=0
    last=q
    for r in trace:
        actual=r['goals']
        count+=actual!=last
        last=actual
        guard(r['seq']==h['seq'] and r['pid']==h['pid'] and r['ids']==[1,2,3,4,5] and
              r['torque_on']==r['locked']==[1]*5 and r['actual_caps']==[1000]*5 and r['feedback_valid'] and
              len(r['feedback'])==len(actual)==5 and actual==r['raw_goals']==[f[0] for f in r['feedback']] and
              actual[:1]+actual[2:]==q[:1]+q[2:] and all(not f[4] for f in r['feedback']) and
              all(abs(r['ticks'][k]-p[k])<=2 for k in (0,2,3,4)) and r['moves']==count,
              '肩部观察记录有未确认目标、邻轴位移或报警')
    packets=[k for k,_ in groupby(r['goals'][1] for r in (begin,*inward))]
    returned=[k for k,_ in groupby(r['goals'][1] for r in retrace)]
    guard(1709<=packets[-1]<q[1] and packets==list(range(q[1],packets[-1]-1,-1)) and
          returned==packets[-2::-1] and bad['goals']==end['goals']==h['raw_goals']==h['goals']==q and
          count==h['moves'] and p[1]-inward[-1]['ticks'][1]>=3 and 8<=p[1]-after[1]<=24 and
          all(p[1]-r['ticks'][1]>=8 for r in retrace[-3:]),
          '肩部内收实位或原路撤回包不足')
    groups=bad.get('independent_support',{}).get('4',[])
    shorts=groups[0] if len(groups)==1 else []
    guard(bad['reason']==end['reason']==h['reason']=='ID 4 repeated low supply' and end['phase']==h['phase']=='fault_hold' and
          len(shorts)==3 and all(len(r)==4 and 0<r[1]<38 and r[2:]==[0,0] for r in shorts) and
          5<=shorts[0][0]<=5.9 and 4.5<=shorts[1][0]<5 and 5<=shorts[2][0]<=5.9 and
          all(5<=v<=5.9 for r in (bad,end,h) for v in r['volts']),
          '4号腕部的单次短帧低读或其后完整反馈不符')
    guard(h['ids']==[1,2,3,4,5] and h['locked']==h['torque_on']==[1]*5 and h['actual_caps']==[1000]*5 and
          valid_joint_temperatures(h['temps'],True) and len(h['feedback'])==5 and
          all(f[0]==g and not f[1] and not any(f[4:]) for f,g in zip(h['feedback'],q)) and
          all(abs(v-w)<=2 for v,w in zip(after,h['ticks'])) and p[1]-h['ticks'][1]>=8 and
          h['load']==[f[2]&1023 for f in h['feedback']] and
          all(abs(v-w)<=24 for v,w in zip(h['load'],end['load'])) and (h['feedback'][1][3]&32767)<=32,
          '肩部已观察实位或承重状态变化')
    witness=dict(start=p,end=after,goals=q,seq=h['seq'],current_raw_peak=max(r['feedback'][1][3]&32767 for r in inward),
                 start_load=begin['load'],end_load=end['load'],wrist4_review=shorts)
    src['watch_shoulder_optical' if optical else 'watch_shoulder_confirmed']=witness
    if optical:src['optical_shoulder']=True
    src.update(goals=q,ticks=h['ticks'],trigger_ticks=after,watch_shoulder=True,
               pair_handoff_review=dict(seq=h['seq'],goals=q),wrist_handoff_axis=4,stall_load=h['load'][2])
    display_hold(h,src)
    return src


def late_elbow_entry(previous, h, rows, src, *, watch_shoulder=False):
    """Identify the held packet before a delayed elbow handoff or an observed shoulder trial."""
    from rise_entry4 import display_hold
    from scene4 import valid_joint_temperatures
    proof=previous.get('elbow_balance') or {}
    frames=rows[1:]
    start=next((r for r in frames if r['phase']=='elbow_balance_start'),{})
    done,end=frames[-2:]
    guard(proof and not previous.get('elbow_balance_late') and start and
          done['phase']=='elbow_balance_complete' and end['phase']==h['phase']=='fault_hold' and
          end['reason']==h['reason']==LATE_ELBOW and done.get('elbow_balance_shifted') is False and
          done.get('elbow_balance_held_seconds',0)>=75 and done.get('elbow_balance_settled_seconds',0)>=3 and
          start['goals']==proof['origin']==previous['goals'] and
          start['ticks']==done['elbow_balance_start_ticks'] and start['load']==done['elbow_balance_start_load'],
          '缺少已完成的肘部减偏差和静止持位实证')
    final=start['goals'][:]
    final[2]=proof['end_goal']
    delta=final[2]-start['goals'][2]
    guard(0<delta<=12 and final==h['goals']==h['raw_goals']==end['goals']==done['goals'] and
          done['moves']==end['moves']==h['moves']==delta and
          [p for p,_ in groupby(r['phase'] for r in frames if r['phase']!='rebalance_wrist_review')]==
          ['recheck','elbow_balance_start','elbow_balance','elbow_balance_settle','elbow_balance_complete','fault_hold'],
          '最终肘部目标或动作阶段与记录不符')
    last=start['goals'][2]
    for r in frames:
        q=r['goals']
        guard(r['seq']==h['seq'] and r['pid']==h['pid'] and r['ids']==[1,2,3,4,5] and r['feedback_valid'] and
              r['locked']==r['torque_on']==[1]*5 and r['actual_caps']==[1000]*5 and
              q==r['raw_goals'] and q[:2]+q[3:]==final[:2]+final[3:] and q[2]-last in (0,1) and
              r['moves']==q[2]-start['goals'][2] and
              len(r['feedback'])==5 and all(f[0]==g and not f[4] for f,g in zip(r['feedback'],q)),
              '减偏差记录有未确认的位置包或其他轴动作')
        last=q[2]
    p,L=start['ticks'],start['load']
    actual=h['ticks']
    gain=actual[2]-p[2]
    guard(all(abs(actual[i]-p[i])<=m for i,m in ((0,2),(1,3),(3,4),(4,2))) and
          len(h['feedback'])==5 and all(f[0]==g and not f[1] and not any(f[4:]) for f,g in zip(h['feedback'],final)) and
          h['load']==[f[2]&1023 for f in h['feedback']] and L[2]-h['load'][2]>=32 and
          all(v<=b+m for v,b,m in zip(h['load'],L,(16,16,16,24,16))) and
          valid_joint_temperatures(h['temps'],True) and len(h['volts'])==5 and all(5<=v<=5.9 for v in h['volts']) and
          h['locked']==h['torque_on']==[1]*5 and h['actual_caps']==[1000]*5,
          '肘部保持最后目标，等待编码器实际向大刻度改变至少4格并确认减载')
    if watch_shoulder:
        guard(previous.get('assist_next') is True and final==[2037,1739,2195,3146,2588] and
              abs(actual[2]-done['ticks'][2])<=2 and 30<=actual[2]-final[2]<=36 and
              all(abs(actual[i]-end['ticks'][i])<=m for i,m in ((1,2),(3,4))) and
              abs(h['load'][2]-done['load'][2])<=20 and abs(h['load'][1]-done['load'][1])<=20,
              '现场肩部观察的原位实测支撑已改变')
        src.update(watch_shoulder=True)
    else:
        guard(4<=gain<=10 and actual[2]<=2236 and actual[2]-final[2]>=30,
              '肘部保持最后目标，等待编码器实际向大刻度改变至少4格并确认减载')
        src.update(elbow_balance_late=True,elbow_balance_late_receipt=dict(seq=h['seq'],goals=final,
                   start_ticks=p,initial_load=L,held_seconds=done['elbow_balance_held_seconds']))
    src.update(goals=final,ticks=actual,trigger_ticks=actual,
               pair_handoff_review=dict(seq=h['seq'],goals=final),stall_load=h['load'][2])
    display_hold(h,src)
    return src


def elbow_reference(previous, directory, target):
    """Find the original acknowledged inward packet; its pose is not a reverse path."""
    from assist_splice4 import replay_path
    original=previous['support_rebalance']['descriptor']
    curve=replay_path(original, original['anchor_goals'])
    ref=previous
    while ref:
        seq=ref['seq']
        data=(directory/f'start4-{seq}.jsonl').read_bytes()
        guard(hashlib.sha256(data).hexdigest()==ref['sha256'],'历史肘部位置包归档不符')
        trace=[json.loads(l) for l in data.splitlines()]
        guard(trace[-1]['seq']==seq,'历史肘部位置包控制序号不符')
        splice=next((r for r in trace if r.get('phase')=='assist_splice'),None)
        if splice and splice.get('path_points')==original['points'] and splice.get('path_rates')==original['rates']:
            for i,r in enumerate(trace):
                io=r.get('motion_io') or {}
                q=r.get('goals',[])
                commands=io.get('confirmed',[])
                if (r.get('phase')=='rise' and len(commands)==1 and commands[0][:2]==[3,target] and
                    i and commands==trace[i-1].get('motion_io',{}).get('issued') and
                    len(q)==5 and q==io.get('feedback_goals') and q==[f[0] for f in r['feedback']] and
                    q[0]==original['anchor_goals'][0] and q[4]==original['anchor_goals'][4] and
                    r['torque_on']==[1]*5 and r['ids']==[1,2,3,4,5] and
                    r['actual_caps']==[1000]*5 and all(not f[4] for f in r['feedback'])):
                    at=r['assisted_curve_time']
                    guard(r['seq']==seq and 0<at<original['start_time'] and curve.sample(at)==q and
                          splice['path_width']==original['width'] and
                          abs(q[1]-original['anchor_goals'][1])<=2 and abs(q[3]-original['anchor_goals'][3])<=6,
                          '历史位置包与原曲线、肩腕支撑不符')
                    descriptor=dict(original,anchor_goals=q,start_time=at)
                    replay_path(descriptor,q)
                    return descriptor,dict(seq=seq,sha256=ref['sha256'],at=r['at'],goals=q,ticks=r['ticks'],
                                           load=r['load'],confirmed=commands)
        parent=trace[0].get('source') or {}
        if not parent or not 0<parent['seq']<seq:break
        ref=parent
    raise RuntimeError('原位历史中没有找到已确认的备用肘部目标')


def elbow_balance_entry(previous,h,rows,src,directory):
    """Admit one elbow demand reduction after a real, fully reversed shoulder attempt."""
    from rise_entry4 import display_hold
    from scene4 import valid_joint_temperatures
    plan=previous['support_rebalance']
    home=plan['packets'][-1]
    guard(not previous.get('elbow_balance') and plan.get('resume_index')==len(plan['packets'])-1 and
          previous['goals']==plan.get('resume_goals')==home and h['phase']=='fault_hold' and
          h['reason']==PAIR_NO_FOLLOW and home==[2037,1739,2183,3146,2588],
          '新的肘部减偏差试验仅从已撤回的支撑包进入一次')
    frames=rows[1:]
    phases=[p for p,_ in groupby(r['phase'] for r in frames)]
    guard(phases==['recheck','rebalance_start','rebalance_settle','rebalance_complete','rebalance_cooling',
                  'inward_coord','inward_coord_retrace','inward_coord_restored','inward_result','fault_hold'],
          '肩部试验起止阶段不完整')
    forward=[r for r in frames if r['phase']=='inward_coord']
    back=[r for r in frames if r['phase']=='inward_coord_retrace']
    prefix=frames[:frames.index(forward[0])]
    group=[r for r in prefix if r['phase']=='recheck']
    complete=next(r for r in prefix if r['phase']=='rebalance_complete')
    guard(len(group)>=12 and group[-1].get('fresh_wrist4_seconds',0)>=4 and
          all(r.get('fresh_wrist4_source')==previous['seq'] and r.get('pair_handoff_origin')==previous['pair_handoff_review']
              for r in group) and prefix[-1].get('cool_rounds',0)>=3 and
          all(r['moves']==0 and r['raw_goals']==home for r in prefix) and
          complete.get('rebalance_complete') and complete['relaxed_goals']==home,
          '已撤回试验缺少原接管、冷却或支撑包')
    start=forward[0]
    p=start['ticks']
    q_old=home
    moves=0
    for r in frames:
        q=r['raw_goals']
        moves+=int(q!=q_old)
        valid=(r['seq']==h['seq'] and r['pid']==h['pid'] and r['ids']==[1,2,3,4,5] and
               r['feedback_valid'] and r['locked']==r['torque_on']==[1]*5 and r['actual_caps']==[1000]*5 and
               q==r['goals']==[f[0] for f in r['feedback']] and q[::2]==home[::2] and
               max(abs(a-b) for a,b in zip(q,q_old))<=2 and r['moves']==moves and
               r['load']==[f[2]&1023 for f in r['feedback']] and all(not f[4] for f in r['feedback']) and
               all(5<=v<=5.9 for v in r['volts']) and valid_joint_temperatures(r['temps'],True,support_only=True))
        guard(valid,'肩腕试验中的位置包、报警、电压或驱动状态不符')
        q_old=q
    outward=[list(q) for q,_ in groupby(tuple(r['goals']) for r in forward)]
    restored=[list(q) for q,_ in groupby(tuple(r['goals']) for r in back)]
    guard(outward[0]==home and restored==outward[-2::-1] and moves==2*(len(outward)-1) and
          8<=home[1]-outward[-1][1]<=12 and 45<=home[3]-outward[-1][3]<=60 and
          all(a[1]>=b[1] and a[3]>=b[3] for a,b in zip(outward,outward[1:])) and
          p[3]-min(r['ticks'][3] for r in forward)>=48 and
          all(r['ticks'][1:3]==p[1:3] and r['load'][2]==start['load'][2] and r['temps'][2]<47 for r in forward) and
          max(r['load'][1] for r in forward)-start['load'][1]>=64 and
          all(r['ticks'][1]==p[1] and abs(r['ticks'][2]-p[2])<=1 for r in back),
          '未证实肩肘静止、腕内收和完整逆序撤回')
    end=frames[-1]
    result=frames[-2]
    guard(result.get('shoulder_followed') is False and result.get('coord_reason')==end['reason']==PAIR_NO_FOLLOW and
          all(r['goals']==r['raw_goals']==home and r['torque_on']==r['locked']==[1]*5 and
              all(f[0]==g and not f[1] and not any(f[4:]) for f,g in zip(r['feedback'],home))
              for r in (frames[-3],result,end,h)) and end['moves']==h['moves'] and
          len(h['volts'])==5 and all(5<=v<=5.9 for v in h['volts']) and valid_joint_temperatures(h['temps'],True) and
          h['load']==[f[2]&1023 for f in h['feedback']] and 0<=h['load'][2]<400 and
          all(abs(a-b)<=2 for a,b in zip(end['ticks'],h['ticks'])) and
          all(abs(a-b)<=16 for a,b in zip(end['load'],h['load'])) and 32<=h['ticks'][2]-home[2]<=46,
          '回撤后持位与当前实位、供电或温度不符')
    target=home[2]+12
    descriptor,reference=elbow_reference(previous,directory,target)
    src.update(goals=home,ticks=h['ticks'],trigger_ticks=end['ticks'],stall_load=h['load'][2],
               pair_handoff_review=dict(seq=h['seq'],goals=home),
               elbow_balance=dict(end_goal=target,origin=home,ticks=h['ticks'],load=h['load'],
                                  descriptor=descriptor,reference=reference))
    display_hold(h,src)
    return src


def thermal_wrist_return(rows, held, final):
    """Recognise a temperature-only withdrawal before any shoulder packet was issued."""
    phases = [r['phase'] for r in rows]
    guard('inward_coord' in phases, '缺少提前撤回腕部的实际轨迹')
    first = phases.index('inward_coord')
    tail = rows[first:]
    guard([phase for phase,_ in groupby(r['phase'] for r in tail)] ==
          ['inward_coord','inward_coord_retrace','inward_coord_restored','inward_result','fault_hold'],
          '缺少腕部向内、撤回、静止或最终回执')
    forward = [r for r in tail if r['phase'] == 'inward_coord']
    returned = [r for r in tail if r['phase'] == 'inward_coord_retrace']
    restored, result = tail[-3:-1]
    base = forward[0]
    p, load = base['ticks'], base['load']
    start_count = base['moves']
    wrist = [q for q,_ in groupby(r['raw_goals'][3] for r in forward)]
    guard(base['raw_goals'] == final and 1 <= len(wrist)-1 <= 4 and
          wrist == list(range(final[3],final[3]-len(wrist),-1)) and
          [q for q,_ in groupby(r['raw_goals'][3] for r in returned)] == wrist[-2::-1] and
          len(tail) > len(forward) and tail[-1]['moves'] == start_count+2*(len(wrist)-1) and
          tail[-1]['reason'] == result.get('coord_reason') == COORD_RESTORED and
          result.get('shoulder_followed') is False and restored['raw_goals'] == final,
          '腕部目标没有逐包撤回，或已有肩部尝试')
    last = final
    moves = start_count
    for r in tail:
        q = r['raw_goals']
        moves += int(q != last)
        last = q
        guard(r['seq'] == held['seq'] and r['pid'] == held['pid'] and
              r['ids'] == [1,2,3,4,5] and r['feedback_valid'] and
              r['locked'] == r['torque_on'] == [1]*5 and r['actual_caps'] == [1000]*5 and
              q == r['goals'] and q[:3] == final[:3] and q[4] == final[4] and moves == r['moves'] and
              r['ticks'] == p and len(r['feedback']) == 5 and
              all(f[0]==g and not f[1] and not any(f[4:]) for f,g in zip(r['feedback'],q)) and
              r['load'] == [f[2]&1023 for f in r['feedback']] and
              r['load'][1] <= 252 and r['load'][2] <= load[2]+20 and r['load'][3] <= 224 and
              len(r['volts']) == 5 and all(5 <= v <= 5.9 for v in r['volts']) and
              all(0 < t < 38 for i,t in enumerate(r['temps']) if i != 2), '存在温度以外的停因或新的负载')
    guard(all(0 < r['temps'][2] < 47 for r in [*forward[:-1], *tail[len(forward):]]) and
          forward[-1]['temps'][2] == 47 and held['temps'][2] <= 47 and
          0 <= returned[0]['at']-forward[-1]['at'] < .5 and
          all(len(r.get('independent_support',{}).get('3',[])) == 1 and
              len(r['independent_support']['3'][0]) == 3 and all(len(s)==4 and 5 <= s[0] <= 5.9 and
              s[1] == r['temps'][2] and s[2:] == [0,0] for s in r['independent_support']['3'][0])
              for r in (base,restored)),
          '腕部撤回前后缺少肘温独立复测，或有重复升温')
    return first, dict(seq=held['seq'], phase='inward_coord_restored', wrist_packets=wrist,
                       initial_temperature=base['temps'][2], trigger_temperature=forward[-1]['temps'][2],
                       restored_temperature=restored['temps'][2])


def resume_evidence(previous, held, rows, src):
    """Re-enter on the encoder-confirmed packet; never repeat a failed temperature review."""
    from rise_entry4 import display_hold
    from scene4 import valid_joint_temperatures
    plan = previous['support_rebalance']
    reason = held['reason']
    frames = rows[1:]
    packets = plan['packets']
    index = plan.get('resume_index', 0)
    start_index = index
    guard(reason in RECOVERABLE and held['phase'] == 'fault_hold' and
          not (previous.get('rebalance_retries') or {}).get(reason) and
          0 <= index < len(packets) and frames[-1]['phase'] == 'fault_hold' and
          frames[-1]['reason'] == reason and previous['goals'] == packets[index] and
          held['raw_goals'] == held['goals'], '回撤后的同类复核已用过，或现有记录不符')
    stages = {'recheck','rebalance_start','rebalance_retrace','rebalance_settle','rebalance_complete',
              'rebalance_cooling','rebalance_wrist_review','support_review_failed','rebalance_held','fault_hold'}
    check_frames = frames
    if reason == COORD_RESTORED:
        end_index,coord_evidence = thermal_wrist_return(frames, held, packets[-1])
        check_frames = frames[:end_index]
    for r in check_frames:
        q = r['raw_goals']
        if q != packets[index]:
            guard(index+1 < len(packets) and q == packets[index+1] and
                  r['phase'] in ('rebalance_retrace','support_review_failed','rebalance_wrist_review'),
                  '已回读的回撤目标不连续')
            index += 1
        guard(r['phase'] in stages and r['seq'] == held['seq'] and r['pid'] == held['pid'] and
              r['ids'] == [1,2,3,4,5] and r['feedback_valid'] and r['goals'] == q and
              r['locked'] == r['torque_on'] == [1]*5 and r['actual_caps'] == [1000]*5 and
              r['moves'] == index-start_index and r['load'] == [f[2]&1023 for f in r['feedback']] and
              len(r['feedback']) == 5 and all(not f[4] for f in r['feedback']) and
              not any((r.get('motion_io') or {}).get(k) for k in ('issued','confirmed')) and
              not r.get('write_unconfirmed') and
              (r.get('rebalance_confirmed_index') is None or r['rebalance_confirmed_index'] == index) and
              (not r.get('last_intended_goal') or r['last_intended_goal'] == q),
              '回撤记录有未回读写入、扭矩变化或未知阶段')
    final = packets[index]
    end = frames[-1]
    guard(held['goals'] == final and end['moves'] == held['moves'] and
          all(len(r['ticks']) == 5 and r['raw_goals'] == final and
              r['locked'] == r['torque_on'] == [1]*5 and r['actual_caps'] == [1000]*5 and
              all(f[0] == g and not f[1] and not any(f[4:]) for f,g in zip(r['feedback'],final)) and
              valid_joint_temperatures(r['temps'], True, support_only=True) and
              len(r['volts']) == 5 and all(5 <= v <= 5.9 for v in r['volts']) and
              r['load'] == [f[2]&1023 for f in r['feedback']] and
              all(0 <= v < m for v,m in zip(r['load'],(156,265,485,245,145)))
              for r in (held,end)) and
          all(abs(a-b) <= (2 if index < len(packets)-1 else 5) for a,b in zip(held['ticks'],end['ticks'])),
          '回撤停位的当前反馈与原目标不符')
    checks = [r for r in frames if r['phase'] == 'recheck']
    guard(len(checks) >= 12 and checks[-1].get('fresh_wrist4_seconds',0) >= 4 and
          checks[-1].get('fresh_wrist4_final') and all(r.get('fresh_wrist4_source') == previous['seq'] and
              r.get('pair_handoff_origin') == previous['pair_handoff_review'] for r in checks),
          '原接管缺少完整独立复核')
    if reason == TEMP_PROBE:
        failures = [r for r in frames if r['phase'] == 'support_review_failed']
        guard(len(failures) == 1, '独立超温发生多次')
        bad = failures[0]
        groups = (bad.get('independent_support') or {}).get('3') or []
        raw = groups[0] if len(groups) == 1 else []
        ref = bad['temps'][2]
        guard(bad['reason'] == reason and bad['raw_goals'] == final and 0 < ref < 50 and
              len(raw) == 3 and all(len(s)==4 and 5 <= s[0] <= 5.9 and s[2:]==[0,0] for s in raw) and
              50 <= raw[0][1] <= ref+2 and raw[1][1] == raw[2][1] == ref and
              end['temps'][2] == ref and abs(held['temps'][2]-ref) <= 1 and
              all(r['phase'] in ('rebalance_held','fault_hold') for r in frames[frames.index(bad)+1:]),
              '独立肘温未在同组后两读恢复，或有报警或持续升温')
        if not any(r['phase']=='rebalance_start' for r in frames):
            guard(index == start_index and all(r['phase'] in ('recheck','support_review_failed','fault_hold')
                  and r['moves'] == 0 and r['ticks'] == end['ticks'] for r in frames),
                  '回撤开始前的目标或姿势已经变化')
        evidence = dict(seq=held['seq'], phase=bad['phase'], independent=raw, full_temperature=ref)
    elif reason == COOL_TIMEOUT:
        cooling = [r for r in frames if r['phase'] == 'rebalance_cooling']
        guard(index == len(packets)-1 and cooling and cooling[-1].get('held_seconds',0) >= 480 and
              (any(r.get('rebalance_complete') and r['relaxed_goals']==final for r in frames)
               or start_index == index) and 0 < held['temps'][2] < 47,
              '回撤后仍未实测冷却到联动范围')
        evidence = dict(seq=held['seq'], phase=cooling[-1]['phase'], held_seconds=cooling[-1]['held_seconds'])
    else:
        complete = [r for r in check_frames if r.get('rebalance_complete')]
        guard(index == len(packets)-1 and len(complete)==1 and complete[0]['phase']=='rebalance_complete' and
              complete[0]['relaxed_goals']==packets[-1] and check_frames[-1]['phase']=='rebalance_cooling' and
              check_frames[-1]['cool_rounds']>=3 and frames[end_index]['moves']==index-start_index,
              '提前撤回的腕部缺少原支撑包和冷却回执')
        evidence = coord_evidence
    admitted = dict(plan, resume_index=index, resume_goals=final, resume_ticks=held['ticks'], resume_load=held['load'])
    starts = [r for r in frames if r['phase'] == 'rebalance_start']
    if starts and not start_index:
        admitted.update(load_before=starts[0]['load'], current_before=starts[0]['raw_current_234'])
    retries = dict(previous.get('rebalance_retries') or {})
    retries[reason] = evidence
    src.update(goals=final,ticks=held['ticks'],trigger_ticks=end['ticks'],stall_load=held['load'][2],
               support_rebalance=admitted,rebalance_retries=retries,pair_handoff_review=dict(seq=held['seq'],goals=final))
    display_hold(held,src)
    return src


def check_wrist_return(rows, held, plan):
    """Require the wrist-supported shoulder test to have returned all of its writes."""
    q = plan['origin']
    frames = rows[1:]
    stop, end = frames[-2:]
    guard(stop.get('support_stage') == 'fixed_wrist_reverse_restored' and
          stop.get('reason') == 'fixed wrist reverse restored; holding original targets' and
          end['phase'] == held['phase'] == 'support_restored' and not end['reason'] and
          q == held['goals'] == held['raw_goals'] == end['raw_goals'] and
          end['moves'] == held['moves'] > 0, '缺少固定腕测试撤回回执')
    commands, acknowledgements = [], []
    for frame in frames:
        goal = frame['goals']
        feedback = frame['feedback']
        io = frame.get('motion_io') or {}
        guard(frame['seq'] == held['seq'] and frame['pid'] == held['pid'] and
              frame['phase'] in ('offload_pair', 'recheck', 'offload_hold', 'support_restored') and
              frame['ids'] == [1, 2, 3, 4, 5] and frame['actual_caps'] == [1000]*5 and
              (frame is stop or frame['torque_on'] == [1]*5 and frame['feedback_valid']) and
              len(feedback) == 5 and all(not f[4] for f in feedback) and goal[::2] == q[::2] and
              q[3] <= goal[3] <= plan['wrist_target'][3] and
              (goal[1] == q[1] or goal[3] == plan['wrist_target'][3] and
               plan['initial_ticks'][1]-38 <= goal[1] < q[1]) and
              all(w[0] in (2, 4) for tag in ('issued', 'confirmed') for w in io.get(tag, [])),
              '固定腕试验中出现其他关节或未知目标')
        commands.append(tuple(goal))
        acknowledgements.append(tuple(f[0] for f in feedback))
    packets = [key for key, _ in groupby(commands)]
    actual = [key for key, _ in groupby(acknowledgements)]
    guard(packets == actual and packets[0] == packets[-1] == tuple(q) and
          len(packets) == end['moves']+1 and min(p[1] for p in packets) < q[1] and
          max(p[3] for p in packets) == plan['wrist_target'][3], '固定腕反向试验或撤回目标未经回读')
    settled = [r for r in frames if r.get('support_stage') == 'fixed_wrist_reverse_restored'
               and r['phase'] == 'offload_pair']
    guard(len(settled) >= 12 and all(r['goals'] == q and r['moves'] == end['moves'] and
          all(f[0] == g and not f[1] and not any(f[4:]) for f, g in zip(r['feedback'], q))
          for r in settled[-12:]), '肩腕撤回后未稳定')


def rise_packets(rise, previous):
    """Reconcile each issued command with the next register scan and final stop."""
    from assist_splice4 import replay_path
    stop = rise[-1]
    splice, = [r for r in rise if r['phase'] == 'assist_splice']
    motion = [r for r in rise if r['phase'] == 'rise']
    guard(motion and stop['phase'] == 'fault_hold' and stop['reason'] == 'stalled raising' and
          stop['goals'] == stop['raw_goals'] == previous['goals'] and
          stop['seq'] == previous['seq'] and stop['moves'] == previous['moves'] and
          splice['goals'] == rise[0]['source']['goals'] and stop['source_seq'] == rise[0]['source']['seq'],
          '父记录不是同一段停滞的抬头轨迹')
    descriptor = previous['assist_path']
    curve = replay_path(descriptor, stop['goals'])
    first = splice['goals']
    guard(splice['path_points'] == descriptor['points'] and splice['path_rates'] == descriptor['rates'] and
          splice['path_width'] == descriptor['width'] and
          splice.get('path_revision') == descriptor.get('revision') and
          splice.get('path_generation') == descriptor.get('generation') and
          curve.sample(splice['path_offset']) == first and first == motion[0]['goals'] and
          0 < splice['path_offset'] < descriptor['start_time'], '原轨迹重接点不符')
    positions = [first]
    pending = []
    for frame in motion:
        io = frame['motion_io']
        old = positions[-1]
        feedback = frame['feedback']
        goal = frame['goals']
        issued = io.get('issued') or []
        guard(frame['ids'] == [1, 2, 3, 4, 5] and frame['torque_on'] == [1]*5 and
              frame['feedback_valid'] and frame['seq'] == previous['seq'] and
              io['confirmed'] == pending and io['feedback_goals'] == old == [f[0] for f in feedback] and
              all(not f[4] for f in feedback) and curve.sample(frame['assisted_curve_time']) == goal and
              not frame.get('elbow_breakaway'), '抬头位置包与舵机回读不匹配')
        changes = [(i, b) for i, (a, b) in enumerate(zip(old, goal), 1) if b != a]
        guard([(i, p) for i, p, speed in issued] == changes and
              all(i in (2, 3, 4) and 0 < old[i-1]-p <= 2 for i, p in changes),
              '最后一段抬头含有未核准的回退方向')
        if changes:
            positions.append(goal)
        guard(frame['moves'] == len(positions)-1, '抬头写包计数不符')
        pending = issued
    waiting = [r for r in motion if r.get('elbow_wait') == stop['reason']]
    guard(not pending and positions[-1] == stop['goals'] and
          0 < len(positions)-1 == stop['moves'] and 8 <= first[2]-stop['goals'][2] <= 16 and
          waiting and waiting[-1]['at']-waiting[0]['at'] >= 2 and
          all(r['goals'] == stop['goals'] and abs(r['ticks'][2]-stop['ticks'][2]) <= 2 for r in waiting),
          '原位置包尚未持续确认停滞')
    rewound = dict(descriptor, start_time=splice['path_offset'], anchor_goals=first)
    replay_path(rewound, first)
    return positions[::-1], rewound, motion[0], waiting


def build(h, rows, origin, directory, path, data, *, previous=None, source=None):
    """Run after owner and claim verification. The result still requires fresh same-fd checks."""
    from rise_entry4 import display_hold, preflight_evidence, verify_archive
    from scene4 import valid_joint_temperatures
    if previous is None or source is None:
        return preflight_evidence(h, rows, origin, directory, path, data, after_pair=True, assist_shoulder=True)
    guard(previous.get('assist_fixed_wrist_reverse') and
          previous['goals'][2] in previous.get('fixed_wrist_stops', []) and
          source['seq'] == h['seq'] and source['pid'] == h['pid'] and
          source['session'] == h['session'] == h['cold_origin'] and
          path.name == source['artifact'] and hashlib.sha256(data).hexdigest() == source['sha256'] and
          rows[0]['source'] == origin and all(origin[k] == previous[k] for k in
          ('seq', 'sha256', 'goals', 'start_goals', 'moves', 'ticks')) and
          source['parent_seq'] == origin['seq'] and source['parent_sha256'] == origin['sha256'],
          '当前持位与固定腕来源不符')
    check_wrist_return(rows, h, previous['assist_fixed_wrist_reverse'])
    verify_archive(previous, directory)
    rise = [json.loads(l) for l in (directory/previous['artifact']).read_bytes().splitlines()]
    packets, descriptor, anchor, waiting = rise_packets(rise, previous)
    end = rows[-1]
    q, p, effort = h['goals'], h['ticks'], h['load']
    guard(h['locked'] == h['torque_on'] == [1]*5 and valid_joint_temperatures(h['temps'], True, support_only=True)
          and len(h['volts']) == 5 and all(5 <= v <= 5.9 for v in h['volts']) and
          len(effort) == 5 and effort == [f[2] & 1023 for f in h['feedback']] and
          all(0 <= v < limit for v, limit in zip(effort, (156, 265, 485, 245, 145))) and
          all(abs(a-b) <= 2 for a, b in zip(end['ticks'], p)) and
          all(abs(a-b) <= 16 for a, b in zip(end['load'], effort)) and
          q == packets[0] and all(q[k] <= packets[-1][k] <= p[k] for k in (1, 2, 3)),
          '回撤不能缩小当前肩肘腕跟随偏差，或持位读数有变')
    wait = dict(ticks=anchor['ticks'], load=anchor['load'][2], goal=anchor['goals'][2])
    proof = dict(origin=q, packets=packets, ticks=p, load=effort, descriptor=descriptor, wait=wait,
                 stalled_goal=q[2], stalled_seconds=waiting[-1]['at']-waiting[0]['at'],
                 progress_state=dict(anchor=wait['ticks'][2], initial_goal=wait['goal'], initial_load=wait['load'],
                                     goal=wait['goal'], active_seconds=waiting[-1]['at']-waiting[0]['at'], frozen=True))
    # Explicit construction prevents inheriting an already-spent wrist probe or breakaway budget.
    src = {k:source[k] for k in ('kind', 'controller', 'seq', 'owner_seq', 'session', 'owner_session', 'pid',
                                 'moves', 'parent_seq', 'parent_sha256', 'artifact', 'sha256', 'stop_reason',
                                 'stop_phase', 'start_goals')}
    src.update(goals=q, ticks=p, trigger_ticks=end['ticks'], assist_elbow=True, assist_next=True,
               stall_load=effort[2], elbow_supply_review=True, fixed_wrist_stops=previous['fixed_wrist_stops'],
               pair_handoff_review=dict(seq=h['seq'], goals=q), support_rebalance=proof)
    display_hold(h, src)
    return src
