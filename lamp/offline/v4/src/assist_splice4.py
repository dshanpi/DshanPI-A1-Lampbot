"""Carry the measured shoulder/wrist support into the rest of the taught lift."""
from lamp_arm import clamp,guard
from math import ceil,isfinite
import time
from powerwatch4 import independent,sample
from rise_resume4 import ReviewedRiseArm,locate_curve,run_rise_path,verify_rise_hold
from scene4 import cold_lift_points,elbow_relief_confirmed,health,valid_joint_temperatures
from trajectory4 import Curve,HIGH,LOOK,diff,ramp


class AssistedArm(ReviewedRiseArm):
    elbow_support_reviewed=True

    def __init__(self,fd,frame,check,*,support_only=False):
        self.elbow_support_only=support_only
        self.support_goals=frame['raw_goals'][:]
        super().__init__(fd,frame,check)

    def step(self,dest,amount,caps):
        if self.elbow_support_only:
            guard(len(dest)==5 and all(dest[k]==self.goal[k]==self.support_goals[k] for k in (0,2,4)),
                  'warm support may command only shoulder and pitch wrist')
        return super().step(dest,amount,caps)


def confirm_active_temperature(arm,before,effort,check,publish,*,allow_plateau=False,previously_waited=False):
    """Stay on one held packet until full and independent elbow scans agree."""
    start=time.monotonic()
    clean=0
    warming=0
    hot=0
    initial=None
    while True:
        check()
        h=sample(arm.fd)
        check()
        short=independent(arm.fd,3)
        check()
        guard(len(short)==3 and all(len(r)==4 and 5<=r[0]<=5.9 and 0<r[1]<50 and r[2:]==[0,0]
                                    for r in short),'elbow thermal confirmation status')
        temperatures=[h['temps'][2]]+[r[1] for r in short]
        stable=max(temperatures)-min(temperatures)<=1
        guard(h['goals']==h['raw_goals']==arm.goal and h['locked']==h['torque_on']==[1]*5 and
              h['actual_caps']==[1000]*5 and all(r[0]==g and not r[1] and not any(r[4:])
              for r,g in zip(h['feedback'],arm.goal)) and valid_joint_temperatures(h['temps'],True,True)
              and elbow_relief_confirmed(before[2]-h['ticks'][2],h['ticks'][2]-arm.goal[2],
                                         effort-h['load'][2],h['load'][2]),'supported hold changed during cooling')
        lows=[k for k,v in enumerate(h['volts'],1) if v<5.]
        guard(max(h['volts'])<=5.9 and len(lows)<=1,'supply during elbow thermal confirmation')
        if lows:
            axis=lows[0]
            guard(axis in (4,5) and h['volts'][axis-1]>=(4.1 if axis==5 else 4.5),'supply during elbow cooling')
            replies=independent(arm.fd,axis)
            check()
            h['wrist_review']=dict(axis=axis,short=replies)
            if (axis==5 and len(replies)==3 and sum(v<5 for v,_,_,_ in replies)==1 and
                    all(4.1<=v<=5.9 and 0<temp<38 and not alarm and not moving
                        for v,temp,alarm,moving in replies)):
                replies=independent(arm.fd,axis)
                check()
                h['wrist_review']['extra']=replies
            guard(len(replies)==3 and all(5<=v<=5.9 and 0<temp<38 and not alarm and not moving
                  for v,temp,alarm,moving in replies),'unconfirmed wrist during elbow cooling')
        if initial is None and stable:initial=max(temperatures)
        warming=warming+1 if stable and initial is not None and min(temperatures)>=initial+2 else 0
        clean=clean+1 if stable and max(temperatures)<47 and not lows else 0
        hot=hot+1 if stable and min(temperatures)>=47 and not lows else 0
        publish(dict(h,elbow_short_review=short,cool_rounds=clean,look_reached=False),'assist_cooling')
        guard(warming<3,'elbow continues warming during supported hold')
        expired=time.monotonic()-start>=120.
        plateau=allow_plateau and hot>=3 and not warming and (previously_waited or expired)
        if clean>=3 or plateau:
            arm.pos=h['ticks'][:]
            arm.check_entry(h)
            arm.last=time.monotonic()
            arm.elbow_support_only=plateau
            health(arm)
            return not plateau
        guard(not expired,'elbow thermal hold did not cool')
        time.sleep(.24 if max(temperatures)<47 else 1.)


def late_support_applicable(descriptor,held,measured,load):
    """A settled, loaded shoulder is resisting the late return of its support."""
    if (descriptor.get('revision') or descriptor.get('anchor_goals')!=held or
        len(held)!=5 or len(measured)!=5 or len(load)!=5):
        return False
    points=descriptor['points']
    return (len(points)>=3 and points[-1]==HIGH and
            held[2]-points[-2][2]>=140 and points[-2][2]==2140 and held[2]<2400 and
            1650<=held[1]<points[0][1]<=1744 and 18<=measured[1]-held[1]<=32 and
            min(points[0][1],measured[1]-4)-held[1]>=12 and 144<=load[1]<265 and
            2850<=held[3]<=3171 and abs(measured[3]-held[3])<=16 and
            -2<=measured[2]-held[2]<=46 and load[2]<400)


def late_support_path(descriptor,held,measured):
    """Keep the measured shoulder support while the elbow gets a real head start."""
    old=replay_path(descriptor,held)
    shoulder=min(old.points[0][1],measured[1]-4)
    bottom=old.points[-2]
    # Allow for the normal loaded offset between goal and encoder. The owner
    # also checks actual elbow displacement before withdrawing the support.
    lead=min(held[2]-32,measured[2]-38-60)
    guard(held[2]-bottom[2]>=140 and held[1]+12<=shoulder<=1744 and
          bottom[2]+48<=lead<=held[2]-32 and bottom[1]<shoulder and bottom[3]<held[3],
          'insufficient measured support or remaining elbow travel')
    first=held[:]
    first[1],first[2]=shoulder,held[2]-18
    supported=first[:]
    supported[2]=lead
    points=[(first,30),(supported,34)]
    # The earlier curve had only the loaded look waypoint left. Rejoining
    # it in one line pulled back the shoulder immediately. Spread the return
    # over the remaining elbow travel. Start with a shallow return gradient.
    for u in (.22,.53,.80,1.):
        q=[round(a+(b-a)*u) for a,b in zip(supported,bottom)]
        for k in (1,3):
            q[k]=round(supported[k]+(bottom[k]-supported[k])*ramp(u))
        points.append((q,34))
    points.append((HIGH[:],old.rates[-1]))
    path=Curve(held,points,old.plan_width)
    path.rates=[rate for _,rate in points]
    path.plan_width=old.plan_width
    path.delayed_support=True
    path.support_elbow_origin=measured[2]
    return path


def spliced_path(source,assisted_goal):
    held=source['goals']
    parent=source.get('assist_path')
    if parent:
        pts,rates=parent['points'],parent['rates']
        guard(len(pts)==len(rates)+1 and len(rates)>0 and pts[-1]==HIGH,'invalid assisted path record')
        taught=list(zip(pts[1:],rates))
        original=Curve(pts[0],taught,parent['width'])
        at=parent['start_time']
        guard(isfinite(at) and 0<=at<original.duration,'invalid assisted path time')
        anchor=original.sample(at)
        archived=parent.get('anchor_goals',source.get('assist_path_goals',
                            anchor if source.get('assist_cooling_sweep') else held))
        guard(anchor==archived,
              'assisted curve time disagrees with held targets')
        prior=anchor
    else:
        prior=source.get('original_curve_goals',held)
        original,at=locate_curve(dict(source,goals=prior))
        taught=cold_lift_points(source['start_goals'],True)
    guard(len(held)==len(assisted_goal)==5 and all(prior[k]==held[k]==assisted_goal[k] for k in (0,2,4)),
          'elbow, base or roll changed during shoulder/wrist assist')
    guard(original.points[1:]==[q for q,_ in taught],'taught rise knots changed')
    remaining=[(q,rate) for knot,(q,rate) in zip(original.knots[1:],taught) if knot>at]
    guard(remaining and remaining[-1][0]==HIGH,'taught look endpoint missing')
    travel=prior[2]-min(q[2] for q,_ in remaining)
    guard(travel>0,'no remaining inward elbow travel')
    points=[]
    for q,rate in remaining:
        # Avoid a tiny startup segment left over from a partially completed
        # corner. The continuous curve starts directly at the held packet.
        if not points and q!=HIGH and prior[2]-q[2]<rate*original.width:
            continue
        progress=(prior[2]-q[2])/travel
        # Preserve the support that freed the elbow for the first quarter of
        # its remaining inward stroke, then unwind it into the taught angles.
        # The final yaw adjustment follows the minimum elbow waypoint.
        # A loaded stop on an already supported lift requires preserving the
        # newly measured support through the middle of the remaining stroke.
        fraction=.5 if parent else .25
        retained=0. if q==HIGH else 1.-ramp((progress-fraction)/(1.-fraction))
        target=q[:]
        for k in (1,3):
            base=q[k] if parent else prior[k]
            adjusted=q[k]+round(retained*(assisted_goal[k]-base))
            target[k]=clamp(adjusted,min(q[k],assisted_goal[k]),max(q[k],assisted_goal[k]))
        if parent and assisted_goal[3]>=2700 and target[3]>2700:
            # Taught LOOK has a measured 13-count wrist deflection under load.
            # Make room for that gradual change as the elbow opens, so the
            # pitch encoder stays within the actually demonstrated wide wrist.
            reserve=ceil(progress*(LOOK[3]-HIGH[3]))
            target[3]=max(2700,target[3]-reserve)
        points.append((target,rate))
    path=Curve(assisted_goal,points,original.width)
    path.rates=[rate for _,rate in points]
    path.plan_width=original.width
    return path


def splice_descriptor(previous,splice_goal,at):
    direct=previous.get('assist_direct_path')
    if direct:
        path=replay_path(direct,splice_goal)
        guard(direct['start_time']<=at<path.duration,'invalid resumed curve time')
    else:path=spliced_path(previous,splice_goal)
    description=dict(points=path.points,rates=path.rates,width=path.plan_width,
                     start_time=at,anchor_goals=path.sample(at))
    if direct and direct.get('revision'):
        description.update(revision=direct['revision'],generation=direct['generation'])
    return path,description


def select_late_support(source,h):
    d=source.get('assist_direct_path')
    if not d or 'revision' in d or not source.get('assist_wait_receipt'):
        return source
    q,p,L=h['goals'],h['ticks'],h['load']
    if not late_support_applicable(d,q,p,L):
        return source
    path=late_support_path(d,q,p)
    generation=dict(parent=d,held=q[:],measured=p[:],load=L[:],wait=source['assist_wait_receipt'])
    new=dict(points=path.points,rates=path.rates,width=path.plan_width,start_time=0.,
             anchor_goals=q[:],revision='late_support_v1',generation=generation)
    return dict(source,assist_direct_path=new)


def replay_path(descriptor,held):
    pts,rates,width=descriptor['points'],descriptor['rates'],descriptor['width']
    guard(len(pts)==len(rates)+1 and len(rates)>0 and pts[-1]==HIGH,'invalid resumed path')
    path=Curve(pts[0],list(zip(pts[1:],rates)),width)
    at=descriptor['start_time']
    revision=descriptor.get('revision')
    guard(revision in (None,'late_support_v1') and isfinite(at) and (at>0 or at==0 and revision is not None)
          and at<path.duration and path.sample(at)==descriptor['anchor_goals']==held,
          'resumed curve time disagrees with held targets')
    if revision:
        proof=descriptor['generation']
        guard(proof['held']==pts[0] and late_support_applicable(proof['parent'],pts[0],proof['measured'],proof['load'])
              and proof['wait']['ticks'][2]-proof['measured'][2]>=8 and
              proof['wait']['load']-proof['load'][2]>=60,'unverified delayed support revision')
        planned=late_support_path(proof['parent'],pts[0],proof['measured'])
        guard(planned.points==pts and planned.rates==rates and planned.plan_width==width,'delayed support curve changed')
        path.delayed_support=True
        path.support_elbow_origin=proof['measured'][2]
    path.rates=rates[:]
    path.plan_width=width
    return path


def publish_path(publish,arm,source,path,offset=0.):
    descriptor=source.get('assist_direct_path') or {}
    revision=dict(path_revision=descriptor['revision'],path_generation=descriptor['generation']) if descriptor.get('revision') else {}
    publish(dict(ticks=arm.pos[:],goals=arm.goal[:],load=arm.current_load[:],
                 torque_on=arm.torque[:5],actual_caps=arm.active_caps[:],
                 source_seq=source['seq'],path_points=path.points,path_rates=path.rates,
                 path_width=path.plan_width,path_offset=offset,look_reached=False,
                 volts=arm.volts[:],temps=arm.temp[:],feedback=arm.feedback,**revision),'assist_splice')


def wait_at_relaxed_support(fd,check,publish,relaxed,*,clock=time):
    """Keep the returned packet while motor temperature responds to less preload."""
    from support_rebalance4 import read_frame
    q=relaxed['raw_goals']
    start=clock.monotonic()
    clean=0
    while True:
        check()
        frame=read_frame(fd,check,publish,q,independent_axes=(3,),active=False)
        guard(all(abs(p-r)<=limit for p,r,limit in zip(frame['ticks'],relaxed['ticks'],(3,4,10,5,3)))
              and frame['ticks'][2]<=relaxed['ticks'][2]+2 and frame['load'][2]<=relaxed['load'][2]+24,
              '退回承重包后实位或负载变化，保持扭矩')
        # Independent and full reads must agree before resuming a loaded stroke.
        short=frame['independent_support'][3][-1]
        cool=(len(short)==3 and all(len(r)==4 and 5<=r[0]<=5.9 and 0<r[1]<47
               and abs(r[1]-frame['temps'][2])<=1 and r[2:]==[0,0] for r in short)
               and 0<frame['temps'][2]<47 and min(frame['volts'])>=5)
        clean=clean+1 if cool else 0
        duration=clock.monotonic()-start
        publish(dict(frame,elbow_short_review=short,cool_rounds=clean,held_seconds=round(duration,2)),
                'rebalance_cooling')
        if clean>=3:return frame
        guard(duration<480,'退回先前承重包后肘温仍未稳定到运动范围，保持当前扭矩')
        clock.sleep(.25 if cool else 1.)


def balanced_rise(fd,check,publish,frame,source):
    from inward_coord4 import run as move_shoulder
    from support_rebalance4 import run as remove_last_preload
    plan=source['support_rebalance']
    balance=source.get('elbow_balance')
    late=source.get('elbow_balance_late') is True
    handoff_goal=source['goals'] if late else plan.get('resume_goals',plan['origin'])
    guard(frame.get('pair_handoff_passed') and frame.get('fresh_wrist4_source')==source['seq'] and
          frame.get('fresh_wrist4_seconds',0)>=4 and frame.get('fresh_wrist4_rounds',0)>=12
          and handoff_goal==frame['raw_goals'] and source.get('assist_next')
          and source.get('assist_support_temperature_verified'),'缺少肩肘腕承重接管的独立复读')
    if balance:
        from elbow_balance4 import run as shift_elbow
        guard(balance['origin']==plan['packets'][-1]
              and plan.get('resume_index')==len(plan['packets'])-1,
              '肩腕撤回的承重包未确认')
        if late:
            from support_rebalance4 import read_frame
            receipt=source['elbow_balance_late_receipt']
            q=balance['origin'][:]
            q[2]=balance['end_goal']
            guard(frame['raw_goals']==receipt['goals']==q and receipt['seq']==source['seq'] and
                  receipt['held_seconds']>=75,'肘部等候期间承重包已改变')
            for _ in range(3):
                relaxed=read_frame(fd,check,publish,q,independent_axes=(2,3,4),active=True)
                guard(4<=relaxed['ticks'][2]-receipt['start_ticks'][2]<=10 and
                      relaxed['load'][2]<=receipt['initial_load'][2]-32 and
                      max(abs(a-b) for a,b in zip(relaxed['ticks'],frame['ticks']))<=2,
                      '原位等待后的实位变化或减载未持续')
                publish(relaxed,'elbow_balance_late')
            shifted=True
            relaxed.update(elbow_balance_shifted=True,elbow_balance_start_ticks=receipt['start_ticks'])
        else:
            guard(balance['origin']==frame['raw_goals'],'肘部减载起点已改变')
            relaxed,shifted=shift_elbow(fd,check,publish,frame,source)
        guard(shifted and relaxed.get('elbow_balance_shifted') is True and
              relaxed['ticks'][2]-relaxed['elbow_balance_start_ticks'][2]>=4 and
              relaxed['raw_goals'][2]==balance['end_goal'],
              '向减小肘部偏差的方向调整后，肘部实位不足以改变肩部受力姿势，保持当前承重目标')
    else:
        relaxed=remove_last_preload(fd,check,publish,frame,source)
        guard(relaxed.get('rebalance_complete') and relaxed['raw_goals']==plan['packets'][-1],
              '未确认退回先前承重包')
    before=wait_at_relaxed_support(fd,check,publish,relaxed)
    if balance:
        guard(before['ticks'][2]-relaxed['elbow_balance_start_ticks'][2]>=4,
              '新的肘部实位在联动前回到了原支点')
        before=dict(before,elbow_balance_shifted=True)
    result=move_shoulder(fd,check,publish,before,source)
    check()
    after=result['frame']
    publish(dict(after,shoulder_followed=result['ok'],coord_reason=result['reason']),'inward_result')
    guard(result['ok'],result['reason'])
    home,adjusted=before['raw_goals'],after['raw_goals']
    guard(home[::2]==adjusted[::2] and before['ticks'][1]-after['ticks'][1]>=3 and
          elbow_relief_confirmed(before['ticks'][2]-after['ticks'][2],after['ticks'][2]-adjusted[2],
                                 before['load'][2]-after['load'][2],after['load'][2]),
          '同一肘部目标下缺少肩部内收和肘部减载的实位反馈')
    descriptor=(balance or plan)['descriptor']
    anchor=descriptor['anchor_goals']
    guard(anchor[::2]==home[::2],'历史肩腕接入点的底座、肘或腕旋转目标不符')
    transition=dict(seq=source['seq'],start_goals=source['start_goals'],goals=anchor,
                    assist_path=descriptor)
    if 'show_after_rise' in source:transition['show_after_rise']=source['show_after_rise']
    replay_path(descriptor,anchor)
    arm=AssistedArm(fd,after,check)
    arm.retain_sensor_scan=True
    confirm_active_temperature(arm,before['ticks'],before['load'][2],check,publish)
    path=spliced_path(transition,adjusted)
    check()
    publish_path(publish,arm,transition,path)
    return run_rise_path(fd,check,publish,transition,arm,path,0.,recovered_stall=True,assisted=True,
                         offload_origin=before['ticks'],unload_reference=before['load'][2])


def watched_shoulder_lift(fd,check,publish,frame,source):
    """Start the taught lift from a measured inward shoulder stroke on the same bus."""
    from support_rebalance4 import read_frame
    from watch_shoulder4 import run as move_shoulder

    outside=source.get('optical_return')
    home=outside['home_goals'] if outside else frame['raw_goals']
    held=outside['outer_goals'] if outside else home
    guard(source.get('watch_shoulder') is True and source.get('assist_next') and
          frame.get('pair_handoff_passed') and frame.get('fresh_wrist4_source')==source['seq'] and
          frame.get('fresh_wrist4_seconds',0)>=4 and frame.get('fresh_wrist4_rounds',0)>=12 and
          frame['raw_goals']==source['goals']==held and home==[2037,1739,2195,3146,2588],
          '肩部实测起点尚未核实')
    descriptor=source['elbow_balance']['descriptor']
    anchor=descriptor['anchor_goals']
    replay_path(descriptor,anchor)
    guard(anchor[::2]==home[::2],'示教轨迹接入点与当前承重目标不符')
    observed=source.get('watch_shoulder_confirmed')
    optical=source.get('watch_shoulder_optical')
    paired=source.get('pitch_assisted_shoulder')
    guard(not outside or optical and not observed,'相机外端缺少编码器出程记录')
    if paired:
        from pitch_assisted_shoulder4 import verify
        guard(not outside and not observed and optical and paired['seq']==source['seq'] and paired['goals']==home and
              source.get('show_after_rise',{}).get('style')=='greet' and
              diff(paired['ticks'],frame['ticks'])<=2,'肩腕联动起点与复归持位不符')
        start=frame['ticks'][:]
        after,receipt=verify(fd,check,publish,frame,source)
        check()
        guard(receipt.get('method')=='pitch_assisted' and receipt.get('verified') is True and
              after['raw_goals']==after['goals']==receipt.get('goals') and after['goals'][::2]==home[::2] and
              len(receipt.get('end_ticks',[]))==5 and diff(after['ticks'],receipt['end_ticks'])<=2 and
              start[1]-after['ticks'][1]>=3,'肩腕减载缺少实位内收或支撑目标回执')
    elif observed or optical:
        evidence=observed or optical
        start=evidence['start']
        after=frame
        inner=outside['start_ticks'] if outside else frame['ticks']
        guard(not (observed and optical) and evidence['goals']==home and start[1]-evidence['end'][1]>=8 and
              abs(inner[1]-evidence['end'][1])<=2 and (not outside or
              all(abs(x-y)<=2 for x,y in zip(frame['ticks'],outside['outward_ticks']))),'原始肩部内收实位发生变化')
        if optical:
            from optical_shoulder4 import verify
            guard(source.get('optical_shoulder') is True and source.get('show_after_rise',{}).get('style')=='greet',
                  '缺少开启相机的现场验证请求')
            after,receipt=verify(fd,check,publish,frame,source)
            check()
            guard(receipt.get('verified') is True,'灯头相机未确认肩部带动上臂，保持扭矩')
            guard(after['raw_goals']==after['goals']==home and len(after['ticks'])==5 and
                  all(abs(a-b)<=2 for a,b in zip(after['ticks'],inner)),
                  '相机试验回程后的关节实际位置变化')
        else:publish(dict(frame,shoulder_followed=True,observed_shoulder=observed),'watch_observed')
    else:
        start=frame['ticks']
        result=move_shoulder(fd,check,publish,frame,source)
        check()
        after=result['frame']
        publish(dict(after,shoulder_followed=result['ok'],watch_result=result['reason']),'watch_result')
        guard(result['ok'],result['reason'])
    q=after['raw_goals']
    if not paired:
        guard(q[:1]+q[2:]==home[:1]+home[2:] and (q==home if observed or optical else q[1]<home[1]),
              '肩部单轴内收期间其他轴目标改变')
    extra=dict(base_anchor=after['ticks'][0]) if optical else {}
    settled=read_frame(fd,check,publish,q,independent_axes=(2,3,4),active=True,**extra)
    guard(start[1]-settled['ticks'][1]>=3 and abs(after['ticks'][1]-settled['ticks'][1])<=2 and
          settled['ticks'][2]<=frame['ticks'][2]+2 and settled['load'][2]<=frame['load'][2]+24 and
          (not paired or abs(settled['ticks'][3]-after['ticks'][3])<=2 and settled['goals']==settled['raw_goals']==q),
          '肩部实际内收或肘部支撑尚未稳定')
    arm=AssistedArm(fd,settled,check)
    arm.retain_sensor_scan=True
    transition=dict(seq=source['seq'],start_goals=source['start_goals'],goals=anchor,assist_path=descriptor)
    if 'show_after_rise' in source:transition['show_after_rise']=source['show_after_rise']
    path=spliced_path(transition,q)
    options={}
    if optical:
        # Enter on the same shoulder/pitch slope as the taught path, holding
        # the loaded elbow through the previously measured shoulder pickup.
        # Blend through this waypoint using the existing five-axis clock.
        first=path.points[1]
        pickup=settled['ticks'][1]-32
        guard((paired or q==home) and first[1]<min(pickup,q[1]) and first[3]<q[3],
              'verified shoulder stroke does not enter the taught path')
        if pickup<q[1]:
            fraction=(pickup-q[1])/(first[1]-q[1])
            lead=q[:]
            lead[1]=pickup
            lead[3]+=round(fraction*(first[3]-q[3]))
            points=[(lead,path.rates[0]),*zip(path.points[1:],path.rates)]
            width=path.plan_width
            path=Curve(q,points,width)
            path.plan_width=width
            path.rates=[rate for _,rate in points]
        options['shoulder_receipt']=receipt
    check()
    publish_path(publish,arm,transition,path)
    return run_rise_path(fd,check,publish,transition,arm,path,0.,assisted=True,**options)


def assist_and_return(fd,check,publish,frame,source):
    from assist_pair4 import offload_pair
    check()
    guard(source.get('assist_elbow') is True and source.get('assist_temperature_verified') is True,
          'missing verified assisted lift request')
    verify_rise_hold(frame,source)
    if source.get('watch_shoulder'):
        return watched_shoulder_lift(fd,check,publish,frame,source)
    if source.get('support_rebalance'):
        return balanced_rise(fd,check,publish,frame,source)
    if source.get('assist_neutral_shoulder'):
        guard(frame.get('pair_handoff_passed') and frame.get('fresh_wrist4_source')==source['seq'] and
              frame.get('fresh_wrist4_rounds',0)>=12 and frame.get('fresh_wrist4_seconds',0)>=4. and
              source.get('assist_next') and source.get('assist_support_temperature_verified') and
              frame.get('shoulder_diagnostic') and not source.get('assist_recovered') and
              not source.get('assist_direct_path'),'缺少本次肩部原位独立复读和配置记录')
    if source.get('assist_fixed_wrist_reverse'):
        guard(frame.get('pair_handoff_passed') and frame.get('fresh_wrist4_source')==source['seq'] and
              frame.get('fresh_wrist4_rounds',0)>=12 and frame.get('fresh_wrist4_seconds',0)>=4. and
              source.get('assist_next') and source.get('assist_support_temperature_verified') and
              not source.get('assist_recovered') and not source.get('assist_direct_path'),
              '固定腕支撑缺少本次原位独立复核')
    if source.get('restored_wait'):
        guard(frame.get('pair_handoff_passed') and frame.get('fresh_wrist4_source')==source['seq'] and
              frame.get('fresh_wrist4_rounds',0)>=12 and frame.get('fresh_wrist4_seconds',0)>=4. and
              source.get('assist_direct_path') and source.get('assist_wait_receipt') and
              not source.get('assist_pair_return') and not source.get('assist_next') and not frame.get('support_retrace_only'),
              '撤回后的原位追近尚未完成本次独立复测')
    if source.get('assist_pair_return'):
        guard(frame.get('pair_handoff_passed') and frame.get('fresh_wrist4_source')==source['seq'] and
              frame.get('fresh_wrist4_rounds',0)>=12 and frame.get('fresh_wrist4_seconds',0)>=4. and
              source.get('assist_next') and not source.get('assist_curve_pair'),
              '缺少本次肩腕已执行目标包及2、4、5号独立接管复核')
        if frame.get('support_retrace_only'):
            source=dict(source,assist_pair_return=dict(source['assist_pair_return'],allow_breakaway=False,restore_only=True))
    if source.get('fresh_wrist4_review'):
        guard(frame.get('fresh_wrist4_source')==source['seq'] and frame.get('fresh_wrist4_seconds',0)>=8. and
              frame.get('fresh_wrist4_rounds',0)>=24 and source.get('assist_direct_path') and not source.get('assist_next'),
              '缺少本次连续8秒的新腕部复核')
    if source.get('assist_direct_path'):
        guard(not source.get('assist_next') and not source.get('assist_cooling_sweep') and
              not source.get('assist_support_temperature_verified'),'active rise cannot inherit warm support scope')
        descriptor=source['assist_direct_path']
        path=replay_path(descriptor,frame['raw_goals'])
        if descriptor.get('revision') and descriptor['start_time']==0.:
            guard(late_support_applicable(descriptor['generation']['parent'],frame['raw_goals'],
                                         frame['ticks'],frame['load']),'late shoulder support changed at handoff')
        arm=AssistedArm(fd,frame,check)
        arm.retain_sensor_scan=True
        health(arm)
        credit=source['assist_elbow_credit']
        guard(credit[2]-arm.pos[2]>=8 and arm.goal==source['goals'],'prior elbow progress changed')
        check()
        at=descriptor['start_time']
        publish_path(publish,arm,source,path,at)
        return run_rise_path(fd,check,publish,source,arm,path,at,
                             recovered_stall=True,assisted=True,offload_origin=credit,
                             unload_reference=None if source.get('assist_exhausted_window') else
                             (source.get('assist_wait_receipt') or {}).get('load'))
    cooling=source.get('assist_cooling_sweep') is True
    archived=None if source.get('assist_next') or cooling else source.get('assist_recovered')
    scoped=archived is None and source.get('assist_support_temperature_verified') is True
    arm=AssistedArm(fd,frame,check,support_only=scoped)
    arm.retain_sensor_scan=True
    if cooling:
        guard(scoped and source.get('assist_cooling_origin'),'unverified supported cooling hold')
        relieved=dict(source['assist_cooling_origin'],goals=arm.goal[:],origin=source['goals'],
                      ticks=arm.pos[:],load=arm.current_load[:])
    elif archived is None:
        relieved=offload_pair(arm,check,publish,source)
        guard(relieved['ticks']==arm.pos and relieved['load']==arm.current_load,
              'offload result changed before splice')
    else:
        # The entry worker has just repeated its ID, hold and load checks on
        # this fd. An archived successful offload needs no second probe.
        relieved=archived
    check()
    health(arm)
    origin=source['assist_cooling_origin'] if cooling else (None if source.get('assist_next') else (archived or source.get('assist_forward')))
    before=origin['initial_ticks'] if origin else source['ticks']
    effort=origin['initial_load'][2] if origin else source['stall_load']
    guard(relieved['initial_ticks'][2]==before[2] and relieved['initial_load'][2]==effort and
          relieved['origin']==source['goals'] and relieved['goals']==arm.goal and
          elbow_relief_confirmed(before[2]-arm.pos[2],arm.pos[2]-arm.goal[2],
                                 effort-arm.current_load[2],arm.current_load[2]),
          'assisted elbow did not close the measured gap and unload')
    guard(all(not r[1] and not any(r[4:]) and r[0]==q for r,q in zip(arm.feedback,arm.goal)),
          'assisted joints still moving')
    if arm.elbow_support_only:
        cold=confirm_active_temperature(arm,before,effort,check,publish,
                                        allow_plateau=not source.get('assist_pair_return') and
                                        not (source.get('assist_neutral_shoulder') or source.get('assist_fixed_wrist_reverse')),
                                        previously_waited=cooling)
        if not cold:
            from assist_pair4 import can_deepen_cooling,deepen_cooling_support
            guard(can_deepen_cooling(arm,source,relieved),'elbow thermal hold did not cool')
            check()
            deeper=deepen_cooling_support(arm,check,publish,source,relieved)
            check()
            guard(deeper['goals']==arm.goal and deeper['ticks']==arm.pos and deeper['load']==arm.current_load
                  and all(arm.goal[k]==source['goals'][k] for k in (0,2,4)),
                  'unconfirmed deeper shoulder/wrist support')
            confirm_active_temperature(arm,before,effort,check,publish)
    path=spliced_path(source,arm.goal)
    check()
    publish_path(publish,arm,source,path)
    return run_rise_path(fd,check,publish,source,arm,path,0.,recovered_stall=True,assisted=True,
                         offload_origin=before,unload_reference=effort)
