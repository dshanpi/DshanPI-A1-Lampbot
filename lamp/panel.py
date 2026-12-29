#!/usr/bin/python3
from moods import LABELS, DUR, CAM, MEET_PHASES
from link4 import STYLES,elbow_status,needs_cold_owner,reason as show4_reason
import ast,sys,gi,socket,subprocess,json,time,threading
from pathlib import Path
gi.require_version('Gtk','3.0')
gi.require_version('Gdk','3.0')
from gi.repository import Gdk,Gtk,GLib,GdkPixbuf
root=Path('/home/baiwen/a1-lamp')
def launch(*args):
    def task():
        proc=subprocess.run(args,capture_output=True,text=True)
        if proc.returncode:
            message=(proc.stderr or proc.stdout or '请检查台灯服务')[-180:]
            GLib.idle_add(problem,message)
    threading.Thread(target=task,daemon=True).start()
def problem(message):
    dlg=Gtk.MessageDialog(transient_for=w,modal=True,message_type=Gtk.MessageType.WARNING,buttons=Gtk.ButtonsType.OK,text='操作未完成')
    dlg.format_secondary_text(message)
    dlg.run()
    dlg.destroy()
    return False
def run(*args):
    if args[0] in ('show4','center','left','right','demo','home','smart','look','follow','read','standby'):
        dlg=Gtk.MessageDialog(transient_for=w,modal=True,message_type=Gtk.MessageType.QUESTION,buttons=Gtk.ButtonsType.OK_CANCEL,text='确认底座固定，机械臂上下左右的路径已清空？')
        if args[0]=='show4':
            prefix='请在场观察。通电初始状态须与标定折叠位一致，静止复查约一分钟后才会起身。' if '--cold-start' in args else '将先折叠并起身。' if '--fold-first' in args else ''
            dlg.format_secondary_text(prefix+'灯臂将抬头、左右寻找并跟随人体，完成后回桌。确认整个范围已清空，有足够的线束余量。')
        elif args[0]=='smart':dlg.format_secondary_text('灯头会抬起、左右看，看到人后点头致意，然后低头常亮。保持距离，关灯后仍会保留扭矩。')
        else:dlg.format_secondary_text('按示教位置低速展开，未知姿势会停止。跟随范围为左 75° 到右 90°。保持距离。正常关灯和待机保留支撑，断电或硬件保护仍可能回落。')
        ok=dlg.run()==Gtk.ResponseType.OK
        dlg.destroy()
        if not ok:return
    launch(str(root/'deskctl'),*args)
w=Gtk.Window(title='智能台灯') if '--snapshot' not in sys.argv else Gtk.OffscreenWindow()
w.set_resizable(False)
w.set_position(Gtk.WindowPosition.CENTER)
w.connect('destroy',Gtk.main_quit)
css=Gtk.CssProvider()
css.load_from_data("""
window.lamp { background: #f6f5ef; }
.lamp label { color: #233f37; font-family: "Noto Sans CJK SC",sans-serif; font-size: 14px; }
.lamp label.caption { font-size: 13px; color: #586b63; }
.lamp label.heading { font-size: 19px; font-weight: bold; }
.lamp label.state { font-size: 26px; font-weight: bold; }
.lamp .hero { background: #183f37; border-radius: 17px; padding: 13px 22px; }
.lamp .hero label { color: #fffaf0; }
.lamp .hero label.caption { color: #c5e2d6; }
.lamp .hero label.tag { color: #ffd391; font-size: 13px; font-weight: bold; }
.lamp button { background-image:none; background-color: #ffffff; border:1px solid #d4ded5; border-radius: 10px; padding: 7px 12px; box-shadow:none; text-shadow:none; }
.lamp button:hover { background-color: #e4ebe5; }
.lamp button.primary { background-color:#ffd08a; border-color:#e7b871; }
.lamp button.primary:hover { background-color:#ffbc5c; }
.lamp button.primary label { font-weight:bold; color:#452f16; }
.lamp progressbar trough { background:#e6ece6; border:none; min-height:4px; border-radius:3px; }
.lamp progressbar progress { background:#347563; min-height:4px; border-radius:3px; }
.lamp button.hold { background-color:#f6f5ef; border-color:#b9c8bc; }
.lamp button:disabled label { color:#a5b2aa; }
.lamp scale trough { background-color:#dbe2da; min-height: 7px; border: none; }
.lamp scale trough highlight { background-color:#2a715c; border:none; }
.lamp scale slider { background:#ffffff; border:2px solid #2a715c; box-shadow:none; }
.lamp .controls { background:#ffffff; border-radius:14px; padding:12px 18px; }
.lamp label.warn { color:#a33718; font-weight:bold; }
""".encode())
Gtk.StyleContext.add_provider_for_screen(Gdk.Screen.get_default(),css,Gtk.STYLE_PROVIDER_PRIORITY_APPLICATION)
def style(widget,name):
    widget.get_style_context().add_class(name)
    return widget
def box(parent,vertical=False,gap=10):
    b=Gtk.Box(orientation=Gtk.Orientation.VERTICAL if vertical else Gtk.Orientation.HORIZONTAL,spacing=gap)
    parent.add(b)
    return b
def caption(parent,text='',kind='caption',expand=False):
    lab=style(Gtk.Label(label=text,xalign=0),kind)
    lab.set_hexpand(expand)
    parent.add(lab)
    return lab
buttons={}
def button(bar,key,text,kind='normal'):
    b=style(Gtk.Button(label=text),kind)
    def clicked(_):
        if key=='smart' and b.get_label()=='原位问好':run('hello')
        elif key in ('long','smart'):
            cold=needs_cold_owner(read('scene-state'),time.time())
            extra=['--cold-start'] if cold else ['--fold-first'] if first_fold.get_active() else []
            run('show4','--style',motion_style.get_active_id(),'--follow-seconds','60' if key=='long' else '12',*extra)
        elif key=='save-light':
            run('save-light')
        else:run(key)
    b.connect('clicked',clicked)
    bar.add(b)
    buttons[key]=b
def row(parent,pairs):
    bar=box(parent)
    bar.set_homogeneous(True)
    for item in pairs:button(bar,*item)
style(w,'lamp')
v=box(w,True,14)
v.set_border_width(26)
v.set_size_request(600,-1)
top=box(v)
caption(top,'智能台灯','heading',True)
library=style(Gtk.Button(label='灯光场景'),'normal')
top.add(library)
studio=style(Gtk.Button(label='动作预览'),'normal')
top.add(studio)
def show_studio(_):
    from studio4 import show
    show(w,root)
studio.connect('clicked',show_studio)
def show_library(_):
    dlg=Gtk.Dialog(title='灯光场景',transient_for=w,modal=True)
    body=box(dlg.get_content_area(),True,10)
    body.set_border_width(20)
    body.set_size_request(510,-1)
    caption(body,'选一个场景','heading')
    caption(body,'只调节灯光，机械臂保持原位。点击「恢复常亮」可随时结束。')
    def pair(keys):
        line=box(body)
        line.set_homogeneous(True)
        for key in keys:
            button(line,key,LABELS[key])
            buttons[key].connect('clicked',lambda *_:dlg.response(Gtk.ResponseType.CLOSE))
    caption(body,'日常照明    ·    随昼夜变光使用北京时间')
    pair(('book','screen','moon','daylight'))
    pair(('sunrise',))
    caption(body,'小表情    ·    约 4 到 6 秒后回到常亮')
    pair(('stretch','curious','cheer','nap'))
    caption(body,'放松    ·    呼吸 1 分钟，或工作 20 分钟后柔光提醒 20 秒')
    pair(('breathe','resteyes'))
    caption(body,'互动    ·    开本机镜头 60 秒，见人或举手时灯光回应')
    pair(('meet','arrival','company'))
    dlg.add_button('关闭',Gtk.ResponseType.CLOSE)
    dlg.show_all()
    dlg.run()
    dlg.destroy()
library.connect('clicked',show_library)
button(top,'pause','停止动作','hold')
button(top,'off','关灯')
hero=style(box(v,False,20),'hero')
drawing=Gtk.DrawingArea()
drawing.set_size_request(130,116)
hero.add(drawing)
visual=(False,False)
def paint(_,cr):
    on,up=visual
    cr.set_line_cap(1)
    cr.set_line_width(6)
    cr.set_source_rgb(.75,.86,.79)
    cr.move_to(26,99);cr.line_to(12,57);cr.line_to(63,23);cr.stroke()
    cr.set_source_rgb(1,.85,.60)
    cr.arc(12,57,6,0,6.29);cr.fill()
    cr.move_to(7,101);cr.line_to(46,101);cr.stroke()
    cr.save()
    cr.translate(66,24);cr.rotate(-.99 if up else -.37)
    if on:
        cr.set_source_rgba(1,.82,.52,.17)
        cr.move_to(-18,24);cr.line_to(18,24);cr.line_to(45,87);cr.line_to(-38,76);cr.fill()
        cr.set_source_rgb(1,.94,.72)
        cr.arc(0,23,11,0,6.29);cr.fill()
    cr.set_source_rgb(*((1,.79,.49) if on else (.59,.71,.66)))
    cr.move_to(-12,-5);cr.line_to(12,-5);cr.line_to(24,23);cr.line_to(-24,23);cr.fill()
    cr.set_source_rgb(.1,.24,.2)
    for x in (-6,6):
        if on:cr.arc(x,10,2,0,6.29);cr.fill()
        else:
            cr.set_line_width(2);cr.move_to(x-2,12);cr.line_to(x+2,12);cr.stroke()
    cr.restore()
drawing.connect('draw',paint)
info=box(hero,True,5)
info.set_valign(Gtk.Align.CENTER)
tag=caption(info,'','tag')
title=caption(info,'','state')
label=caption(info)
row(v,[('smart','睡醒问好','primary'),('read','直接照明'),('on','原位常亮')])
ctrl=style(box(v,True,6),'controls')
line=box(ctrl)
caption(line,'亮度','normal',True)
percent=caption(line,'','normal')
combo=Gtk.ComboBoxText()
colors={'warm':'暖白','white':'自然白','cool':'冷白','night':'夜灯'}
for key,name in colors.items():combo.append(key,name)
line.add(combo)
slider=Gtk.Scale.new_with_range(Gtk.Orientation.HORIZONTAL,1,35,1)
slider.set_draw_value(False)
slider.set_hexpand(True)
ctrl.add(slider)
pending=0
syncing=False
last_edit=0
def slide(s):
    global pending,last_edit
    percent.set_text(str(int(s.get_value()))+' %')
    if syncing:return
    last_edit=time.monotonic()
    if pending:GLib.source_remove(pending)
    def commit():
        global pending,last_edit
        pending=0
        last_edit=time.monotonic()
        run('set','-b',str(int(s.get_value())))
        return False
    pending=GLib.timeout_add(180,commit)
def tint(c):
    global last_edit
    if not syncing:
        last_edit=time.monotonic()
        run('set','-c',c.get_active_id())
slider.connect('value-changed',slide)
combo.connect('changed',tint)
daily=style(box(v,True,8),'controls')
daily_line=box(daily)
caption(daily_line,'日常灯光','normal',True)
timer_label=caption(daily_line)
row(daily,[('focus','专注 25 分'),('sunset','渐暗 30 分'),('normal','恢复常亮')])
progress=Gtk.ProgressBar()
daily.add(progress)
progress.set_no_show_all(True)
favline=box(daily,False,6)
fav=caption(favline,'','caption',True)
button(favline,'save-light','收藏当前')
button(favline,'favorite','使用收藏','hold')
row(v,[('center','跟随中心'),('long','跟随 60 秒'),('home','回归位置')])
note=caption(v,'')
note.set_max_width_chars(44)
note.set_line_wrap(True)
exp=Gtk.Expander(label='更多控制与设备状态')
v.add(exp)
extra=box(exp,True,9)
extra.set_margin_top(8)
row(extra,[('follow','持续跟随'),('look','抬头找人'),('standby','归位待机'),('demo','单次演示')])
row(extra,[('auto','人体感应'),('left','左转 2°'),('right','右转 2°')])
motion_bar=box(extra)
caption(motion_bar,'五轴问好动作','caption',True)
motion_style=Gtk.ComboBoxText()
for key,name in zip(STYLES,['双点头','歪头','侧耳听','害羞','赞同','摇头','雀跃','挥别']):motion_style.append(key,name)
motion_style.set_active(0)
motion_bar.add(motion_style)
first_fold=Gtk.CheckButton(label='先折叠再起身')
motion_bar.add(first_fold)
headlabel=caption(extra)
preview=Gtk.CheckButton(label='查看本机画面（仅镜头开启时）')
extra.add(preview)
pic=Gtk.Image()
extra.add(pic)
pic.set_no_show_all(True)
busy=False
def show(b):
    global busy
    busy=False
    if b and preview.get_active():
        loader=GdkPixbuf.PixbufLoader.new_with_type('jpeg')
        loader.write(b)
        loader.close()
        pic.set_from_pixbuf(loader.get_pixbuf())
    else:pic.clear()
    return False
def fetch():
    buf=bytearray()
    try:
        with socket.socket(socket.AF_UNIX) as s:
            s.settimeout(.7)
            s.connect(str(root/'.preview.sock'))
            while chunk:=s.recv(65536):buf.extend(chunk)
    except OSError:buf.clear()
    GLib.idle_add(show,bytes(buf))
stages={'to_center':'展开到跟随中心','center':'跟随中心','waking':'睡醒睁眼','to_look':'慢慢抬头','look':'看看周围','to_peek_left':'往左看看','peek_left':'往左看看','to_peek_right':'往右看看','peek_right':'往右看看','notice':'看到你了','to_nod':'点头问好','nod':'点头问好','to_smile':'眨眨眼','smile':'眨眨眼','to_follow':'转向跟随位置','follow':'跟着你看','to_read':'照向桌面','read':'桌面照明','to_home':'回归位置','to_standby':'准备待机','to_pause':'微调方向'}
stages.update(fold='正在折叠',rise='自动起身',scan='左右找人',gesture='打招呼',front='回到正前方')
def read(name):
    try:return json.loads((root/(name+'.json')).read_text())
    except (OSError,ValueError):return {}
def update():
    global busy,visual,syncing
    st=read('state')
    h=read('scene-state')
    cfg=read('options')
    active=bool(h.get('active') and abs(time.time()-h['at'])<1.5)
    phase=h.get('phase','') if active else ''
    mode=h.get('mode') if active else ''
    ready=abs(time.time()-st.get('at',0))<4
    cam=ready and st.get('camera_open')
    level=st.get('brightness',0) if ready else 0
    if cfg and not pending and time.monotonic()-last_edit>1:
        syncing=True
        live=st if ready and st.get('program') in ('focus','sunset','break') else cfg
        slider.set_value(live['brightness'])
        percent.set_text(str(live['brightness'])+' %')
        combo.set_active_id(live['color'])
        syncing=False
    status='桌面照明' if level else '灯光已关闭'
    tip='灯光常亮，关闭面板不影响照明。' if level else '点击「睡醒问好」开启互动，或选「原位常亮」只开灯。'
    top='日常模式'
    if not ready:
        status='等待灯控服务'
        tip='正在连接本机服务，暂时无法读取灯光状态。'
    elif st.get('opening'):status='睡醒睁眼'
    elif phase=='read' and mode in ('smart','read'):
        tip='问好结束，保持桌面照明。' if mode=='smart' and h.get('greeted') else '保持桌面照明，不会因无人入镜而熄灯。'
    elif phase in stages:
        status=stages[phase]
        top={'smart':'睡醒问好','demo':'限时演示','follow':'持续跟随','look':'抬头找人'}.get(mode,'姿势调整')
        tip='动作进行中，请留出转动空间。需要停下时点击「停止动作」。'
        if phase=='follow':tip='已看到人，正在调整方向。' if st.get('detected') else '等待稳定人像，暂不转动。'
        if mode=='demo':tip='单次演示结束会自动回位关灯。日常使用请选择「睡醒问好」。'
    elif st.get('intent')=='auto':
        status='有人在旁' if st.get('detected') else '等待入镜'
        top='人体感应'
        tip='仅调节灯光，持续无人时先调暗再熄灯。'
    elif phase in ('home','standby') and not level:status='已回位' if phase=='home' else '待机中'
    if active and h.get('torque_on') and all(h['torque_on'][i-1] for i in h['ids']):
        top+='    /    扭矩保持'
    else:top+='    /    未确认托举'
    warning=''
    if st.get('camera_fault') and ready:warning='镜头异常，检查相机连接。'
    if h.get('active') and not active:warning='舵机反馈超时，勿触碰机械臂。'
    if phase=='fault_hold' or (phase=='pause' and h.get('reason') not in ('','原位保持')) or h.get('phase') in ('fault','unmonitored'):
        warning='动作已停止  '+str(h.get('reason','请检查设备'))[:52]
    if phase=='thermal_review':
        status='正在复测温度'
        warning='暂停发送关节目标，正在核对各轴状态。可随时停止。'
    if phase=='recheck':
        status='正在复测'
        detail=h.get('last_anomaly') or {}
        if detail.get('samples') and '电压读数' in h.get('reason',''):
            voltage=' / '.join(f'{r[1]:.1f}' for r in detail['samples'])
            status=f"{detail['id']} 号电压复测"
            warning=f"初读 {detail['volts']:.1f} V，复读 {voltage} V。"
            warning+='需连续稳定 '+('60' if '60 秒' in h['reason'] else '10')+' 秒，保持原位。'
        else:
            warning='已暂停动作并保持扭矩。复测稳定后等待新指令。'
    if h.get('controller')=='cold-start4' and active and phase=='recheck' and 'clean_seconds' in h:
        status='冷启动静止复查'
        tip=f"已稳定 {int(h['clean_seconds'])} 秒，需连续约 60 秒。可点击「停止动作」取消。"
        warning=''
    if h.get('controller')=='cold-start4' and active and phase=='inward':
        status='从折叠位起身'
        tip='灯臂正在退出折叠位，可点击「停止动作」取消。'
    if phase=='center':tip='已到跟随中心，保持扭矩。点击「睡醒问好」或「持续跟随」开始。'
    if h.get('reason')=='复测稳定，等待新指令' and phase=='pause':
        status='复测通过'
        tip='已保持原位，等待新指令。'
        warning=''
    if phase=='fault_hold':
        status='动作保护中'
        top='保护保持    /    '+top.split('/')[-1].strip()
        try:
            cause,i,*details=ast.literal_eval(h['reason'])
            if cause=='扭矩、温度或舵机报警' and details[1]>=47 and not details[2]:
                status='温度读数保护'
                now=h.get('temps',[])
                live=f'，当前 {now[i-1]}°C' if len(now)>=i else ''
                warning=f'{i} 号曾报 {details[1]}°C{live}。动作暂停，可单独调灯。'
            if cause=='负载过高或受阻':
                load,err=details
                status='关节保护中'
                part={1:'底座',2:'肩部',3:'肘部',4:'俯仰',5:'手腕'}.get(i,'关节')
                warning=f'{i} 号{part}偏差 {err} 格，负载读数 {load}。已停止运动，请勿扳动。'
            if cause=='电压、温度或状态异常' and details[0]<47:
                voltage=details[0]
                status='电压读数保护'
                warning=f'{i} 号曾降到 {voltage/10:.1f} V。已保持原位，可单独调灯。'
        except (ValueError,TypeError,SyntaxError,KeyError):pass
    if phase=='fault_hold' and h.get('reason') in ('unstable at rest','stalled raising'):
        e=h.get('ticks',[0]*5)[2]-h.get('goals',[0]*5)[2]
        warning=f"关节保持中，3 号位置偏差 {e} 格，温度 {h['temps'][2]} °C。可使用灯光场景。"
    if ready and st.get('hello'):
        status={'wake':'睡醒睁眼','seek':'寻找身影','wink':'看到你了','rise':'恢复照明'}.get(st['hello'],status)
    if phase=='waiting_person':status='等待识别'
    if phase=='notice' and h.get('centering'):
        status='正在跟随'
        top='人体跟随    /    '+top.split('/')[-1].strip()
    if active and h.get('controller')=='observe4' and h.get('torque_on')==[0]*5:
        status='折叠位 · 未上力'
        top='静止监测    /    五轴扭矩关闭'
        warning=f"3 号 {h['temps'][2]} °C，未发送动作。请勿带电插拔。"
    if active and h.get('controller')=='cold4' and phase=='inward':
        status='肘部正在退出限位'
        warning='请保持距离，留出灯臂运动空间。'
    if active and phase=='read' and h.get('cold_fold'):
        status='折叠位已就绪' if h.get('ready4') else '折叠位复测中'
        tip='保持扭矩，等待新指令。' if h.get('ready4') else '正在核对温度、电压和位置。'
    if phase == 'fault_hold':
        elbow = elbow_status(h)
        if elbow:
            status, warning = elbow
    tag.set_text(top)
    title.set_text(status)
    label.set_text((colors.get(st.get('color'),'')+f'   {level}%     ·     镜头'+('已开启' if cam else '已关闭')) if ready else '等待设备反馈')
    if ready and active and h.get('controller')=='V4' and h.get('planned_nods')==2:
        measured=h.get('nods')
        if type(measured) is int and 0<=measured<=2:
            label.set_text(label.get_text()+f'    ·    已确认点头 {measured}/2 次')
    note.set_text(warning or tip)
    if warning:note.get_style_context().add_class('warn')
    else:note.get_style_context().remove_class('warn')
    next_visual=(bool(level),bool(cam and phase not in ('read','pause')))
    if next_visual!=visual:visual=next_visual;drawing.queue_draw()
    headlabel.set_text((f"底座 {h['pan_degrees']:+.1f}°    ·    {h['temperature']} °C    ·    受控轴 "+' / '.join(map(str,h['ids']))) if active and h.get('feedback_valid',True) and all(key in h for key in ('pan_degrees','temperature','ids')) else '无实时关节反馈，未确认扭矩状态。')
    for key in ('left','right'):buttons[key].set_sensitive(bool(active and phase in ('follow','pause')))
    greeting=bool(ready and st.get('hello'))
    buttons['pause'].set_label('停止问好' if greeting else '停止动作')
    buttons['pause'].set_sensitive(greeting or active or bool(cfg.get('preflight',0)>time.time()-6))
    for key in ('center','smart','read','follow','home','look','demo','standby'):
        buttons[key].set_sensitive(ready and phase not in ('fault_hold','recheck','thermal_review') and not phase.startswith('to_') and phase!='waking')
    if phase=='fault_hold':
        buttons['pause'].set_sensitive(greeting)
        if h.get('feedback_valid',True) and len(h.get('volts',[]))>=max(h.get('ids') or [1]):
            headlabel.set_text('反馈电压    '+'    '.join(f"{i}号 {h['volts'][i-1]:.1f} V" for i in h['ids']))
    buttons['auto'].set_sensitive(phase not in ('fault_hold','recheck','thermal_review'))
    buttons['on'].set_sensitive(True)
    buttons['smart'].set_label('原位问好' if phase=='fault_hold' else '睡醒问好')
    if phase=='fault_hold':buttons['smart'].set_sensitive(ready and not greeting)
    if h.get('active') and not active:
        for key in ('center','smart','read','follow','home','look','demo','standby','left','right','auto'):
            buttons[key].set_sensitive(False)
    buttons['long'].set_sensitive(bool(ready and active and phase=='read' and h.get('actual_caps')==[900]*5))
    cold=needs_cold_owner(h,time.time())
    issue='' if cold else show4_reason(h,time.time())
    for key in ('center','read','follow','home','look','demo','standby','left','right'):
        buttons[key].set_sensitive(False)
    can_start=bool(ready and not issue and not greeting)
    if cold:buttons['smart'].set_label('冷启动问好')
    buttons['long'].set_sensitive(can_start)
    buttons['long'].set_tooltip_text(issue or ('从上电折叠位起身并跟随' if cold else '执行五轴跟随'))
    buttons['smart'].set_sensitive(can_start or (phase=='fault_hold' and ready and not greeting))
    motion_bar.set_sensitive(can_start)
    first_fold.set_sensitive(not cold)
    still=bool(ready and (not h.get('active') or active and phase in ('pause','read','fault_hold','recheck','dark','home','standby','center')) and not greeting)
    library.set_sensitive(still)
    for key in ('focus','sunset','normal','favorite'):buttons[key].set_sensitive(still)
    buttons['save-light'].set_sensitive(still and level>0 and not pending and time.monotonic()-last_edit>.5)
    b,col=cfg.get('favorite',(15,'warm'))
    fav.set_text(('已收藏' if 'favorite' in cfg else '默认')+'  ·  '+colors.get(col,'')+f'  {b}%')
    current=st.get('program','') if ready else ''
    left=int(st.get('remaining',0)) if current else 0
    remaining=f'{left//60:02d}∶{left%60:02d}'
    active_timer=current in ('focus','break','sunset') or current in DUR
    progress.set_visible(active_timer)
    if active_timer:
        length=300 if current=='break' else cfg.get('timer',{}).get('seconds',1)
        length=DUR.get(current,length)
        progress.set_fraction(max(0.,min(1.,1-left/max(1,length))))
    names={'focus':'专注中','break':'休息一下','sunset':'睡前渐暗','sleep':'已定时关灯'}
    timer_label.set_text(names.get(current,'仅调灯光  ·  姿势不变')+('   '+remaining if active_timer else ''))
    if current in LABELS:
        hint=LABELS[current]
        if current=='meet':
            hint=MEET_PHASES.get(st.get('meet_phase'),'睡醒互动')
            if st.get('meet_greeted'):
                hint+='   ·   举手回应 '+str(max(0,st.get('reactions',0)-1))+' 次'
            if not warning:note.set_text('灯光随人移动。举手试试，双手放低后可以再次互动。')
        elif current in CAM:hint+='   ·   已回应 '+str(st.get('reactions',0))+' 次'
        timer_label.set_text(hint+('   '+remaining if active_timer else ''))
        if not warning:title.set_text(LABELS[current])
    if current in names and not warning:
        title.set_text(names[current])
        note.set_text({'focus':'专注结束后，暖光提醒休息 5 分钟，再恢复常亮。','break':'休息结束后，自动恢复原来的亮度和灯色。','sunset':'夜灯将逐渐变暗，到时熄灯，保持当前姿势。','sleep':'点击「恢复常亮」重新开灯。'}[current])
    if not exp.get_expanded():preview.set_active(False)
    if preview.get_active() and cam and not busy:
        busy=True
        threading.Thread(target=fetch,daemon=True).start()
    if not preview.get_active() or not cam:pic.clear()
    pic.set_visible(bool(preview.get_active() and cam))
    return True
w.show_all()
update()
GLib.timeout_add(250,update)
if __name__=='__main__' and '--snapshot' in sys.argv:
    def dump():
        w.get_pixbuf().savev(str(Path(sys.argv[sys.argv.index('--snapshot')+1]) if len(sys.argv)>sys.argv.index('--snapshot')+1 else root/'panel-preview.png'),'png',[],[])
        Gtk.main_quit()
        return False
    GLib.timeout_add(400,dump)
if __name__=='__main__':Gtk.main()
