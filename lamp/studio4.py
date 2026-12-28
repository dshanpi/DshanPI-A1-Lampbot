"""Read-only GTK preview and live status. No access to the motor bus."""
import bisect,json,time,math
from pathlib import Path
import gi
gi.require_version('Gtk','3.0')
from gi.repository import Gtk,GLib
NAMES=['完整流程','双点头','歪头','侧耳听','害羞','赞同','摇头','雀跃','挥别']
STAGES=dict(fold='折叠',waking='睡醒',rise='起身抬头',look='看向前方',scan='左右找人',notice='跟随',gesture='问好',front='回正',to_read='回桌',read='常亮')
def show(parent,root,save_to=None):
    data=json.loads((root/'preview4.json').read_text())
    dlg=Gtk.Dialog(title='动作预览与关节反馈',transient_for=parent,modal=True)
    box=dlg.get_content_area()
    box.set_spacing(10)
    box.set_border_width(18)
    def row():
        r=Gtk.Box(orientation=Gtk.Orientation.HORIZONTAL,spacing=8)
        box.add(r)
        return r
    def label(r,s):
        l=Gtk.Label(label=s,xalign=0)
        l.set_hexpand(True)
        r.add(l)
        return l
    line=row()
    label(line,'五轴模拟   ·   只预览，不会移动台灯')
    menu=Gtk.ComboBoxText()
    line.add(menu)
    for key,name in zip(data,NAMES):menu.append(key,name)
    area=Gtk.DrawingArea()
    area.set_size_request(530,252)
    box.add(area)
    seek=Gtk.Scale.new_with_range(Gtk.Orientation.HORIZONTAL,0,200,.02)
    seek.set_draw_value(False)
    box.add(seek)
    controls=row()
    stage=label(controls,'')
    toggle=Gtk.Button(label='播放')
    controls.add(toggle)
    rate=Gtk.ComboBoxText()
    for x in (1,2,4):rate.append(str(x),str(x)+' 倍')
    rate.set_active(0)
    controls.add(rate)
    label(row(),'实机反馈   ·   位置和偏差以编码器刻度表示')
    grid=Gtk.Grid(column_spacing=18,row_spacing=4,column_homogeneous=True)
    box.add(grid)
    rows=[]
    for y in range(6):
        items=[]
        for x in range(6):
            cell=Gtk.Label(label='',xalign=.5)
            grid.attach(cell,x,y,1,1)
            items.append(cell)
        rows.append(items)
    for col,v in enumerate(('关节','位置','偏差','电压','温度','扭矩')):rows[0][col].set_text(v)
    status=label(row(),'')
    dlg.add_button('关闭',Gtk.ResponseType.CLOSE)
    playing=False
    frames=[]
    stamps=[]
    events=[]
    last=time.monotonic()
    def play(_):
        nonlocal playing,last
        if seek.get_value()>=stamps[-1]:seek.set_value(0)
        playing=not playing
        last=time.monotonic()
        toggle.set_label('暂停' if playing else '播放')
    toggle.connect('clicked',play)
    def select(_):
        nonlocal frames,stamps,events
        clip=data[menu.get_active_id()]
        frames=clip['frames']
        events=clip['events']
        stamps=[v[0] for v in frames]
        seek.set_range(0,stamps[-1])
        seek.set_value(0)
        area.queue_draw()
    def draw(_,cr):
        t=seek.get_value()
        n=max(0,bisect.bisect_right(stamps,t)-1)
        _,base,s,e,w,r=frames[n]
        name=STAGES[[name for v,name in events if v<=t][-1]]
        if menu.get_active()!=0:name=NAMES[menu.get_active()]
        stage.set_text(f'{name}     {t:.1f} / {stamps[-1]:.1f} 秒')
        cr.set_source_rgb(.075,.24,.21);cr.paint()
        cr.scale(area.get_allocated_width()/540,area.get_allocated_height()/350)
        def line(x,y,X,Y,width,col):
            cr.set_source_rgb(*col)
            cr.set_line_cap(1);cr.set_line_width(width)
            cr.move_to(x,y);cr.line_to(X,Y);cr.stroke()
        mint=(.70,.87,.79);dark=(.09,.28,.25);gold=(1,.77,.43)
        a=math.radians(-128+(s-1034)*360/4096)
        b=a+math.radians(84+(e-2180)*360/4096)
        f=b+math.radians(3+(w-2668)*360/4096)
        x=174+math.cos(a)*123;y=226+math.sin(a)*123
        X=x+math.cos(b)*139;Y=y+math.sin(b)*139
        line(25,311,517,311,3,(.4,.62,.53))
        line(120,295,228,295,29,mint)
        for u,v,U,V in [(174,295,174,226),(174,226,x,y),(x,y,X,Y)]:
            line(u,v,U,V,25,mint)
        for u,v in [(174,226),(x,y),(X,Y)]:
            for radius,col in [(22,mint),(17,dark),(7,gold)]:
                cr.arc(u,v,radius,0,math.tau);cr.set_source_rgb(*col);cr.fill()
        cr.save();cr.translate(X,Y);cr.rotate(f)
        cr.move_to(4,-10);cr.line_to(61,-33);cr.line_to(61,33);cr.line_to(4,10);cr.close_path()
        cr.set_source_rgb(*gold);cr.fill()
        line(60,-27,60,27,7,(1,.96,.77))
        line(37,-4+(r-2592)*.2,39,-4+(r-2592)*.2,12,dark)
        cr.restore()
        cr.save();cr.translate(462,66)
        cr.arc(0,0,40,0,math.tau);cr.set_source_rgb(*dark);cr.fill()
        cr.rotate((2019-base)*math.tau/4096)
        line(0,0,0,-31,7,gold);cr.restore()
        return False
    def tick():
        nonlocal last,playing
        now=time.monotonic()
        if playing:
            p=min(stamps[-1],seek.get_value()+(now-last)*int(rate.get_active_id()))
            seek.set_value(p)
            if p>=stamps[-1]:
                playing=False;toggle.set_label('重播')
        last=now
        return True
    def refresh():
        try:
            h=json.loads((root/'scene-state.json').read_text())
            if not h['active'] or not 0<=time.time()-h['at']<1.5:raise ValueError()
            for i,who in enumerate(('底座','肩部','肘部','俯仰','旋转')):
                p=h['ticks'][i]
                fields=(who,str(p),f"{p-h['goals'][i]:+d}",f"{h['volts'][i]:.1f} V",f"{h['temps'][i]} °C",'开' if h['torque_on'][i] else '关')
                for cell,text in zip(rows[i+1],fields):cell.set_text(text)
            caps=' / '.join(str(v//10)+'%' for v in h['actual_caps'][:5])
            status.set_text('实机上限    '+caps+('    ·    保护保持' if h['phase']=='fault_hold' else ''))
        except (ValueError,OSError,TypeError,KeyError,IndexError):
            status.set_text('反馈过期或不可用')
            for cells in rows[1:]:
                for cell in cells:cell.set_text('–')
        return True
    menu.connect('changed',select)
    area.connect('draw',draw)
    seek.connect('value-changed',lambda _:area.queue_draw())
    menu.set_active(0)
    refresh()
    dlg.show_all()
    timer=GLib.timeout_add(32,tick)
    monitor=GLib.timeout_add(440,refresh)
    if save_to:
        from gi.repository import Gdk
        def snap():
            g=dlg.get_window()
            Gdk.pixbuf_get_from_window(g,0,0,g.get_width(),g.get_height()).savev(save_to,'png',[],[])
            dlg.response(Gtk.ResponseType.CLOSE)
            return False
        GLib.timeout_add(440,snap)
    try:dlg.run()
    finally:
        GLib.source_remove(timer)
        GLib.source_remove(monitor)
        dlg.destroy()
