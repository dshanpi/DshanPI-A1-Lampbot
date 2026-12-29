"""35-pixel GRB renderer. No serial port, actuator or network access."""
import math
from datetime import datetime,timezone,timedelta
N=35
LABELS={'book':'纸书阅读','screen':'屏幕陪伴','moon':'夜间微光','daylight':'随昼夜变光',
        'stretch':'伸懒腰','curious':'好奇张望','cheer':'开心回应','nap':'打个哈欠',
        'breathe':'呼吸放松','resteyes':'远眺提醒','company':'举手互动','arrival':'回家问好',
        'meet':'睡醒互动','sunrise':'晨光渐亮'}
DUR={'stretch':5,'curious':6,'cheer':4,'nap':6,'breathe':60,'resteyes':1220,'company':60,'arrival':60,'meet':60,'sunrise':18}
CAM=('company','arrival','meet')
MEET_PHASES={'wake':'睡醒眨眼','seek':'灯光张望','hello':'见面问好','look':'光斑跟随',
             'wave':'举手回应','settle':'恢复照明'}
def smooth(x):
    x=min(1.,max(0.,x))
    return x*x*x*(10.+x*(-15.+6.*x))
def pulse(t,center,width):
    return smooth(1-abs(t-center)/width)
def choose(c,action,now):
    c.update(mode='auto',intent=action,preflight=0,track=False,mood_start=now)
    c.pop('timer',None)
    return c
def mode(c,now):
    name=c.get('intent')
    if c.get('mode')!='auto' or name not in LABELS:return ''
    if name in DUR and not 0<=now-c.get('mood_start',0)<DUR[name]:return 'normal'
    return name
def values(c,now):
    key=mode(c,now)
    if not key:return None
    b=c['brightness']
    color=c['color']
    left=max(0,math.ceil(c.get('mood_start',0)+DUR[key]-now)) if key in DUR else 0
    if key=='book':color='white'
    if key=='screen':color='warm';b=max(1,round(.56*b))
    if key=='moon':color='night';b=min(3,b)
    if key=='daylight':
        # Board uses UTC, desktop and local routine use China Standard Time.
        h=datetime.fromtimestamp(now,timezone(timedelta(hours=8))).hour
        if 7<=h<10:color='cool'
        elif 10<=h<17:color='white'
        elif 17<=h<22:color='warm';b=max(1,round(.75*b))
        else:color='night';b=min(4,b)
    if key=='resteyes' and left<=20:color='warm';b=max(1,round(.42*b))
    return key,color,b,left
def raised(joints,confidence):
    if confidence<.70:return False
    for s,w in ((5,9),(6,10)):
        sx,sy,sc=map(float,joints[s])
        wx,wy,wc=map(float,joints[w])
        if min(sc,wc)>.60 and 0<wx<640 and 0<wy<640 and sy-wy>38 and abs(wx-sx)<235:return True
    return False

def hands_down(joints,confidence):
    """An occluded wrist is not evidence that a raised hand came down."""
    if confidence<.70:return False
    for s,w in ((5,9),(6,10)):
        sx,sy,sc=map(float,joints[s])
        wx,wy,wc=map(float,joints[w])
        if not (min(sc,wc)>.60 and 0<wx<640 and 0<wy<640 and wy>=sy-8):return False
    return True

def horizontal(pt,rot):
    # Invert People._infer's mapping from the upright crop to sensor coordinates.
    x,y=map(float,pt)
    return (x,y,1-x,1-y)[rot]

class Greeting:
    """Only fresh consecutive pose estimates can trigger a response."""
    def __init__(self):
        self.start=None
        self.begin=None
        self.last=-100.
        self.event=-100.
        self.ready=True
        self.count=0
        self.down=None
        self.greeted=False
        self.phase=''
        self.hand_since=None
        self.spot=0.
        self.strength=0.
    def update(self,c,now,t,person,hand,x=None):
        key=mode(c,now)
        identity=key,c.get('mood_start')
        if identity!=self.start:
            self.__init__()
            self.start=identity
        if key not in CAM:return
        if key=='meet':
            self._meet(now-c['mood_start'],t,person,hand,x)
            return
        if t-self.last>.35:self.begin=self.down=None
        self.last=t
        active=person and (key=='arrival' or hand)
        if not active:
            self.begin=None
            if self.down is None:self.down=t
            if key=='company' and t-self.down>.7:self.ready=True
            return
        self.down=None
        if self.begin is None:self.begin=t
        if self.ready and t-self.begin>=.32 and t-self.event>4.:
            self.ready=False
            self.event=t
            self.count+=1

    def _meet(self,age,t,person,hand,x):
        if t<=self.last:return
        dt=t-self.last
        self.last=t
        if dt>.35:
            self.begin=self.hand_since=self.down=None
        if person:
            if self.begin is None:self.begin=t
        else:
            self.begin=None
        stable=self.begin is not None and t-self.begin>=.36
        if not stable or hand is None:
            self.down=self.hand_since=None
        elif hand:
            self.down=None
            if self.hand_since is None:self.hand_since=t
        else:
            self.hand_since=None
            if self.down is None:self.down=t
            if t-self.down>=.7:self.ready=True
        # Keep the opening and first left/right sweep visible. Responses
        # never overlap, and must start early enough to finish before fade-out.
        if 7.5<=age<=DUR['meet']-4.5 and stable and t-self.event>=3.:
            if not self.greeted:
                self.greeted=True
                self.event=t
                self.count=1
            elif self.ready and self.hand_since is not None and t-self.hand_since>=.32:
                self.ready=False
                self.event=t
                self.count+=1
        # Smooth both the measured horizontal coordinate and presence fade.
        visible=stable and self.greeted and x is not None and 0<=x<=1
        step=min(.07,dt)
        self.strength+=(float(visible)-self.strength)*(1-math.exp(-step/.38))
        if visible:
            self.spot+=((x-.5)*1.5-self.spot)*(1-math.exp(-step/.32))
        if age<4:self.phase='wake'
        elif age>=DUR['meet']-1.5:self.phase='settle'
        elif t-self.event<3:self.phase='hello' if self.count==1 else 'wave'
        else:self.phase='look' if visible else 'seek'

def intensity(key,t,i):
    # Map logical ring index to a left/right pair around the LED chain centre.
    x=(i-17)/17.
    if key=='stretch':
        opening=smooth((t-.12)/1.75)
        lid=.17+.83*smooth((opening*1.35-abs(x))/.34)
        return lid*(1-.76*pulse(t,2.4,.42)-.53*pulse(t,3.2,.31))
    if key=='curious':
        target=.68*(smooth((t-.3)/1.1)-2*smooth((t-1.85)/1.6)+smooth((t-3.95)/1.15))
        return .26+.74*math.exp(-((x-target)/.46)**2)
    if key=='cheer':
        return .38+.62*max(pulse(t,.94+.53*abs(x),.78),pulse(t,2.47-.46*abs(x),.64))
    if key=='nap':
        return 1-.84*pulse(t,2.2+.77*abs(x),2.1)-.37*pulse(t,4.65,.63)
    if key=='breathe':
        return .38+.62*(.5+.5*math.cos(2*math.pi*t/10))
    return 1.

def meet_frame(base,age,since,reaction):
    """Dim only. Blend a moving pool of light with one of two soft responses."""
    fade=min(smooth(age/.64),smooth((DUR['meet']-age)/1.5))
    scan=smooth((age-3.45)/1.2)
    opening=1.65*smooth((age-.12)/1.95)
    blink=1-.76*pulse(age,2.45,.42)-.53*pulse(age,3.24,.33)
    aim=.68*math.sin((age-4.)*math.pi/2.5)
    if reaction is not None:
        aim+=reaction.strength*(reaction.spot-aim)
    answer=0<=since<3 and reaction is not None and reaction.greeted
    blend=min(smooth(since/.55),smooth((3-since)/.65)) if answer else 0.
    out=bytearray()
    for i in range(N):
        x=(i-17)/17.
        glow=.40+.60*math.exp(-((x-aim)/.53)**2)
        if scan<1:
            lid=.17+.83*smooth((opening-abs(x))/.65)
            glow+=(1-scan)*(lid*blink-glow)
        if answer:
            if reaction.count==1:
                # One symmetrical double pulse for the first greeting.
                pattern=intensity('cheer',since,i)
            else:
                # A wave runs across the ring and returns.
                u=.72*math.sin((since-.4)*math.pi)
                pattern=.26+.74*math.exp(-((x-u)/.56)**2)
            glow+=blend*(pattern-glow)
        a=max(0.,min(1.,1+fade*(glow-1)))
        out.extend(round(v*a) for v in base)
    return bytes(out)

def render(base,key,age,since,reaction=None):
    if key=='sunrise':
        progress=smooth(age/DUR['sunrise'])
        out=bytearray()
        for i in range(N):
            radius=abs(2*i/(N-1)-1)
            glow=.08+.92*smooth((1.55*progress-.55*radius))
            out.extend(round(channel*glow) for channel in base)
        return bytes(out)
    if key=='meet':return meet_frame(base,age,since,reaction)
    if key in CAM and 0<=since<4:key,age='cheer',since
    if key not in ('stretch','curious','cheer','nap','breathe'):return bytes(base)*N
    mix=min(smooth(age/.5),smooth((DUR[key]-age)/.65))
    out=bytearray()
    for i in range(N):
        a=1.+mix*(intensity(key,age,i)-1.)
        out.extend(round(v*a) for v in base)
    return bytes(out)
