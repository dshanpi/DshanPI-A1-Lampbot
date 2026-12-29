"""One-way elbow recovery only. No bus access in the planner.
Normal motion still uses the narrower calibrated working envelope.
"""
from lamp_arm import guard,plan,within
from math import cos,pi

IDS=(1,2,3,4,5)
REST=(2050,1035,3153,2768,2625)
REBOOT_REST=(2004,1040,3156,2750,2636)
END=3080
# A wider device register must not expand the measured take-up trajectory.
ELBOW_COMMAND_MAX=min(3154,plan['elbow_flex']['range_max'])
SUPPORT=(0,1,3,4)

def support_limits(rest):
    return (8,3,3,10) if rest==REBOOT_REST else (3,3,3,3)

def same_support(q,rest):
    return all(abs(q[k]-rest[k])<=n for k,n in zip(SUPPORT,support_limits(rest)))

def pose_mismatches(q):
    """Explain a measured rest. Never choose a replacement pose or a target."""
    guard(len(q)==5 and all(type(x) is int for x in q),'invalid encoder frame')
    result={}
    for name,rest in (('A',REST),('B',REBOOT_REST)):
        bad=[k+1 for k,n in zip(SUPPORT,support_limits(rest)) if abs(q[k]-rest[k])>n]
        if not rest[2]-2<=q[2]<=rest[2]:
            bad.append(3)
        result[name]=sorted(bad)
    return result

def idle_tolerance(start,k):
    return int(k in (0,4) and same_support(start,REBOOT_REST))

def first_target(start):
    return min(start[2]-1,ELBOW_COMMAND_MAX)

def identified(q):
    return (len(q)==5 and all(type(x) is int for x in q) and
            any(same_support(q,rest) and rest[2]-2<=q[2]<=rest[2] for rest in (REST,REBOOT_REST)))
def recovered_target(q):
    return len(q)==5 and q[2] in (END,3070) and within(q) and any(same_support(q,r) for r in (REST,REBOOT_REST))
def support_matches(start,goal,actual,shoulder=None):
    if shoulder is None:shoulder=start[1]
    return (start[1]<=shoulder<=start[1]+105 and goal[1]==shoulder
            and (abs(actual[1]-shoulder)<=8 if shoulder==start[1] else -4<=shoulder-actual[1]<=20)
            and all(goal[k]==start[k] and abs(actual[k]-start[k])<=8 for k in (0,3,4)))

def check_target(start,old,target,actual,shoulder=None):
    guard(identified(start) and len(old)==len(actual)==len(target)==5,'wrong start')
    guard(all(old[k]==target[k] for k in SUPPORT) and support_matches(start,old,actual,shoulder),'other joint')
    # The unpowered encoder may sit two counts beyond the inward command
    # ceiling. Only the first inward setpoint can bridge that discrepancy.
    expected=first_target(start) if old[2]==start[2] else old[2]-1
    guard(END<=target[2]==expected<=ELBOW_COMMAND_MAX and target[2]<old[2]<=start[2] and
          target[2]<=actual[2]<=min(start[2],target[2]+30),'inward step')
    return target[2]
class Reverse:
    def __init__(self,start,t,shoulder=None):
        guard(identified(start),'not the observed folded pose')
        self.start=list(start)
        self.shoulder=shoulder
        self.best=self.start[2]
        self.last=self.last_move=self.begin=self.progress=t
        self.steady=0
        self.done=False
    def tick(self,t,actual,goal,load,ref):
        guard(not self.done and 0<=t-self.last<.20 and t-self.begin<14,'retraction timeout')
        self.last=t
        p=actual[2]
        g=goal[2]
        guard(support_matches(self.start,goal,actual,self.shoulder),'support joint drift')
        guard(END<=g<self.start[2] and -3<=p-g<=30 and p<=self.start[2] and p<=self.best+2,'elbow drift or lag')
        guard(g-1<=ref<=min(self.start[2],g+4),'elbow reference')
        guard(all(x<=m for x,m in zip(load,(140,205,270,200,140))),'retraction load')
        if p<self.best:
            self.best=p
            self.progress=t
        if p-g<=12:self.progress=t
        guard(t-self.progress<1.05,'no inward movement')
        if g==END:
            self.steady=self.steady+1 if within(actual) and p<=3108 and ref==g and load[2]<245 else 0
            self.done=self.steady>=15
            return
        # At most 14 ticks/s (~1.23 degrees/s), no catch-up on delays.
        f=min(1.,(t-self.begin)/.70,(g-END)/10)
        rate=6.+4.*(1.-cos(pi*f))
        if t-self.last_move<1./rate or ref!=g or p-g>=30 or p<g or load[2]>=250:return
        q=goal[:]
        q[2]-=1
        check_target(self.start,goal,q,actual,self.shoulder)
        self.last_move=t
        return q
