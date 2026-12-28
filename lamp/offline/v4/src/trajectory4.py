"""Five-axis trajectory primitives. No I/O. Time is seconds, angles are encoder ticks."""
from math import ceil,isfinite
from bisect import bisect_right
from lamp_arm import within,guard,clamp
from taught_flow import profile
from servo import SceneSpeeds

DESK,LOOK,LEFT,RIGHT,DIPS=profile()
FOLD=[2016,1034,3079,2778,2649]
FOLDED=[2019,1047,3090,2778,2643]
READ=[2080,1744,2006,3171,2592]
HIGH=[2217,1485,2160,2655,2592]
guard(DESK==[2080,1744,2044,3171,2592] and LOOK==[2217,1499,2180,2668,2592],'different teaching set')
PROFILES=('greet','tilt','listen','shy','agree','disagree','delight','farewell')
# Speeds limit derivatives, not displacements. Segment points are NOT stops.
LIMITS=(68.,55.,44.,78.,32.)
CAPS=SceneSpeeds({1:110,2:70,3:68,4:100,5:34})
def diff(a,b):return max(abs(x-y) for x,y in zip(a,b))
def ramp(u):
    if u<=0:return 0.
    if u>=1:return 1.
    return u**3*(10+u*(-15+6*u))
def integral(u):
    # Integral of the quintic smoothstep. Velocity, acceleration and jerk
    # are continuous at each splice. A common delay preserves the group.
    if u<=0:return 0.
    if u>=1:return u-.5
    return u**4*(2.5+u*(-3+u))
# Encoder ticks per s^2 and s^3 at nominal trajectory time. The whole
# mechanism uses one clock. A change of direction never restarts the path.
AMAX=(200.,150.,115.,210.,102.)
JMAX=(855.,640.,500.,910.,440.)
TJ=.30
def jerk_ramp(u, fraction=TJ):
    """Normalized speed and integral for jerk-up / constant-a / jerk-down.
    With a cruise and its mirrored braking ramp this gives seven phases.
    """
    if u<=0:return 0.,0.
    if u>=1:return 1.,u-.5
    if u>1-fraction:
        v,x=jerk_ramp(1-u, fraction)
        return 1-v,u-.5+x
    a=1/(1-fraction)
    if u<fraction:
        j=a/fraction
        return j*u*u/2,j*u**3/6
    return a*(u-fraction/2),a*(u*u/2-fraction*u/2+fraction**2/6)
def blend_windows(velocity,minimum,*,fixed_speeds=False,adaptive=False):
    z=[0.]*5
    use_jerk=[]
    widths=[]
    fractions=[]
    for n,(old,new) in enumerate(zip([z]+velocity,velocity+[z])):
        width=minimum
        edge=n in (0,len(velocity)) or any(v*w<0 for v,w in zip(old,new))
        use_jerk.append(edge)
        # Upper bounds on the derivatives of the chosen speed blend.
        delta=[abs(w-v) if fixed_speeds else max(abs(v),abs(w),abs(w-v))
               for v,w in zip(old,new)]
        accel=max(d/a for d,a in zip(delta,AMAX))
        jerk=max(d/j for d,j in zip(delta,JMAX))
        fraction=TJ
        if adaptive and edge and jerk:
            # Balance the acceleration and jerk bounds for this velocity change.
            fraction=min(.5,max(.10,jerk/(accel*accel+jerk)))
        fractions.append(fraction)
        ca,cj=(1/(1-fraction),1/(fraction*(1-fraction))) if edge else (1.875,10/(3**.5))
        width=max(width,ca*accel,(cj*jerk)**.5)
        widths.append(width)
    return widths,use_jerk,fractions
class Curve:
    def __init__(self,start,waypoints,width=.76,limits=LIMITS,*,local_blends=False):
        guard(.5<=width<=1.2 and within(start),'curve source')
        guard(len(limits)==5 and all(isfinite(v) and v>0 for v in limits),'axis speed limits')
        self.width=width
        self.start=start[:]
        self.finish=start[:]
        self.points=[start[:]]
        self.velocity=[]
        durations=[]
        for pose,rate in waypoints:
            guard(within(pose) and 0<rate<=max(80.,max(limits)),'curve knot')
            delta=[b-a for a,b in zip(self.finish,pose)]
            if not any(delta):continue
            duration=max(max(abs(x)/min(speed,rate) for x,speed in zip(delta,limits)),width)
            durations.append(duration)
            self.velocity.append([x/duration for x in delta])
            self.points.append(pose[:])
            self.finish=pose[:]
        guard(self.velocity,'empty path')
        widths,self.edges,self.fractions=blend_windows(self.velocity,width,adaptive=local_blends)
        if local_blends:
            # First reserve room for the nominal ramps, then size each ramp
            # for the actual velocities after short segments were stretched.
            trial,_,_=blend_windows(self.velocity,width,fixed_speeds=True,adaptive=True)
            spans=[max(t,(a+b)/2) for t,a,b in zip(durations,trial,trial[1:])]
            speeds=[[v*t/span for v in row] for row,t,span in zip(self.velocity,durations,spans)]
            fitted,_,fractions=blend_windows(speeds,width,fixed_speeds=True,adaptive=True)
            if all(t>=(a+b)/2 for t,a,b in zip(spans,fitted,fitted[1:])):
                widths,durations,self.fractions=fitted,spans,fractions
        self.width=max(widths)
        self.widths=widths if local_blends else [self.width]*len(widths)
        self.knots=[0.]
        for i,(a,b) in enumerate(zip(self.points,self.points[1:])):
            delta=[y-x for x,y in zip(a,b)]
            left,right=self.widths[i:i+2]
            # Centre each blend on its waypoint. Adjacent half windows must
            # fit in the segment; any remaining time is constant velocity.
            span=max((left+right)/2,durations[i])
            self.knots.append(self.knots[-1]+span+(left-right)/2)
            self.velocity[i]=[d/span for d in delta]
        self.duration=self.knots[-1]+self.widths[-1]
    def evaluate(self,t):
        guard(isfinite(t),'clock')
        k=bisect_right(self.knots,t)-1
        z=[0.]*5
        if k<0:return self.start[:],z
        if t>=self.duration:return self.finish[:],z
        width=self.widths[k]
        u=(t-self.knots[k])/width
        a=self.velocity[k-1] if k else z
        b=self.velocity[k] if k<len(self.velocity) else z
        if self.edges[k]:r,s=jerk_ramp(u,self.fractions[k])
        else:r,s=ramp(u),integral(u)
        p=[x+width*((u-.5)*v+(w-v)*s) for x,v,w in zip(self.points[k],a,b)]
        return p,[v+(w-v)*r for v,w in zip(a,b)]
    def sample(self,t):
        q=list(map(round,self.evaluate(t)[0]))
        guard(within(q),'curve bounds')
        return q

def desk_to_look(start):
    # The taught wrist reaches mid-travel ahead of the shoulder and elbow.
    # Keep its original speed and give the first three axes the former Arc
    # midpoint cue, 0.5 - 0.48*0.5*(1-0.5). They move throughout the lift.
    midpoint = []
    for axis,(source,target) in enumerate(zip(start,HIGH)):
        distance = abs(target-source)
        progress = ceil(.38*distance) if axis<3 else distance//2
        midpoint.append(source+progress if target>=source else source-progress)
    return [(midpoint,74),(HIGH,74)]

# The angle sequence follows the taught points. These intermediate angles
# bridge two distinct recordings and need loaded validation on this lamp.
def fold():
    return [
        ([2037,1544,2398,3110,2588],35),([2037,1395,2430,3110,2588],33),
        ([2030,1395,2430,3010,2612],38),([2016,1360,2470,2900,2649],36),
        ([2016,1300,2525,2830,2649],38),([2016,1230,2625,2780,2649],39),
        ([2016,1140,2750,2745,2649],38),([2016,1060,2850,2735,2649],32),
        ([2016,1034,2940,2735,2649],30),([2016,1034,3010,2745,2649],26),(FOLD,21)]
def rise():
    return [
        ([2016,1094,3079,2733,2649],27),([2016,1176,3079,2665,2649],29),
        ([2016,1255,3079,2601,2649],29),([2016,1298,3064,2601,2649],26),
        ([2016,1372,3023,2604,2649],26),([2016,1484,2954,2610,2649],25),
        ([2017,1487,2938,2614,2645],18),([2018,1487,2892,2619,2641],23),
        ([2024,1498,2736,2638,2618],34),([2033,1499,2602,2652,2596],38),
        ([2037,1499,2505,2660,2588],34),([2037,1499,2385,2664,2588],34),
        ([2037,1499,2140,2668,2588],34),(HIGH,43)]
def expression(origin,key):
    # Relative yaw, pitch, roll. No shoulder/elbow bouncing to make a gesture.
    gestures={
        'greet':[(0,DIPS[0],0),(0,0,0),(0,DIPS[1],0),(0,0,0)],
        'tilt':[(0,14,34),(0,8,34),(0,0,0)],
        'listen':[(17,-20,21),(23,-26,24),(0,0,0)],
        'shy':[(-27,41,-22),(-23,48,-16),(0,0,0)],
        'agree':[(0,62,0),(0,0,0)],
        'disagree':[(36,0,0),(-36,0,0),(23,0,0),(0,0,0)],
        'delight':[(0,40,16),(0,-9,0),(0,31,-16),(0,0,0)],
        'farewell':[(0,15,-23),(0,24,23),(0,16,-18),(0,0,0)]}
    guard(key in PROFILES and diff(origin[1:],HIGH[1:])<=25,'pose for expression')
    a,b,c,d,e=origin
    return [([clamp(a+x,894,2953),b,c,d+y,e+z],72 if key in ('greet','agree','delight') else 50)
            for x,y,z in gestures[key]]

# The first two bends open the loaded elbow as the shoulder lifts. Keep the
# camera pitched up during initial elbow travel. Blend into the recorded
# look pose as the arm straightens. All five joints use Curve's one clock.
GAZE=[2018,1540,2898,2340,2640]
GAZE_FEEDBACK=[2019,1544,2923,2357,2645]
def from_raised_wrist():
    return [([2024,1572,2886,2308,2632],32),
            ([2036,1580,2824,2308,2624],36),
            ([2052,1580,2690,2408,2608],38),
            ([2084,1550,2510,2492,2597],42),
            ([2154,1500,2280,2600,2592],44),(HIGH,40)]
