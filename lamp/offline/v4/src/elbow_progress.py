"""Additional stall guard for a loaded elbow moving towards lower ticks.
The guard can only inhibit new commands. It cannot declare a pose safe.
"""
class ElbowProgress:
    def __init__(self,hold_on_stall=None):
        self.hold_on_stall=hold_on_stall
        self.last=None
        self.latched=False
        self.since=None
        self.frozen=False

    def observe(self,t,pos,goal,load):
        if self.latched:return False
        if self.last is not None and t<=self.last:
            self.latched=True
            return False
        # Ignore command-free gaps when measuring time spent pulling.
        # Never let a break reset the position/load baseline or a latched trip.
        if self.last is not None and t-self.last>.08:
            self.frozen=True
        if self.last is None or goal>self.goal or pos<=self.anchor-2:
            self.anchor=pos
            self.initial_goal=goal
            self.initial_load=load
            self.since=None
            self.frozen=False
        elif goal<self.initial_goal and self.since is None:
            self.since=t
        elif self.since is not None and self.frozen:
            self.since+=t-self.last
        if self.last is not None and goal!=self.goal:self.frozen=False
        self.goal=goal
        self.last=t
        if (self.since is not None and t-self.since>=.50 and
            self.initial_goal-goal>=9 and pos-goal>=52 and
            load>=416 and load-self.initial_load>=60):
            self.latched=not (self.hold_on_stall and self.hold_on_stall(t))
        return not self.latched
