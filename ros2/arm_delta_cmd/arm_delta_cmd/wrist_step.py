"""Pure finite wrist references shared by the ROS receiver and offline simulation."""

WALK_SECONDS = 2.35


class ZStep:
    """One finite reference displacement per press, independent of heartbeat count."""
    def __init__(self):
        self.tag = self.done = None
        self.left = 0
        self.last_id = 0

    def accept(self, label, data, hz, running):
        walk = label.startswith('xbox:walk:')
        if not walk and not label.startswith('xbox:z5:'):
            return False
        suffix = label.split(':',2)[2]
        if walk:
            if list(data) != [0,0,2.5,0,0,0]:
                return False
        elif list(data) not in ([0,0,5,0,0,0],[0,0,-5,0,0,0]):
            return False
        if not suffix.isdecimal() or len(suffix)>20:
            return False
        if self.tag == label:
            return running and self.left>0 and self.mm == data[2]
        if running or int(suffix)<=self.last_id:
            return False
        self.last_id = int(suffix)
        self.tag = label
        self.origin = None
        self.mm = float(data[2])
        self.walk = walk
        self.left = self.count = max(1,round(hz*(WALK_SECONDS if walk else 1)))
        return True

    def advance(self):
        self.left -= 1
        return self.mm*(self.count-self.left)/self.count

    def translation(self):
        z = self.advance()
        if not self.walk:
            return [0.,0.,z]
        u = z/2.5
        def ease(x):
            x = min(1.,max(0.,x))
            return x**3*(10+x*(-15+6*x))
        return [0.,1.625*(ease(u/.3)-ease((u-.7)/.3)),2.5*ease((u-.3)/.4)]

    def cancel(self):
        self.left = 0
        self.tag = None
