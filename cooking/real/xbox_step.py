"""RB+A/B: single base-Z step. Stick travel retains the normal Xbox frames."""
import time
import numpy as np
from .gamepad_control import BTN_TR
from .xbox_frames import FrameSelector


class StepSelector(FrameSelector):
    def __init__(self):
        super().__init__()
        self.tag = None
        self.finished = None
        self.armed = False
        self.blocked = True

    def cancel(self):
        self.tag = None
        self.armed = self.ready = False
        self.blocked = True
        return 'release', np.zeros(6)

    def tick(self, pad, mapping, connected):
        if not connected:
            self.cancel()
            return super().tick(pad, mapping, False)
        held = {k for k,v in pad.buttons.items() if v}
        down = {k for k,v,init in pad.button_events if v and not init}
        neutral = not mapping.action(pad.axes).any()
        if BTN_TR not in held:
            self.tag = None
            self.armed = False
            self.blocked = not (neutral and not held and not down)
            return super().tick(pad, mapping, True)
        if self.blocked or any(k==BTN_TR and not v for k,v,_ in pad.button_events):
            return self.cancel()
        keys = (held|down)-{BTN_TR}
        if self.tag:
            if not neutral or not keys <= {self.key} or down & {304,305}:
                return self.cancel()
            if self.finished == self.tag:
                self.tag = None
                self.armed = False
                return '步距指令结束', np.zeros(6)
            if time.monotonic()-self.started > 4:
                return self.cancel()
        elif keys & {304,305}:
            if not down and neutral and keys == {getattr(self,'key',None)}:
                return '松开动作键', np.zeros(6)
            if not (self.ready and self.armed and neutral and len(keys)==1 and keys <= down):
                return self.cancel()
            self.key = next(iter(keys))
            self.started = time.monotonic()
            self.tag = 'xbox:z5:'+str(time.monotonic_ns())
            self.armed = False
        else:
            mode, action = super().tick(pad, mapping, True)
            self.armed = mode=='human' and neutral and not keys
            return mode, action
        sign = 1 if self.key==304 else -1
        return ('基座 Z+ 5 mm' if sign>0 else '基座 Z- 5 mm'), np.array([0.,0.,sign*.005,0.,0.,0.])
