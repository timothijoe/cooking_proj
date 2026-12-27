"""Right arm with TCP at the wrist flange. Select a frame or speed only from neutral."""
import numpy as np
from .gamepad_control import BTN_TR

KEYS = {304: 'body', 305: 'flange', 310: 'base'}
SPEED_KEYS = {314: 1, 315: 2}  # Xbox 360 Back / Start
SELECTORS = KEYS.keys() | SPEED_KEYS.keys()
NAMES = {'body': '机器人本体', 'flange': '末端法兰', 'base': '右臂基座'}

class FrameSelector:
    def __init__(self):
        self.frame = 'base'
        self.speed = 1
        self.ready = False

    def tick(self, pad, mapping, connected):
        zero = np.zeros(6)
        if not connected:
            self.speed = 1
            self.ready = False
            return 'disconnected', zero
        action = mapping.action(pad.axes)
        rb = pad.buttons.get(BTN_TR, False)
        pressed = {k for k, down, initial in pad.button_events if down and not initial}
        keys = (pressed | {k for k, down in pad.buttons.items() if down}) & SELECTORS
        if keys:
            if (self.ready and not rb and BTN_TR not in pressed and not action.any()
                    and len(keys) == 1 and keys <= pressed):
                key = next(iter(keys))
                if key in SPEED_KEYS:
                    self.speed = SPEED_KEYS[key]
                else:
                    self.frame = KEYS[key]
            self.ready = False
            return 'release', zero
        if not rb:
            self.ready = not action.any()
            return 'idle', zero
        if not self.ready:
            return 'release', zero
        if self.frame == 'body':
            # R(Base_R <- base_link) = Rx(-90 deg), applied before ABC conversion.
            action = action[[0, 2, 1, 3, 5, 4]] * [1,1,-1,1,1,-1]
        return 'human', action * self.speed
