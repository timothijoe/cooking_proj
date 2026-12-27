from types import SimpleNamespace
import numpy as np
from cooking.real.xbox_frames import FrameSelector
from cooking.real.gamepad_control import Mapping, BTN_TR, ABS_HAT0Y, ABS_X, ABS_RY

def tick(s, keys=(), axes=None, connected=True):
    pad = SimpleNamespace(buttons=dict.fromkeys(keys,True),axes=axes or {},
                          button_events=[(k,True,False) for k in keys])
    return s.tick(pad, Mapping(), connected)[1]

def test_axes():
    s = FrameSelector()
    tick(s)
    for key, frame, axis in [(304,'body',1),(305,'flange',2),(310,'base',2)]:
        assert not tick(s,[key]).any()
        assert s.frame == frame
        tick(s)
        v = tick(s,[BTN_TR],{ABS_HAT0Y:-1})
        assert v[axis] > 0 and np.count_nonzero(v) == 1
        tick(s)

def test_neutral():
    s = FrameSelector()
    for keys, axes in [([304,305],{}),([305,BTN_TR],{}),([304],{ABS_X:1})]:
        tick(s)
        assert not tick(s,keys,axes).any()
        assert s.frame == 'base'
        assert not tick(s,[BTN_TR],{ABS_RY:1}).any()
    tick(s)
    tick(s,connected=False)
    assert not tick(s,[BTN_TR],{ABS_RY:1}).any()

def test_xbox_speed_limits():
    m = Mapping(hz=10, translation_m_s=.005, rotation_rad_s=np.deg2rad(2))
    s = FrameSelector()
    tick(s)
    for frame in [304,305,310]:
        tick(s,[frame])
        tick(s)
        old = s.frame
        for key, speed in [(315,2),(315,2),(314,1)]:
            assert not tick(s,[key]).any()
            assert s.speed == speed and s.frame == old
            assert not tick(s,[BTN_TR],{ABS_X:1}).any()
            tick(s)
            pad = SimpleNamespace(buttons={BTN_TR:True},button_events=[],
                                  axes={ABS_RY:1,ABS_HAT0Y:1,ABS_X:1})
            v = s.tick(pad,m,True)[1]
            assert np.isclose(np.linalg.norm(v[:3])*10000,5*speed)
            assert np.isclose(np.rad2deg(np.linalg.norm(v[3:]))*10,2*speed)
            tick(s)

def test_speed_interlocks():
    s = FrameSelector()
    assert s.speed == 1
    for keys, axes in [([314,315],{}),([315,BTN_TR],{}),([304,315],{}),([315],{ABS_X:1})]:
        tick(s)
        assert not tick(s,keys,axes).any()
        assert s.speed == 1 and s.frame == 'base'
    tick(s)
    tick(s,[315])
    tick(s,connected=False)
    assert s.speed == 1
