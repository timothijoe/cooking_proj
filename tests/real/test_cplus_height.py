"""Device-free checks of the vertical-only route."""
import pytest
from types import SimpleNamespace

from cooking.real.cplus_height import direction
from ros2.arm_delta_cmd.arm_delta_cmd.cplus_height import HEIGHT, HeightSegment
from ros2.arm_delta_cmd.arm_delta_cmd.position_home import HOME_XYZ


def test_hat_release_even_if_repressed():
    pad = SimpleNamespace(axes={16:0.,17:-1.},hat_events=[])
    assert direction(pad)==1
    pad.hat_events=[(17,0.,False),(17,-1.,False)]
    assert direction(pad) is None
    pad.hat_events=[(16,-1.,False),(16,0.,False)]
    assert direction(pad) is None


@pytest.mark.parametrize('x',[-1.,1.])
@pytest.mark.parametrize('y',[-1.,0.,1.])
def test_side_or_diagonal_cancels_height(x,y):
    assert direction(SimpleNamespace(axes={16:x,17:y})) is None


@pytest.mark.parametrize('axes',[{17:1.},{16:.5,17:1.},{16:1.,17:float('nan')}])
def test_invalid_hat_still_aborts(axes):
    with pytest.raises(RuntimeError,match='方向键反馈无效'):
        direction(SimpleNamespace(axes=axes))


@pytest.mark.parametrize('sign',[-1,1])
def test_height_bound_and_expiry(sign):
    s=HeightSegment()
    pulse=[0.,sign*.02,0.,0.,0.,0.]
    assert not s.accept(HEIGHT+'1:1',[.02,0.,0.,0.,0.,0.],1)
    assert s.accept(HEIGHT+'1:1',pulse,1)
    assert not s.accept(HEIGHT+'1:2',[0.,-sign*.02,0.,0.,0.,0.],2)
    assert not s.accept(HEIGHT+'1:2',[0.,sign*.21,0.,0.,0.,0.],2)
    goal=list(HOME_XYZ)
    goal[1]+=sign*29.949
    delta=s.delta(goal,goal,1,2.,3)
    assert delta==pytest.approx([0.,sign*.001,0.])
    goal[1]+=delta[1]
    assert s.delta(goal,goal,2,2.,4) is None
    with pytest.raises(RuntimeError):
        s.delta(goal,goal,3,2.,60000001)
    with pytest.raises(RuntimeError):
        s.delta(goal,HOME_XYZ,3,2.,5)
    with pytest.raises(RuntimeError):
        s.allowed(goal,goal,HOME_XYZ,6)
    assert s.accept(HEIGHT+'1:7',[0.]*6,7)
    assert not s.accept(HEIGHT+'1:8',pulse,8)
    assert s.accept(HEIGHT+'9:9',pulse,9)


def test_manual_receiver_is_exclusive():
    from ros2.arm_delta_cmd.arm_delta_cmd.cplus_control import feedback, WALK, RETURN
    from ros2.arm_delta_cmd.arm_delta_cmd.cplus_height import MANUAL_HEIGHT
    s = HeightSegment(manual=True)
    assert feedback(s)['height70_v4'] and not feedback(s)['height_v1']
    pulse = [0.,-.02,0.,0.,0.,0.]
    for prefix in (WALK,RETURN,HEIGHT):
        assert not s.accept(prefix+'1:1',pulse,1)
    assert not HeightSegment().accept(MANUAL_HEIGHT+'1:1',pulse,1)
    assert not s.accept(MANUAL_HEIGHT+'1:1',[.01,0.,0.,0.,0.,0.],1)
    assert s.accept(MANUAL_HEIGHT+'1:1',pulse,1)
    with pytest.raises(RuntimeError):
        s.delta(HOME_XYZ,HOME_XYZ,1,.2,60_000_001)


@pytest.mark.parametrize('sign,y,step',[
    (-1,-31.,.010),(-1,-47.5,.010),(-1,-55.,.010),
    (-1,-69.949,.001),(1,-65.,.010),(1,29.949,.001)])
def test_manual_receiver_uses_absolute_y(sign,y,step):
    from ros2.arm_delta_cmd.arm_delta_cmd.cplus_height import MANUAL_HEIGHT
    s = HeightSegment(manual=True)
    p = list(HOME_XYZ)
    p[1] += y
    assert s.accept(MANUAL_HEIGHT+'1:1',[0.,sign*.02,0.,0.,0.,0.],1)
    delta = s.delta(p,p,1,2.,2)
    assert delta == pytest.approx([0.,sign*step,0.])
    target = [x+d for x,d in zip(p,delta)]
    assert s.allowed(p,p,target,3)
    if step == .001:
        assert s.delta(target,target,2,2.,4) is None
    if sign < 0 and y < -50.:
        with pytest.raises(RuntimeError):
            s.allowed(p,p,[p[0],p[1]-.02,p[2]],5)
    for i,offset in [(0,.51),(1,-70.01),(1,30.01),(2,-.51)]:
        bad = list(HOME_XYZ)
        bad[i] += offset
        with pytest.raises(RuntimeError):
            s.check(bad,bad,6)


def test_low_preset_clearance_and_interrupted_step_block_down():
    import numpy as np
    from cooking.real import cplus_height as control
    poses = np.stack([control.home.HOME.copy()]*2)
    poses[:,1,3] -= 60.
    arm = SimpleNamespace(manual_height=True,data=dict(height70_v4=True,once_halves=0,combo_closed=True))
    assert not control.available(arm,poses)
    assert control.available(arm,poses,recovery=True)
    state = control.Height.__new__(control.Height)
    state.arm = arm
    arm.data["once_halves"] = 1
    state.completed = 0
    state.manual = state.recovery = True
    state.ref = -60.
    assert state.at_limit(-1) and not state.at_limit(1)
    arm.data["once_halves"] = 0
    assert not state.at_limit(-1)
    state.recovery = False
    assert not state.at_limit(-1)
    state.ref = -69.80
    assert state.at_limit(-1) and not state.at_limit(1)


def test_low_preset_with_relaxed_fingers_still_needs_model_clearance():
    import numpy as np
    from cooking.real import cplus_height as control
    from cooking.real.hand_clearance import InsufficientHeight
    from cooking.real.poses.cplus import HOVER_1908_RAD
    with pytest.raises(InsufficientHeight):
        control.fingers.plan(HOVER_1908_RAD, control.home.HOME[:3,:3],
            cplus=True,quick=True,coupled=np.tile(control.CPLUS_RAD,(2,101,1)),
            tcp_y_mm=control.home.HOME[1,3]-29.82-.5,height_mode=True)


def test_low_y_cannot_start_return_or_retrigger_x():
    from ros2.arm_delta_cmd.arm_delta_cmd import cplus_control as cc
    from ros2.arm_delta_cmd.arm_delta_cmd.cplus_height import MANUAL_HEIGHT
    from ros2.arm_delta_cmd.arm_delta_cmd.position_home import HOLD
    from cooking.real.flat_home import HOME
    origin = list(HOME_XYZ)
    origin[1] -= 55.
    active = HeightSegment(manual=True)
    active.halves = 1
    assert not cc.route_manual(active,cc.SURFACE_X+'1:1',[.02,0.,0.,0.,0.,0.],1,HOME)
    assert not cc.route_manual(active,MANUAL_HEIGHT+'2:2',[0.,-.02,0.,0.,0.,0.],2,HOME)
    up = cc.route_manual(active,MANUAL_HEIGHT+'3:3',[0.,.02,0.,0.,0.,0.],3,HOME)
    assert up and not cc.route_manual(up,cc.SURFACE_Y+'4:4',HOLD,4,HOME)
    assert cc.route_manual(up,MANUAL_HEIGHT+'3:5',[0.]*6,5,HOME)
    home = cc.route_manual(up,cc.SURFACE_Y+'6:6',HOLD,6,HOME)
    with pytest.raises(RuntimeError,match='高度'):
        home.candidate(cc.HOME_Q,cc.HOME_Q,origin,origin,42,7)


def test_manual_preset_rejects_low_clearance_and_dipping_finger():
    import numpy as np
    from cooking.real import cplus_height as control
    from cooking.real.hand_clearance import check_sweep, InsufficientHeight
    tcp = control.home.HOME
    paths = np.tile(control.CPLUS_RAD,(3,101,1))
    paths[0,0,16] += np.deg2rad(9.122)
    with pytest.raises(InsufficientHeight,match='要求至少'):
        check_sweep(paths,tcp[:3,:3],tcp_y_mm=tcp[1,3]-55.55,manual_preset=True)
    # Even with clearance left, do not let one digit dip as another rises.
    paths[0,0,16] = control.CPLUS_RAD[16]
    paths[0,40,4] += np.deg2rad(.1)
    with pytest.raises(InsufficientHeight,match='食指'):
        check_sweep(paths,tcp[:3,:3],tcp_y_mm=tcp[1,3]-51.,manual_preset=True)


def test_receiver_retains_height_and_limits_ten_presses():
    from cooking.real.flat_home import HOME
    from ros2.arm_delta_cmd.arm_delta_cmd.cplus_control import SurfaceWalk, SURFACE_X
    from ros2.arm_delta_cmd.arm_delta_cmd.cplus_height import MANUAL_ENVELOPE, in_lane
    import math
    s = SurfaceWalk()
    s.set_live_anchor(HOME)
    x,z = s.horizontal
    pulse = [-x*.02,0.,-z*.02,0.,0.,0.]
    start = list(HOME_XYZ)
    start[1] -= 69.8
    assert not s.accept('xbox:cplus-control:surface-x-v2:1:1',pulse,1)
    assert not s.accept('xbox:cplus-control:surface-x-v3:1:1',pulse,1)
    for half in range(20):
        tick = half*10+2
        assert s.accept(f'{SURFACE_X}{tick}:{tick}',pulse,tick)
        pos = [start[0]-2.5*half*x,start[1],start[2]-2.5*half*z]
        assert s.delta(pos,pos,tick,.2,tick)[1]==0.
        assert s.locked_y==start[1]
        s.travel = 2.5
        assert s.accept(f'{SURFACE_X}{tick}:{tick+1}',[0.]*6,tick+1)
    assert not s.accept(f'{SURFACE_X}210:210',pulse,210)
    end = [start[0]-50*x,start[1],start[2]-50*z]
    assert in_lane(end,s.horizontal) and math.dist(end,HOME_XYZ)<MANUAL_ENVELOPE-1.
    assert not in_lane([end[0]-x,end[1],end[2]-z],s.horizontal)
    with pytest.raises(RuntimeError):
        s.check_line([end[0],end[1]+.3,end[2]])


def test_raise_only_rearms_for_wrong_button_but_not_moving_timeout():
    from cooking.real import cplus_height as c
    s = c.Height.__new__(c.Height)
    s.manual = s.recovery = True
    s.arm = SimpleNamespace(data={'combo_closed':True})
    s.y,s.gap,s.tag = -56.,.001,None
    s.check_input(set(),{c.home.LB},.01)
    for key,label in [(c.fingers.PRESET_KEY,'A'),(c.walk.X,'X'),(c.fingers.KEYS[1],'Y')]:
        with pytest.raises(c.RearmHeight,match='动作键 '+label):
            s.check_input(set(),{key},.01)
    with pytest.raises(c.RearmHeight,match='控制周期异常 42.00 ms'):
        s.check_input(set(),set(),.042)
    for tag,closed,gap in [(45,False,.001),(None,False,.001),(None,True,.1)]:
        s.tag,s.gap,s.arm.data['combo_closed'] = tag,gap,closed
        with pytest.raises(RuntimeError,match='控制周期异常') as err:
            s.check_input(set(),set(),.042)
        assert not isinstance(err.value,c.RearmHeight)
    s.recovery = False
    with pytest.raises(RuntimeError,match='控制周期异常') as err:
        s.check_input(set(),set(),.042)
    assert not isinstance(err.value,c.RearmHeight)


def test_resume_from_recorded_retreat_and_reject_partial_strokes():
    from cooking.real import cplus_height as c
    from ros2.arm_delta_cmd.arm_delta_cmd import cplus_control as cc
    from ros2.arm_delta_cmd.arm_delta_cmd.cplus_height import MANUAL_HEIGHT
    x,z = c.FORWARD
    def pos(mm):
        return [HOME_XYZ[0]-mm*x,HOME_XYZ[1]-40.613,HOME_XYZ[2]-mm*z]
    assert c.station(pos(4.908),c.FORWARD)==1
    assert c.station(pos(7.5),c.FORWARD) is None
    assert c.station(pos(50.),c.FORWARD)==10
    active = cc.SurfaceWalk()
    active.set_live_anchor(c.home.HOME)
    active.halves,active.travel = 2,2.2
    assert c.interrupted(dict(once_halves=2,**cc.feedback(active)))
    assert not cc.route_manual(active,MANUAL_HEIGHT+'1:1',[0.,-.02,0.,0.,0.,0.],1,c.home.HOME)
    active.travel = 2.5
    down = cc.route_manual(active,MANUAL_HEIGHT+'2:2',[0.,-.02,0.,0.,0.,0.],2,c.home.HOME)
    assert down and down.halves==2


def test_passive_down_report_uses_hand_geometry_and_segment_state():
    import numpy as np
    from cooking.real import cplus_height as c
    poses = np.stack([c.home.HOME]*2)
    poses[:,1,3] -= 40.613
    assert '预检通过' in c.passive_down_status(dict(once_halves=2),poses,c.CPLUS_RAD)
    assert '整轮终点' in c.passive_down_status(dict(once_halves=1),poses,c.CPLUS_RAD)
    poses[:,1,3] -= 20.
    assert '需大于' in c.passive_down_status(dict(once_halves=2),poses,c.CPLUS_RAD)
    poses[:,1,3] = c.home.HOME[1,3]-69.9
    assert '边界' in c.passive_down_status(dict(once_halves=2),poses,c.CPLUS_RAD)
