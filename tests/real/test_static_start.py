"""Stationary-offset handling with synthetic B-arm feedback only."""
import numpy as np
import pytest

from cooking.real import flat_home as home

JAC = np.eye(6,7)
JAC[[1,2]]=JAC[[2,1]]
JAC[2,1] = np.degrees(.0082)


def frame(i, z=5.15, bias=-.176, stiffness=3.):
    p = home.HOME.copy()
    p[2,3] += z
    ref = p.copy()
    ref[2,3] += 8.2*bias
    q = home.JOINTS.copy()
    q[1] += z/8.2
    target = q.copy()
    target[1] += bias
    return dict(rt_frame=i, host_ns=10_000_000*i, valid=True,arm='B',control_armed=True,
                controller_state=dict(cur=2,cmd=2,err=0),calib_mode='identity',
                controller_tool=dict(tool_kine=[0.]*6,tool_dyna=home.pair.TOOL,
                                     joint_k=[stiffness]*7,joint_d=[.18]*7),
                frame='sdk_base',pose_unit='mm',tcp_pose=p,reference_tcp_pose=ref,
                controller_cmd_deg=target,q_deg=q,reference_joint_deg=target,
                jacobian_rows='v_m_per_rad,w_rad_per_rad',jacobian=JAC)


def window(n=100):
    w=home.StaticStart(*home.pair.pose(frame(0)))
    for i in range(n):
        w.add(frame(i))
    return w


def start(w,fb):
    p,r=home.pair.pose(fb)
    return home.Return(p,0.,reference=r,window=w)


def tick(task,fb,t):
    p,r=home.pair.pose(fb)
    return task.tick(p,t,reference=r,feedback=fb)


def test_single_frame_stale_and_overshot_rejected():
    with pytest.raises(RuntimeError,match='禁止叠加'):
        start(window(99),frame(98))
    with pytest.raises(RuntimeError,match='禁止叠加'):
        start(window(),frame(99,z=5.16))
    f=frame(99,z=1.2)
    w=home.StaticStart(*home.pair.pose(f))
    for i in range(100):
        w.add(frame(i,z=1.2))
    with pytest.raises(RuntimeError,match='越过目标'):
        start(w,f)


@pytest.mark.parametrize('bad',[frame(99),frame(130),frame(100,stiffness=6.),
                               frame(100,bias=-.201),frame(100,z=5.35)])
def test_invalidates_window(bad):
    w=window()
    with pytest.raises(RuntimeError):
        w.add(bad)
    assert not w.ready


@pytest.mark.parametrize('bad',[frame(99),frame(100,stiffness=6.),frame(100,bias=-.21)])
def test_bad_feedback_after_start_aborts(bad):
    task=start(window(),frame(99))
    with pytest.raises(RuntimeError):
        tick(task,bad,.1)


def test_bound_stalled_position_and_watchdog():
    task=start(window(),frame(99))
    gap=-.176
    for i in range(1,20):
        cmd=tick(task,frame(99+i*10,bias=gap),i/10)
        assert -.1 <= cmd[2] <= 0
        assert abs(gap+cmd[2]*home.RATE*.25/8.2)<.20
        gap+=cmd[2]/8.2
    assert .15 < task.path.sent <= (.20-.005-.176)*8.2
    with pytest.raises(RuntimeError,match='平移没有持续接近'):
        tick(task,frame(299,bias=gap),2.)
    assert not task.done


def test_goal_requires_measured_arrival_and_continuous_verification():
    task=start(window(),frame(99))
    z=5.15
    for i in range(1,250):
        cmd=tick(task,frame(99+i*10,z=z),i/10)
        if z>home.TOL_MM:
            assert not task.done
        assert task.path.lag<1.e-9
        z+=cmd[2]
        if task.done:
            break
    assert task.done and z<=home.TOL_MM and i/10-task.stop>=.6


def test_large_static_start_keeps_new_lag_guards():
    task=start(window(),frame(99))
    f=frame(109)
    f['reference_tcp_pose'][0,3]+=.88
    f['controller_cmd_deg'][0]+=.88/np.radians(1000.)
    with pytest.raises(RuntimeError,match='新增跟踪偏差'):
        tick(task,f,.1)


@pytest.mark.parametrize('change',['release','kd','j2'])
def test_held_start_and_stop_through_sender(change):
    from types import SimpleNamespace
    w=window()
    trace=home.RetreatTrace(retreat=False)
    sent=[]
    t=[0]
    pad=SimpleNamespace(button_map=[home.RB,home.LB],axes={},buttons={})
    def sample():
        t[0]+=1
        gap=-.21 if change=='j2' and t[0]==5 else -.176
        kd=6. if change=='kd' and t[0]==5 else 3.
        sample.feedback=frame(99+t[0]*10,bias=gap,stiffness=kd)
        return sample.feedback['tcp_pose']
    def poll():
        events={2:[(home.RB,1,False)],3:[(home.LB,1,False)]}
        if change=='release':
            events[5]=[(home.LB,0,False)]
        pad.button_events=events.get(t[0],[])
        for k,v,_ in pad.button_events:
            pad.buttons[k]=v
        return True
    pad.poll=poll
    with pytest.raises(RuntimeError,match={'release':'松开','kd':'刚度','j2':'J2'}[change]):
        home.run(sample,pad,sent.append,lambda:True,origin=frame(0)['tcp_pose'],
                 clock=lambda:t[0]*.1,sleep=lambda _:None,window=w,trace=trace)
    assert len(sent)==3 and sent[0]==sent[-1]==home.ZERO and sent[1][2]<0.
    assert trace.rows[0]['guarded_start']
    assert trace.rows[0]['static_lead_mm']==pytest.approx(8.2*.176)
    assert trace.rows[1]['added_lag_mm']==0.
