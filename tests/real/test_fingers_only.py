from types import SimpleNamespace

import numpy as np
import pytest

from cooking.real import fingers_only as f
from cooking.real.poses import right_standard, cplus

ref = right_standard()
q = np.array(ref['right_hand']['q_rad'])
R = np.array(ref['tcp_pose'])[:3,:3]


def test_only_one_group_at_a_time():
    x,y = f.plan(q,R)
    np.testing.assert_array_equal(x[-1],y[0])
    np.testing.assert_allclose(x[:,8:],np.tile(q[8:],(101,1)))
    np.testing.assert_allclose(y[:,:8],np.tile(x[-1,:8],(101,1)))
    for path in (x,y):
        np.testing.assert_allclose(path[:,16:],np.tile(q[16:],(101,1)))
        assert abs(path-q).max() < np.deg2rad(8)
    model=f.Model()
    for i in (1,2,3):
        sl=slice(4*i,4*i+4)
        path=x if i==1 else y
        for k,goal in [(30,[0,3,0]),(70,[0,3,2.5]),(100,[0,0,2.5])]:
            delta=model.fk(i,path[k,sl])-model.fk(i,q[sl])
            np.testing.assert_allclose(f.palm_rotation(R)@delta,goal,atol=.025)


def test_unreviewed_start():
    with pytest.raises(RuntimeError):
        f.plan(q+.05,R)


def test_wrist_monitor():
    def fb():
        return dict(valid=True,arm='B',control_armed=True,calib_mode='identity',
                    frame='sdk_base',pose_unit='mm',host_ns=1,rt_frame=1,
                    controller_state=dict(cur=2,cmd=2,err=0),
                    controller_tool=dict(tool_kine=[0]*6,tool_dyna=f.pair.TOOL),
                    tcp_pose=np.array(ref['tcp_pose']),reference_tcp_pose=ref['tcp_pose'],
                    schema='omi-sdk04-feedback-v1',q_deg=ref['q_deg'])
    v=f.StationaryArm()
    v.verify(fb(),(1,0,0),2)
    with pytest.raises(RuntimeError):
        v.verify(fb(),(1,0,0),3)
    for pubs in ((2,0,0),(1,1,0),(1,0,1)):
        with pytest.raises(RuntimeError):
            f.StationaryArm().verify(fb(),pubs,2)
    with pytest.raises(RuntimeError):
        f.StationaryArm().verify(fb(),(1,0,0),100_000_000)
    moved=fb()
    moved['rt_frame']=2
    moved['tcp_pose'][0,3]+=1.1
    with pytest.raises(RuntimeError):
        v.verify(moved,(1,0,0),3)


@pytest.mark.parametrize('event',['release','wrong','repeat','early','lag','tracking','enable_error','success'])
def test_lifecycle(monkeypatch,event):
    clock=[0.]
    start=f.RB
    x,y=f.KEYS
    commands=[]
    on=[]
    off=[]
    close=[]
    state=[0]
    def buttons(pad):
        n=state[0]
        state[0]+=1
        if n==0:return set(),set()
        if n==1:return {start},{start}
        if event=='release' and n==32:raise RuntimeError('松键')
        if event=='lag' and n==32:clock[0]+=.2
        if event=='early' and n==3:return {start,x},{x}
        if n==9 or (n==15 and event=='repeat'):
            key=y if event=='wrong' else x
            return {start,key},{key}
        if n==355:return {start,y},{y}
        return {start},set()
    def enable(joints):
        on.append(joints)
        if event=='enable_error':raise RuntimeError('enable failure')
    pub=SimpleNamespace(send=lambda js:commands.append(np.array([v.position for v in js])),
                        close=lambda:close.append(1))
    h=SimpleNamespace(joint_command=lambda:SimpleNamespace(publish=lambda:pub),
                      enable=enable,disable=lambda joints:off.append(joints))
    def actual(*_):
        if event=='tracking' and state[0]>20:return q+.1
        return commands[-1] if commands else q
    def sample():
        clock[0]+=.01
        return R
    monkeypatch.setattr(f,'buttons',buttons)
    monkeypatch.setattr(f.hand,'status',lambda *a,**k:None)
    monkeypatch.setattr(f.hand,'position',actual)
    monkeypatch.setattr(f,'time',SimpleNamespace(monotonic=lambda:clock[0]))
    original=f.segment
    monkeypatch.setattr(f,'segment',lambda *args:original(*args,clock=lambda:clock[0]))
    args=(h,None,None,SimpleNamespace(rb_released=False),sample)
    if event=='success':
        f.trial(*args)
        np.testing.assert_allclose(commands[-1],f.plan(q,R)[-1,-1])
    else:
        with pytest.raises(RuntimeError):
            f.trial(*args)
    assert off==[[0]*4+[1]*12+[0]*4] and close==[1]
    if event=='early':assert not on and not commands
    else:assert on==off
    if commands:
        assert np.max(np.abs(np.diff(np.stack([q]+commands),axis=0))) <= .001500001
        assert np.all(np.stack(commands)[:,:4]==q[:4])
        assert np.all(np.stack(commands)[:,16:]==q[16:])


def test_release_and_repress_in_same_poll(monkeypatch):
    pad=SimpleNamespace(rb_released=True)
    monkeypatch.setattr(f,'buttons',lambda p:({f.RB},set()))
    with pytest.raises(RuntimeError):
        f.guarded(pad)


def test_full_preset_and_fixed_wrist_walk():
    a, x, y = f.plan(q, R, cplus=True)
    np.testing.assert_array_equal(a[0], q)
    np.testing.assert_array_equal(a[-1], f.CPLUS_RAD)
    np.testing.assert_array_equal(a[-1], x[0])
    np.testing.assert_array_equal(x[-1], y[0])
    assert np.all(np.diff(a, axis=0)*(a[-1]-q) >= 0)
    assert np.degrees(abs(np.diff(a, axis=0)).max()*100/f.PRESET_S) < 4
    assert 28 < np.degrees(abs(a[-1]-q).max()) < 29
    assert np.degrees(abs(np.stack([x,y])-a[-1]).max()) < 5.
    assert np.all(x[:,8:] == a[-1,8:])
    assert np.all(y[:,:8] == x[-1,:8])
    assert np.all(y[:,16:] == x[-1,16:])
    assert np.all(x[:,:4] == a[-1,:4])
    already = f.plan(a[-1], R, cplus=True)
    assert np.all(already[0] == a[-1])


@pytest.mark.parametrize('event', ['ok','early_x','release_a','timeout_a','thumb','pinky','stalled',
                                   'release_x','release_y','unsettled','wrist','wrong_y','enable_jump'])
def test_cplus_interlocks(monkeypatch, event):
    now = [0.]
    on, off, sent, closed = [], [], [], []
    rb, a, (x,y) = f.RB, f.PRESET_KEY, f.KEYS
    def sample():
        now[0] = round(now[0]+.01, 4)
        if event == 'wrist' and now[0] > 2:
            raise RuntimeError('wrist')
        return R
    def buttons(pad):
        t = now[0]
        if t < .02:
            return set(), set()
        if t == .02:
            return {rb}, {rb}
        if (event, t) in [('release_a',5.), ('release_x',17.), ('release_y',21.)]:
            return set(), set()
        if t == .12 and event != 'timeout_a':
            key = x if event == 'early_x' else a
            return {rb,key}, {key}
        if t == 16. and event != 'timeout_a':
            key = y if event == 'wrong_y' else x
            return {rb,key}, {key}
        if t == 20.:
            return {rb,y}, {y}
        return {rb}, set()
    def position(_):
        actual = sent[-1][1].copy() if sent else q.copy()
        if event == 'enable_jump' and on:
            actual[0] += .03
        if event == 'stalled':
            actual[19] = q[19]
        if event == 'unsettled' and now[0] > 14:
            actual[2] += .02
        if event in ('thumb','pinky') and now[0] >= 17:
            actual[2 if event == 'thumb' else 19] += .02
        return actual
    def status(diag, enabled=False, timeout=None, mask=None):
        if enabled:
            assert mask == [1]*20
    pub = SimpleNamespace(send=lambda js:sent.append((now[0], np.array([v.position for v in js]))),
                          close=lambda:closed.append(True))
    h = SimpleNamespace(joint_command=lambda:SimpleNamespace(publish=lambda:pub),
                        enable=lambda joints=None:on.append(joints),disable=lambda joints=None:off.append(joints))
    monkeypatch.setattr(f,'time',SimpleNamespace(monotonic=lambda:now[0]))
    monkeypatch.setattr(f,'buttons',buttons)
    monkeypatch.setattr(f.hand,'position',position)
    monkeypatch.setattr(f.hand,'status',status)
    args = (h, None, None, SimpleNamespace(rb_released=False), sample)
    if event == 'ok':
        f.trial(*args, cplus=True)
        np.testing.assert_allclose(sent[-1][1], f.plan(q,R,cplus=True)[-1,-1])
        assert now[0] > 23.
    else:
        with pytest.raises(RuntimeError):
            f.trial(*args, cplus=True)
    assert on == off == [None] and closed == [True]
    points = np.stack([v for t,v in sent])
    assert np.all(abs(np.diff(points,axis=0)) <= .001500001)
    assert np.all(np.stack([v for t,v in sent if t <= .12]) == q)
    if event in ('timeout_a','early_x','enable_jump'):
        assert np.all(points == q)
    else:
        approach = np.stack([v for t,v in sent if t < 16.])
        assert np.degrees(abs(np.diff(approach,axis=0)).max()*100) < 4.
        for t,v in sent:
            if t >= 16:
                np.testing.assert_array_equal(v[:4], f.CPLUS_RAD[:4])
                np.testing.assert_array_equal(v[16:], f.CPLUS_RAD[16:])


def test_quick_requires_cplus_same_angles_and_limits():
    with pytest.raises(RuntimeError):
        f.plan(q, R, quick=True)
    normal = f.plan(q,R,cplus=True)
    quick = f.plan(q,R,cplus=True,quick=True)
    np.testing.assert_array_equal(quick, normal)
    assert f.QUICK_PRESET_S == 3. and f.QUICK_STEP_S == .75
    for path, d, v in zip(quick,[3.,.75,.75],[20.,27.,27.]):
        assert np.degrees(abs(np.diff(path,axis=0)).max()*100/d) < v


@pytest.mark.parametrize('dt',[.005,.01,.012,.014,.02,.041])
def test_quick_preserves_phase_under_jitter(dt):
    t = [0.]
    target = q.copy()
    sent = []
    def send(values):
        sent.append((t[0], values.copy()))
    for path,key,duration,settle in zip(f.plan(q,R,cplus=True,quick=True),
                                      [304,*f.KEYS],[3.,.75,.75],[.5,.25,.25]):
        count = [0]
        sent.clear()
        def poll():
            t[0] += dt
            count[0] += 1
            keys = {key} if count[0]==2 else set()
            return keys, keys, target.copy()
        if dt == .02:
            with pytest.raises(RuntimeError, match='到位超时'):
                f.segment(path,key,target,poll,send,clock=lambda:t[0],full=True,quick=True)
            assert t[0] < 6.1
            return
        if dt >= .04:
            with pytest.raises(RuntimeError, match='更新超时'):
                f.segment(path,key,target,poll,send,clock=lambda:t[0],full=True,quick=True)
            assert not sent
            return
        f.segment(path,key,target,poll,send,clock=lambda:t[0],full=True,quick=True)
        expected = duration*max(1.,dt/.010)+settle
        assert abs(t[0]-sent[1][0]-expected)<3*dt
        actual = np.stack([v for _,v in sent])
        assert abs(np.diff(actual,axis=0)).max() < .0048
        np.testing.assert_allclose(target,path[-1],atol=1e-12)
        for n,v in enumerate(actual[1:]):
            phase = min(n*min(dt,.01)*100/duration,100.)
            i = min(int(phase),99)
            assert abs(v-(path[i]+(phase-i)*(path[i+1]-path[i]))).max()<1e-10


@pytest.mark.parametrize("quick",[False,True])
def test_unrecorded_start_is_replanned(quick):
    current = np.array(cplus.HOVER_1852_RAD)
    current[10] += np.deg2rad(3.)
    a,x,y = f.plan(current,R,cplus=True,quick=quick)
    np.testing.assert_array_equal(a[0],current)
    np.testing.assert_array_equal(a[-1],f.CPLUS_RAD)
    np.testing.assert_array_equal(x[-1],y[0])
    with pytest.raises(RuntimeError):
        f.plan(current,R)


@pytest.mark.parametrize('one_x,event',
    [(False,e) for e in ('ok','changed','release','lag','early','thumb')] +
    [(True,e) for e in ('ok','no_x','early','release_x','release_settle','release_pair',
                         'repeat_x','wrong_y','unsettled','wrist','slow_handoff','held_x',
                         'pinky_087','pinky_101','pinky_hold','ring_087')])
def test_quick_session(monkeypatch, event, one_x):
    current = np.array(cplus.HOVER_1852_RAD)
    ticks = [0]
    enabled, disabled, sent = [],[],[]
    def sample():
        ticks[0]+=1
        if event=='wrist' and ticks[0]==480:
            raise RuntimeError('wrist moved')
        return R
    def buttons(pad):
        t=ticks[0]
        if t==1:
            return set(),set()
        if t==2:
            return {f.RB},{f.RB}
        if (event,t) in [('release',100),('release_x',410),('release_settle',475),('release_pair',515)]:
            return set(), set()
        if t==110 and event=='lag':
            ticks[0]+=5
        key={15:f.PRESET_KEY,385:f.KEYS[0]}.get(t)
        if not one_x and t==500:
            key=f.KEYS[1]
        if event in ('no_x','pinky_101','ring_087') and t==385:
            key=None
        if event=='held_x' and t>385:
            return {f.RB,f.KEYS[0]},set()
        if event=='repeat_x' and t==500:
            key=f.KEYS[0]
        if event=='wrong_y' and t==500:
            key=f.KEYS[1]
        if event=='early' and t==280:
            key=f.KEYS[0]
        if key:
            return {f.RB,key},{key}
        return {f.RB},set()
    def pos(_):
        data=sent[-1].copy() if sent else current.copy()
        if event=='thumb' and ticks[0]>=405:
            data[0]+=.02
        if event=='pinky_087' and ticks[0]>=270:
            data[16]+=np.deg2rad(.87)
        if (event=='pinky_101' and ticks[0]>=270) or (event=='pinky_hold' and ticks[0]>=410):
            data[16]+=np.deg2rad(1.01)
        if event=='ring_087' and ticks[0]>=270:
            data[12]+=np.deg2rad(.87)
        if event=='unsettled' and ticks[0]>=460:
            data[4]+=.02
        return data
    if event=='slow_handoff':
        def slow_print(message, **kwargs):
            if '食指复核通过' in message:
                ticks[0]+=6
        monkeypatch.setattr(f,'print',slow_print,raising=False)
    monkeypatch.setattr(f,'time',SimpleNamespace(monotonic=lambda:ticks[0]*.01))
    monkeypatch.setattr(f,'buttons',buttons)
    monkeypatch.setattr(f.hand,'position',pos)
    monkeypatch.setattr(f.hand,'status',lambda *a,**kw:None)
    pub=SimpleNamespace(send=lambda js:sent.append(np.array([v.position for v in js])),close=lambda:None)
    h=SimpleNamespace(joint_command=lambda:SimpleNamespace(publish=lambda:pub),
                      enable=lambda:enabled.append(1),disable=lambda:disabled.append(1))
    args=(h,None,None,SimpleNamespace(rb_released=False),sample)
    if event in ('ok','pinky_087'):
        f.trial(*args,cplus=True,quick=True,checked=current,one_x=one_x)
        np.testing.assert_allclose(sent[-1],f.plan(current,R,cplus=True,quick=True)[-1,-1])
        if one_x:
            assert 586 <= ticks[0] <= 591
            walk = np.stack(sent)[370:]
            second = np.flatnonzero(abs(walk[:,8:16]-f.CPLUS_RAD[8:16]).max(axis=1)>1e-8)
            assert len(second)>0
            # The index must have reached its final command and spent at least
            # 0.25 seconds there before the other two fingers can leave C+.
            assert np.all(walk[second[0]-25:,4:8]==walk[-1,4:8])
            assert np.all(walk[:, :4]==f.CPLUS_RAD[:4])
            assert np.all(walk[:,16:]==f.CPLUS_RAD[16:])
        else:
            assert 600 <= ticks[0] <= 605
    else:
        with pytest.raises(RuntimeError) as exc:
            f.trial(*args,cplus=True,quick=True,checked=q if event=='changed' else current,one_x=one_x)
        if event in ('pinky_101','ring_087'):
            assert 'A 预摆 到位超时' in str(exc.value)
            assert ('小指 S1' if event=='pinky_101' else '无名指 S1') in str(exc.value)
        if event=='pinky_hold':
            assert '未保持 C+' in str(exc.value) and '小指 S1' in str(exc.value)
    if event=='changed':
        assert not enabled and not disabled and not sent
    else:
        assert enabled==disabled==[1]
        assert abs(np.diff(sent,axis=0)).max() < .0048
        if event in ('no_x','unsettled','held_x','release_x','release_settle','wrist','slow_handoff'):
            assert np.all(np.stack(sent)[370:,8:16]==f.CPLUS_RAD[8:16])
        if event=='no_x':
            np.testing.assert_array_equal(sent[-1],f.CPLUS_RAD)


def test_post_preset_reference_is_only_a_start():
    relaxed = np.asarray(cplus.HOVER_1859_RAD)
    with pytest.raises(RuntimeError):
        f.plan(relaxed,R)
    a,x,y = f.plan(relaxed, R, cplus=True, quick=True)
    np.testing.assert_array_equal(a[0], relaxed)
    np.testing.assert_array_equal(a[-1], f.CPLUS_RAD)
    np.testing.assert_array_equal(x[0], a[-1])
    np.testing.assert_array_equal(y[0], x[-1])


@pytest.mark.parametrize('mode,expected',[
    ('no_key','等待按键超时'), ('held','未检测到松键'),
    ('error','小指 S1'), ('bounce','最长持续 0.'),
    ('tap','已松键')])
def test_preset_timeout_report(mode, expected):
    t = [0]
    target = np.array(cplus.HOVER_1859_RAD)
    a = f.plan(target,R,cplus=True,quick=True)[0]
    def poll():
        t[0] += 1
        held,down = set(),set()
        if t[0]==3 and mode!='no_key':
            down={f.PRESET_KEY}
        if (down and mode!='tap') or (mode=='held' and t[0]>=3):
            held={f.PRESET_KEY}
        actual=target.copy()
        if mode in ('error','tap') or (mode=='bounce' and t[0]%30==0):
            actual[16]+=.02
        return held,down,actual
    with pytest.raises(RuntimeError, match=expected) as exc:
        f.segment(a,f.PRESET_KEY,target,poll,lambda v:None,
                  clock=lambda:t[0]*.01,full=True,quick=True)
    if mode=='error':
        assert '已松键' in str(exc.value) and '+1.15°' in str(exc.value)


@pytest.mark.parametrize('key',[f.RB, f.PRESET_KEY, *f.KEYS])
def test_preflight_restarts_after_early_button(monkeypatch, capsys, key):
    tick = [0]
    def sample():
        tick[0] += 1
    def buttons(_):
        if tick[0] == 90:
            return set(), {key}  # tap between polls
        if 110 <= tick[0] <= 125:
            return {f.RB}, set()
        if tick[0] == 227:
            return {f.RB}, {f.RB}  # too early, before ready prompt
        if tick[0] == 228:
            return {f.RB}, set()
        if tick[0] == 230:
            return {f.RB}, {f.RB}
        return set(), set()
    monkeypatch.setattr(f,'time',SimpleNamespace(monotonic=lambda:tick[0]*.01))
    monkeypatch.setattr(f,'buttons',buttons)
    monkeypatch.setattr(f.hand,'status',lambda *_:None)
    monkeypatch.setattr(f.hand,'position',lambda _:q)
    pad = SimpleNamespace(rb_released=False)
    intervals=f.neutral_preflight(pad,sample,None,None,q,True)
    np.testing.assert_allclose(intervals,np.full(100,.01))
    assert tick[0]==226
    f.wait_rb(pad,sample,None,None)
    assert tick[0]==230
    output=capsys.readouterr().out
    assert '预检检测到 RB' in output
    assert output.count('手柄就绪，现在单独按住 RB')==1


@pytest.mark.parametrize('fault',['held','posture','disconnect'])
def test_preflight_stops_without_arming(monkeypatch, fault):
    tick = [0]
    def sample():
        tick[0] += 1
    def buttons(_):
        if fault=='disconnect':
            raise RuntimeError('手柄断开')
        return {f.RB},set()
    monkeypatch.setattr(f,'time',SimpleNamespace(monotonic=lambda:tick[0]*.5))
    monkeypatch.setattr(f,'buttons',buttons)
    monkeypatch.setattr(f.hand,'status',lambda *_:None)
    monkeypatch.setattr(f.hand,'position',lambda _:q+.02 if fault=='posture' else q)
    expected={'held':'等待松键超时','posture':'手型变化','disconnect':'手柄断开'}
    with pytest.raises(RuntimeError,match=expected[fault]):
        f.neutral_preflight(None,sample,None,None,q,True)


def test_pinky_exception_only_on_one_x():
    default=f.settle_limits(True,False)
    one_x=f.settle_limits(True,True)
    assert ref['right_hand']['joint_names'][16]=='r_pinky_mcp_flex'
    np.testing.assert_array_equal(default,np.full(20,.015))
    np.testing.assert_array_equal(np.flatnonzero(one_x!=default),[16])
    assert one_x[16]==np.deg2rad(1.)


def test_manual_index_pinky_start_checked_as_measured():
    actual = np.array(cplus.HOVER_1908_RAD)
    actual[6] += np.deg2rad(1.2)
    actual[16] -= np.deg2rad(1.1)
    approach,x,y = f.plan(actual,R,cplus=True,quick=True)
    np.testing.assert_array_equal(approach[0],actual)
    np.testing.assert_array_equal(approach[-1],f.CPLUS_RAD)
    np.testing.assert_array_equal(x[-1],y[0])


def test_intermediate_collision_rejected_even_with_clear_endpoints():
    from cooking.real.hand_clearance import check_sweep
    current = np.array(f.CPLUS_RAD)
    current[4:12] += np.deg2rad([16,20,-10,-22,-16,-23,-3,-24])
    check_sweep(np.tile(current,(3,101,1)),R)
    with pytest.raises(RuntimeError,match=r'A 预摆 [1-9][0-9]\.[0-9]% 模型间距不足'):
        f.plan(current,R,cplus=True,quick=True)


@pytest.mark.parametrize('index,change,reason',[
    (5,20.,'模型间距不足'),(16,31.,'30°'),(8,np.nan,'反馈无效')])
def test_auto_refuses_invalid_start(index,change,reason):
    current = np.array(f.CPLUS_RAD)
    current[index]+=np.deg2rad(change)
    with pytest.raises(RuntimeError, match=reason):
        f.plan(current,R,cplus=True,quick=True)


def test_auto_rejects_low_hand_before_enable(monkeypatch):
    from cooking.real import hand_clearance
    monkeypatch.setattr(hand_clearance,'SPONGE_Z_MM',160.)
    with pytest.raises(RuntimeError, match='模型净空'):
        f.plan(q,R,cplus=True,quick=True)


def test_auto_checks_before_publishing(monkeypatch):
    bad = np.array(f.CPLUS_RAD)
    bad[5] += np.deg2rad(20.)
    monkeypatch.setattr(f,'wait_rb',lambda *_:None)
    monkeypatch.setattr(f.hand,'position',lambda _:bad)
    h=SimpleNamespace(joint_command=lambda:pytest.fail('unexpected command stream'),
                      enable=lambda:pytest.fail('unexpected enable'))
    with pytest.raises(RuntimeError, match='模型间距不足'):
        f.trial(h,None,None,SimpleNamespace(),lambda:R,cplus=True,quick=True,
                one_x=True,checked=bad)


def test_repeat_return_path_is_closed_and_checked(monkeypatch):
    checked = []
    real = f.check_sweep
    def audit(paths,rot):
        checked.append(paths.copy())
        return real(paths,rot)
    monkeypatch.setattr(f,'check_sweep',audit)
    paths=f.plan(q,R,cplus=True,quick=True,repeat=True)
    np.testing.assert_array_equal(checked[0],paths)
    a,x,y,back=paths
    for first,second in ((a,x),(x,y),(y,back),(back,x)):
        np.testing.assert_array_equal(first[-1],second[0])
    assert np.all(back[:,:4]==f.CPLUS_RAD[:4])
    assert np.all(back[:,16:]==f.CPLUS_RAD[16:])
    assert np.all(np.diff(back,axis=0)*(back[-1]-back[0])>=0)
    assert abs(np.diff(back,axis=0)).max()*100/f.QUICK_STEP_S < np.deg2rad(27.)


@pytest.mark.parametrize('case',['ten','release_index','release_pair','release_return',
                                'double','early_return','hold','timeout','return_drift'])
def test_one_press_per_closed_cycle(monkeypatch,case,capsys):
    ticks=[0]
    current=np.array(cplus.HOVER_1908_RAD)
    sent,enabled,disabled=[],[],[]
    x=f.KEYS[0]
    def sample():
        ticks[0]+=1
        return R
    def buttons(pad):
        t=ticks[0]
        if t==1:
            return set(),set()
        if t==2:
            return {f.RB},{f.RB}
        if t==15:
            return {f.RB,304},{304}
        stop={'release_index':420,'release_pair':520,'release_return':630,'ten':3900}
        if t==stop.get(case):
            return set(),set()
        if t==385 or (case=='ten' and t in range(735,3885,350)):
            return {f.RB,x},{x}
        if (case,t) in [('double',400),('early_return',620)]:
            return {f.RB,x},{x}
        if case=='hold' and t>385:
            return {f.RB,x},set()
        return {f.RB},set()
    def position(_):
        values=sent[-1][1].copy() if sent else current.copy()
        if case=='return_drift' and ticks[0]>=615:
            values[12]+=.02
        return values
    monkeypatch.setattr(f,'time',SimpleNamespace(monotonic=lambda:ticks[0]*.01))
    monkeypatch.setattr(f,'buttons',buttons)
    monkeypatch.setattr(f.hand,'position',position)
    monkeypatch.setattr(f.hand,'status',lambda *a,**kw:None)
    pub=SimpleNamespace(send=lambda js:sent.append((ticks[0],np.array([v.position for v in js]))),close=lambda:None)
    h=SimpleNamespace(joint_command=lambda:SimpleNamespace(publish=lambda:pub),
                      enable=lambda:enabled.append(1),disable=lambda:disabled.append(1))
    def run():
        f.trial(h,None,None,SimpleNamespace(rb_released=False),sample,cplus=True,
                quick=True,checked=current,one_x=True,repeat=True)
    if case.startswith('release') or case=='ten':
        run()
        assert sent[-1][0]<ticks[0]
    else:
        with pytest.raises(RuntimeError):
            run()
    assert enabled==disabled==[1]
    assert np.max(abs(np.diff([v for t,v in sent],axis=0)))<.004800001
    output=capsys.readouterr().out
    assert '已回读确认右手失能' in output
    assert output.count('轮完成，已回到 C+')==({'ten':10,'timeout':1}.get(case,0))
    if case=='ten':
        for start in range(385,3885,350):
            trajectory=np.stack([v for t,v in sent if start<=t<start+350])
            np.testing.assert_array_equal(trajectory[0],f.CPLUS_RAD)
            np.testing.assert_array_equal(trajectory[-1],f.CPLUS_RAD)
            assert np.max(abs(trajectory[:,4:8]-f.CPLUS_RAD[4:8]))>.03
            assert np.max(abs(trajectory[:,8:16]-f.CPLUS_RAD[8:16]))>.03
            assert np.all(trajectory[:, :4]==f.CPLUS_RAD[:4])
            assert np.all(trajectory[:,16:]==f.CPLUS_RAD[16:])
    if case=='hold':
        assert np.all(np.stack([v for t,v in sent if t>385])[:,8:16]==f.CPLUS_RAD[8:16])


@pytest.mark.parametrize('axis,value,label', [
    (0,.16,'左摇杆左右'), (1,-.16,'左摇杆上下'), (2,-.8,'LT'), (5,0.,'RT'),
    (3,-.21,'右摇杆左右'), (4,.24,'右摇杆上下'), (16,-1.,'方向键左右'), (17,1.,'方向键上下')])
def test_idle_axes_must_recenter_before_fresh_window(monkeypatch, capsys, axis, value, label):
    tick = [0]
    pad = SimpleNamespace(poll=lambda:True, button_map=[f.RB,*f.KEYS,f.PRESET_KEY],
                          axes={}, buttons={}, button_events=[], cplus=True)
    def sample():
        tick[0] += 1
        pad.axes = {2:-1.,5:-1.}
        if 80 <= tick[0] <= 84:
            pad.axes[axis] = value
    monkeypatch.setattr(f,'time',SimpleNamespace(monotonic=lambda:tick[0]*.01))
    monkeypatch.setattr(f.hand,'status',lambda *_:None)
    monkeypatch.setattr(f.hand,'position',lambda _:q)
    intervals = f.neutral_preflight(pad,sample,None,None,q,True)
    np.testing.assert_allclose(intervals,np.full(100,.01))
    assert tick[0] == 185
    assert capsys.readouterr().out.count(f'{label} {value:+.3f}') == 1
    pad.buttons = {f.RB: True}
    pad.axes[axis] = value
    with pytest.raises(f.OffCenter,match=label):
        f.guarded(pad)


def test_height_diagonal_preserves_rb_and_trigger_guards():
    pad = SimpleNamespace(poll=lambda:True, button_map=[f.RB,*f.KEYS],
                          axes={16:-1.,17:1.}, buttons={f.RB:True},
                          button_events=[], height_active=True)
    assert f.guarded(pad)==(set(),set())
    pad.button_events = [(f.RB,False,False),(f.RB,True,False)]
    with pytest.raises(f.ReleasedRB):
        f.guarded(pad)
    pad.button_events = []
    pad.axes[5] = 0.
    with pytest.raises(f.OffCenter,match='RT'):
        f.guarded(pad)
    pad.axes[5] = -1.
    pad.height_active = False
    with pytest.raises(f.OffCenter,match='方向键左右'):
        f.guarded(pad)


@pytest.mark.parametrize('case', ['fresh', 'held', 'drift', 'disconnect'])
def test_wait_rb_recovers_only_after_neutral_and_fresh_press(monkeypatch,capsys,case):
    tick = [0]
    pad = SimpleNamespace(button_map=[f.RB,*f.KEYS,f.PRESET_KEY], cplus=True)
    def poll():
        t = tick[0]
        pad.axes = {0: -.192 if t in (2,3) or (case=='drift' and t>=2) else 0., 2:-1., 5:-1.}
        pad.buttons = {f.RB: t in (2,3,4,6,11) or (case=='held' and t>=2)}
        pad.button_events = [(f.RB,1,False)] if t in (2,6,11) and not (case=='held' and t>2) else []
        return case!='disconnect' or t<4
    pad.poll = poll
    def sample():
        tick[0] += 1
    monkeypatch.setattr(f,'time',SimpleNamespace(monotonic=lambda:tick[0]*.1))
    monkeypatch.setattr(f.hand,'status',lambda *_:None)
    monkeypatch.setattr(f.hand,'position',lambda _:q)
    if case=='fresh':
        f.wait_rb(pad,sample,None,None)
        assert tick[0] == 11
        output = capsys.readouterr().out
        assert output.count('手柄就绪，现在单独按住 RB') == 2
        assert output.count('左摇杆左右 -0.192') == 1
    else:
        with pytest.raises(RuntimeError,match='手柄断开' if case=='disconnect' else '等待 RB 超时'):
            f.wait_rb(pad,sample,None,None)
