from types import SimpleNamespace
import numpy as np
import pytest
from cooking.real.distance_jog import BASE_TO_BODY, Trigger, plan, solve_sdk04


class FakeTcp:
    def __init__(self, fault=''):
        self.kine = SimpleNamespace(fk=self.fk)
        self.fault = fault

    def fk(self, q):
        t = np.eye(4)
        t[:3,3] = q[:3]
        return t

    def solve_tcp_delta_ik(self,q,dx,rot,frame):
        assert frame == 0 and rot == [0.]*3
        out = np.array(q)
        out[:3] += dx
        if self.fault == 'jump':
            out[6] += 3
        if self.fault == 'drift':
            out[1] += .05
        return self.fault != 'fail', out, None


@pytest.mark.parametrize('key,dy',[('A',-10),('B',10)])
def test_line(key,dy):
    start = np.eye(4)
    start[:3,:3] = BASE_TO_BODY
    start[:3,3] = [455,-195,10]
    line = plan(start,key,start[:3,3])
    assert len(line.times)==601
    assert np.all(line.poses[:,:3,:3]==start[:3,:3])
    assert np.allclose(BASE_TO_BODY@(line.poses[-1,:3,3]-start[:3,3]),[0,dy,0])
    assert line.progress(line.poses[-1])==(10.,0.)
    assert line.speed[0]==line.speed[-1]==0
    assert line.speed.max()==pytest.approx(6.25)
    assert np.all(np.diff(line.poses[:,2,3])*dy<=0)


@pytest.mark.parametrize('fault',['','jump','drift','fail','rate','bounds'])
def test_ik(fault):
    line = plan(np.eye(4),'B',[0]*3)
    bounds = [[-5,5] if fault=='bounds' else [-90,90]]*7
    args=(line,FakeTcp(fault),[0]*7,bounds,[1 if fault=='rate' else 10]*7)
    if fault:
        with pytest.raises(ValueError):solve_sdk04(*args)
    else:
        assert np.allclose(solve_sdk04(*args)[-1],[0,0,-10,0,0,0,0])


def test_reject():
    for key,anchor in [('A',[0,0,-11]),('B',[0,0,13]),('X',[0]*3)]:
        with pytest.raises(ValueError):plan(np.eye(4),key,anchor)
    with pytest.raises(ValueError):plan(np.eye(4)*np.nan,'A',[0]*3)


def test_trigger():
    t=Trigger()
    assert t.update(True,'A') is None
    assert t.update(True,'') is None
    assert t.update(True,'A')=='A'
    assert t.update(True,'B',finished=True) is None
    assert t.update(True,'B') is None
    t.update(True,'')
    assert t.update(True,'B')=='B'
    assert t.update(False,'B')=='cancel'
    assert t.update(True,'B') is None
    assert t.update(True,'AB')=='cancel'
    assert t.update(True,'',connected=False)=='cancel'
    assert t.update(True,'',fault=True)=='cancel'


def test_cursor():
    from cooking.real.distance_jog import Cursor
    line=plan(np.eye(4),'B',[0]*3)
    c=Cursor(line)
    for i in range(600):
        assert c.tick(line.poses[i],rb=True,fresh=True)==i+1
    for _ in range(71):
        assert c.tick(line.poses[-1],rb=True,fresh=True) is None
    assert c.status=='complete'
    for rb,fresh in [(False,True),(True,False)]:
        c=Cursor(line)
        assert c.tick(line.poses[0],rb=rb,fresh=fresh) is None
        assert c.tick(line.poses[0],rb=True,fresh=True) is None
        assert c.status=='cancelled'
    c=Cursor(line)
    for _ in range(601):
        c.tick(line.poses[0],rb=True,fresh=True)
    assert c.status=='deviation'


def test_linear_preview():
    from cooking.real.distance_jog import linear_preview
    fb=dict(jacobian_rows='v_m_per_rad,w_rad_per_rad',jacobian=np.eye(6,7))
    for k,sign in [('A',1),('B',-1)]:
        line=plan(np.eye(4),k,[0]*3)
        assert np.allclose(linear_preview(line,fb),np.rad2deg([0,0,sign*.01,0,0,0,0]))
    fb['jacobian'][2]=0
    with pytest.raises(ValueError):linear_preview(line,fb)
