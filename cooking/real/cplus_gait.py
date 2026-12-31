"""Shared two-half C+ geometry. No device IO."""
import numpy as np
from . import flat_home as home
from .hand_clearance import check_sweep
from .poses.cplus import CPLUS_RAD
from .wuji_cycle import ease
from .wuji_mount import palm_rotation
from .wuji_right import Model
from cooking.sim2real.cplus_position import LIFT_TICKS, DT


def _stroke(u):
    """Cosine velocity ramps over the first/last fifth, constant speed between."""
    u = min(1.,max(0.,u))
    ramp = .2
    t = min(u,1.-u)
    s = (t-ramp*np.sin(np.pi*t/ramp)/np.pi)/2 if t<ramp else t-ramp/2
    s /= 1.-ramp
    return s if u<=.5 else 1.-s


def paths(distance, *, rotation=None, back=None, lift_mm=3):
    if lift_mm not in LIFT_TICKS:
        raise ValueError('抬指高度可选 3、4 或 5 mm')
    stroke = ease if lift_mm==3 else _stroke
    rotation=home.HOME[:3,:3] if rotation is None else np.asarray(rotation)
    back=np.asarray([0.,0.,1.] if back is None else back)
    if back.shape!=(3,) or back[1]!=0. or not np.isclose(np.linalg.norm(back),1.):
        raise ValueError('倒手方向须为水平单位向量')
    q=np.asarray(CPLUS_RAD)
    model=Model()
    palm=palm_rotation(rotation)
    result=np.tile(q,(2,101,1))
    for stage in (0,1):
        for j in range(101):
            u=np.clip((j-20)/60.,0.,1.)
            rise=stroke(j/20)-stroke((j-80)/20)
            for i in (1,2,3):
                active=(i==1)==(stage==0)
                sl=slice(4*i,4*i+4)
                z=(1 if i==1 else -1)*(u if stage==0 else 1-u)*distance/2
                shift=back*z+np.array([0.,lift_mm*rise if active else 0.,0.])
                length=np.linalg.norm(shift)
                if length>1.e-8:
                    model.toward_wrist=palm.T@shift/length
                    a=model.step(i,q[sl],length)
                    offset=palm@(model.fk(i,a)-model.fk(i,q[sl]))
                    if np.linalg.norm(offset-shift)>.025:
                        raise ValueError('指端逆解偏差')
                    result[stage,j,sl]=a
    np.testing.assert_allclose(result[0,-1],result[1,0],atol=1e-8)
    np.testing.assert_array_equal(result[-1,-1],q)
    peak=float(np.degrees(abs(result-q)).max())
    if peak>=8.:
        raise ValueError(f'手指最大变化 {peak:.3f}° 达到原 8° 规划限制')
    if lift_mm!=3:
        steps = np.diff(result,axis=1)[:,np.r_[0:20,80:100]]
        peak_rate = np.degrees(np.max(abs(steps)))*20/(DT*LIFT_TICKS[lift_mm])
        if peak_rate>27.:
            raise ValueError(f'抬落目标速度 {peak_rate:.2f}°/s 超过 27°/s，请降低高度')
    check_sweep(np.concatenate([np.tile(q,(1,101,1)),result]),rotation)
    return result,peak
