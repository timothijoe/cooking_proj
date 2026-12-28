import sys
from pathlib import Path
import numpy as np
import pytest
from cooking.real.wrist_level import level


def test_level():
    j=np.zeros((6,7))
    j[4,5]=j[3,6]=1
    t=np.eye(4)
    t[:3,3]=[50,60,70]
    d=dict(jacobian=j,tcp_pose=t,calib_mode='identity',frame='sdk_base',arm='B',
           pose_unit='mm',jacobian_rows='v_m_per_rad,w_rad_per_rad')
    for n in ([1,0,0],[0,0,-1],[1,2,3],[-1,2,-3]):
        angle,goal=level(d,n)
        assert 0<=angle<=90
        np.testing.assert_allclose(goal[:,3],t[:,3])
        r=goal[:3,:3]
        assert np.isclose(np.linalg.det(r),1)
        normal=r[:,0]
        assert np.isclose(abs(normal@n),np.linalg.norm(n))
    with pytest.raises(ValueError):
        level(d,[0,0,0])
    j[3:,6]=[0,1,0]
    with pytest.raises(ValueError,match='J7'):
        level(d,[0,1,0])
