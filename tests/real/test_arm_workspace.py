import sys
from pathlib import Path
import numpy as np
import pytest
from cooking.real.arm_workspace import review, EXAMPLE

def test_full_span():
    y, sdk, body, radius = review(EXAMPLE)
    assert len(y)==81 and y[0]==-400 and y[-1]==400
    assert np.allclose(np.diff(sdk,axis=0),[0,0,-10])
    assert np.allclose(sdk[40],EXAMPLE)
    assert np.allclose(body,y-211.039)
    assert radius.max()==radius[0]

def test_center():
    assert np.allclose(review([1,2,3])[1][40],[1,2,3])
    with pytest.raises(ValueError):review([0,np.nan,0])

def test_local_chain():
    from cooking.real.arm_reach import LocalChain
    j=np.zeros((6,7))
    j[5,:]=1
    j[1,0]=.5
    data=dict(arm='B',calib_mode='identity',frame='sdk_base',pose_unit='mm',
              jacobian_rows='v_m_per_rad,w_rad_per_rad',jacobian=j,
              tcp_pose=np.eye(4),q_deg=np.zeros(7))
    chain=LocalChain(data)
    x,r=chain.fk(np.r_[np.pi/2,np.zeros(6)])
    assert np.allclose(x,[-.5,.5,0])
    assert np.allclose(r,[[0,-1,0],[1,0,0],[0,0,1]])
    assert chain.sweep(1)[0]==0
    j[2,0]=.1
    with pytest.raises(ValueError):LocalChain(data)
