"""Offline fixed-pose screening. No limits, collision model or robot output."""
import json
import numpy as np
from cooking.real.distance_jog import array, pose, RIGHT_BASE


class LocalChain:
    def __init__(self, data):
        if (data['arm'],data['calib_mode'],data['frame'],data['pose_unit'],data['jacobian_rows']) != (
                'B','identity','sdk_base','mm','v_m_per_rad,w_rad_per_rad'):
            raise ValueError('不支持的机构或坐标系')
        self.center=pose(data['tcp_pose'])[:3,3]
        self.q=array(data['q_deg'],(7,))
        j=array(data['jacobian'],(6,7))
        w=j[3:].T
        v=j[:3].T
        if not np.allclose(np.linalg.norm(w,axis=1),1,atol=1e-5) or np.max(abs((w*v).sum(1)))>1e-5:
            raise ValueError('雅可比与转动关节假设不一致')
        # Space axes in SDK basis with origin translated to the observed flange.
        self.points=np.cross(w,v)
        self.K=np.array([[[0,-z,y],[z,0,-x],[-y,x,0]] for x,y,z in w])
        self.K2=self.K@self.K

    def fk(self,dq):
        rot=np.eye(3)
        xyz=np.zeros(3)
        turns=np.sin(dq)[:,None,None]*self.K+(1-np.cos(dq))[:,None,None]*self.K2
        for turn,point in zip(turns,self.points):
            xyz-=rot@turn@point
            rot=rot@(np.eye(3)+turn)
        return xyz,rot

    def residual(self,q,target):
        x,r=self.fk(q)
        return np.r_[x-target,.2*(r-np.eye(3)).ravel()]

    def sweep(self,sign):
        q=np.zeros(7)
        low=high=self.q
        for mm in range(1,401):
            target=RIGHT_BASE*(sign*mm/1000)
            for _ in range(18):
                err=self.residual(q,target)
                if np.linalg.norm(err)<1e-6:
                    break
                j=np.column_stack([(self.residual(q+h,target)-err)*1e6 for h in np.eye(7)*1e-6])
                step=np.linalg.lstsq(j,-err,rcond=1e-5)[0]
                q+=step/max(1.,np.linalg.norm(step)/.025)
            else:
                return mm-1,low,high
            angles=self.q+np.degrees(q)
            low=np.minimum(low,angles)
            high=np.maximum(high,angles)
        return 400,low,high


def screen(snapshot,history):
    model=LocalChain(json.loads(snapshot.read_text()))
    if history:
        rows=json.loads(history.read_text())['arm_trace']
        errors=[]
        for row in rows:
            dq=np.deg2rad(array(row['q_deg'],(7,))-model.q)
            x,_=model.fk(dq)
            errors.append(np.linalg.norm(model.center+x*1000-array(row['actual_xyz_mm'],(3,))))
        print('历史位置复算',len(errors),'帧，最大差 mm',round(float(max(errors)),5))
        if max(errors)>.1:
            raise ValueError('历史位置复算不符，停止筛查')
    print('固定姿态数值筛查，间距 1 mm，仅检查一条逆解分支，未校验关节限位或碰撞')
    for name,sign in [('A 右',1),('B 左',-1)]:
        n,low,high=model.sweep(sign)
        print(name,'连续收敛至',n,'mm，J1–J7 最低角 °',low.round(2),'最高角 °',high.round(2))
    return model.center
