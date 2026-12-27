"""Independent right hand reader and no-output tip planner. No robot arm API."""
import argparse, json, os, time, sys, math
from pathlib import Path
from xml.etree import ElementTree as ET
from .resources import MODEL, recording, require_hardware, w
import numpy as np
from .linux_gamepad import LinuxGamepad

NAMES=['拇指','食指','中指','无名指','小指']
GROUPS=((1,),(2,3))
def read(args):
    require_hardware()
    m=w.SdkManager.instance()
    if args.address:
        hand=m.connect(address=args.address,device_name='right_observer')
    else:
        devices=m.scan(w.DeviceType.WujiHand2)
        for d in devices: print(d.address,d.handedness,d.firmware_version)
        choices=[d for d in devices if d.handedness!=w.Handedness.Left]
        if len(choices)!=1: raise SystemExit('未发现唯一右手，请检查网段或指定 --address IP:端口')
        hand=m.connect(sn=choices[0].sn,device_name='right_observer')
    try:
        if not isinstance(hand,w.WujiHand2) or hand.handedness().get()!='right':
            raise SystemExit('设备不是 WUJI Hand 2 右手')
        fw=str(hand.firmware_version().get())
        print('固件',fw)
        control=None
        try: control=hand.control_mode().get(); mode=str(control)
        except w.WujiException as e: mode='未知 '+str(e)
        print('控制模式',mode)
        if control==w.ControlMode.MitV2:
            print('MIT_V2 当前 kp/kd',[(j.kp,j.kd) for j in hand.mit_params().get() if j is not None])
        stream=hand.joint_states().subscribe()
        deadline=time.monotonic()+3
        while time.monotonic()<deadline:
            frame=stream.recv()
            if frame is None:
                time.sleep(.002); continue
            q={w.WujiHand2.nid_to_joint_index(j.nid):j.position for j in frame.joints}
            if set(q)!=set(range(20)): continue
            a=np.array([q[i] for i in range(20)])
            if not np.isfinite(a).all(): continue
            for name,row in zip(NAMES,np.degrees(a.reshape(5,4))): print(name,'°',row.round(3))
            path=recording(f'pose_{time.time_ns()}.json')
            path.write_text(json.dumps(dict(time=time.time(),side='right',firmware=fw,mode=mode,q_rad=a.tolist()),indent=2))
            print(path); return
        raise SystemExit('3 秒内未获得完整的 20 关节反馈')
    finally: hand.disconnect()

def vec(el,field):
    return np.array([float(x) for x in el.get(field,'0 0 0').split()])
def rot(axis,t):
    x,y,z=axis
    k=np.array([[0,-z,y],[z,0,-x],[-y,x,0]])
    return np.eye(3)+math.sin(t)*k+(1-math.cos(t))*k@k

class Model:
    def __init__(self,path=MODEL):
        root=ET.parse(path)
        self.chain={}
        for i,n in enumerate(('index','middle','ring'),1):
            joints=[]
            for suffix in ('mcp_flex','mcp_abd','pip','dip','tip_fixed'):
                j=root.find(f"joint[@name='r_{n}_finger_{suffix}']")
                origin=j.find('origin')
                a,b,c=vec(origin,'rpy')
                R=rot([0,0,1],c)@rot([0,1,0],b)@rot([1,0,0],a)
                limit=j.find('limit')
                extra=None if limit is None else (vec(j.find('axis'),'xyz'),float(limit.get('lower')),float(limit.get('upper')))
                joints.append((1000*vec(origin,'xyz'),R,extra))
            self.chain[i]=joints
        # In the right-hand URDF, extended fingers point along wrist -Z.
        # Retract parallel to the palm toward the wrist, without lateral convergence.
        self.toward_wrist=np.array([0.,0.,1.])

    def fk(self,i,q):
        p=np.zeros(3); R=np.eye(3)
        for k,(v,r,j) in enumerate(self.chain[i]):
            p+=R@v; R=R@r
            if j is not None: R=R@rot(j[0],q[k])
        return p

    def step(self,i,q,mm):
        goal=self.fk(i,q)+mm*self.toward_wrist
        x=q.copy()
        limits=np.array([j[2][1:] for j in self.chain[i][:4]])
        for _ in range(60):
            p=self.fk(i,x); e=goal-p
            if np.linalg.norm(e)<.02: return x
            J=np.column_stack([(self.fk(i,x+d)-p)/1e-5 for d in np.eye(4)*1e-5])
            dx=J.T@np.linalg.solve(J@J.T+np.eye(3)*.25,e)
            x=np.clip(x+np.clip(dx,-.04,.04),limits[:,0],limits[:,1])
        raise ValueError('该姿态下指尖目标不可达，已拒绝整步')

class Plan:
    def __init__(self,q,center=False):
        self.center=center
        self.model=Model()
        self.q=np.asarray(q,dtype=float).reshape(5,4).copy()
        if not np.isfinite(self.q).all():raise ValueError('无效姿态')
        self.stage=0
    def move(self,stage):
        if stage!=self.stage:raise ValueError('请按食指、再中指和无名指的顺序交替操作')
        x=self.q.copy(); m=self.model
        mm=(15. / len(GROUPS[stage])) if self.center else 5.
        for i in GROUPS[stage]:
            x[i]=m.step(i,x[i],mm)
        # Offline joint-space setpoints, not hardware gains or force commands.
        t=np.linspace(0,1,101)[:,None,None]
        self.trajectory=self.q+(10*t**3-15*t**4+6*t**5)*(x-self.q)
        dist=np.array([m.fk(i,x[i])-m.fk(i,self.q[i]) for i in (1,2,3)])
        self.q=x; self.stage=1-stage
        return dist

def main():
    p=argparse.ArgumentParser()
    p.add_argument('action',choices=['read','demo','preview'])
    p.add_argument('--address')
    p.add_argument('--center',action='store_true',help='仿真中三指几何中心每步 5 mm')
    p.add_argument('--pose',type=Path)
    args=p.parse_args()
    if args.action=='read': return read(args)
    if args.pose:
        data=json.loads(args.pose.read_text())
        if data['side']!='right':raise ValueError('需要右手数据')
        q=data['q_rad']
    else:
        print('使用仿真姿态，非实测')
        q=np.tile([.4,0.,.55,.25],5)
    plan=Plan(q,args.center)
    def show(k):
        d=plan.move(k)
        print('仿真 | 食中无名指向手腕基座回撤 mm',(d @ plan.model.toward_wrist).round(3),'三指中心 mm',round(np.linalg.norm(d.mean(0)),3))
        print('目标角度 °',np.degrees(plan.q).round(2),flush=True)
    if args.action=='demo':
        show(0);show(1);return
    import subprocess
    if not Path('/dev/input/js0').exists() or subprocess.run(['fuser','-s','/dev/input/js0']).returncode!=1:
        raise SystemExit('手柄已占用，请先退出机械臂 pad 程序')
    pad=LinuxGamepad()
    print('仅仿真：X 食指、Y 中指和无名指向手腕基座回撤，松开全部按键后再按。Ctrl+C 退出。',flush=True)
    ready=False
    try:
        while True:
            if not pad.poll(): raise SystemExit(pad.error)
            keys={k for k,v,init in pad.button_events if v and not init}
            held={k for k,v in pad.buttons.items() if v}
            if ready and len(keys)==1 and held<=keys and keys<={307,308}:
                try:show(next(iter(keys))-307)
                except ValueError as e: print(e,flush=True)
            ready=not (held or keys)
            time.sleep(.02)
    finally:pad.close()
if __name__=='__main__':main()
