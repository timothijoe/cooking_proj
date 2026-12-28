"""One unloaded right-hand trial. No arm control, no tool/food contact."""
import threading
import argparse, subprocess, time, signal
from .wuji_right import Plan, LinuxGamepad, np, w, Model
from .resources import recording, require_hardware
import json
SN='WH2KA01261023004'
MASK=[0]*4+[1]*12+[0]*4
RB=311
KEYS=(307,308)
clock=time.monotonic

def require(ok,msg):
    if not ok: raise RuntimeError(msg)

def ordered(f):
    byid={w.WujiHand2.nid_to_joint_index(j.nid):j for j in f.joints}
    require(len(f.joints)==len(byid)==20,'关节反馈不完整')
    return [byid[i] for i in range(20)]

class Feedback:
    """SDK callback runs independently of blocking per-joint requests."""
    def __init__(self,resource,diagnostics=False):
        self.cv=threading.Condition()
        self.frame=None
        self.error=None
        self.diagnostics=diagnostics
        self.sub=resource.subscribe_with_callback(self.push,self.fail)

    def fail(self,msg):
        with self.cv:
            self.error=str(msg)
            self.cv.notify_all()

    def push(self,frame):
        with self.cv:
            if self.diagnostics:
                for j in frame.joints:
                    sw=j.status_word
                    if j.error_code_current or sw.current_limit_active or sw.velocity_limit_active or sw.position_limit_active:
                        self.error=f'故障或限幅 nid={j.nid} code={j.error_code_current}'
            self.frame=frame
            self.cv.notify_all()

    def close(self):
        self.sub.close()

def latest(stream,timeout=.12):
    # Require a new callback after the caller started waiting, including after disable.
    with stream.cv:
        previous=stream.frame
        ok=stream.cv.wait_for(lambda: stream.error is not None or
             (stream.frame is not previous and (previous is None or
              stream.frame.header.seq!=previous.header.seq)),timeout)
        require(ok,'反馈超时')
        require(stream.error is None,f'反馈异常: {stream.error}')
        return ordered(stream.frame)

def position(stream):
    js=latest(stream)
    q=np.array([j.position for j in js])
    require(np.isfinite(q).all(),'无效反馈')
    return q

def status(diag,on=False,timeout=.3,mask=MASK):
    end=clock()+timeout
    while clock()<end:
        js=latest(diag,min(.12,max(0,end-clock())))
        require(all(j.error_code_current==0 and not any((j.status_word.current_limit_active,
            j.status_word.velocity_limit_active,j.status_word.position_limit_active)) for j in js),'故障或限幅')
        if all(j.status_word.ext_state==(2 if on and active else 1)
               for j,active in zip(js,mask)):return
    raise RuntimeError('关节使能状态不匹配')

def paths(q):
    plan=Plan(q)
    paths=[]
    for k in range(2):
        plan.move(k)
        path=plan.trajectory.reshape(-1,20)
        require(np.max(abs(path-q))<np.deg2rad(8),'关节增量过大')
        for i in (1,2,3):
            for j,(_,_,spec) in enumerate(plan.model.chain[i][:4]):
                lo,hi=spec[1:]
                require(np.all((path[:,4*i+j]>lo+.03)&(path[:,4*i+j]<hi-.03)),'接近关节限位')
        paths.append(path)
    return paths

def controls(pad):
    require(pad.poll(),'手柄断开')
    held={k for k,v in pad.buttons.items() if v}
    pressed={k for k,v,initial in pad.button_events if v and not initial}
    pad.rb_released=any(k==RB and not down and not init for k,down,init in pad.button_events)
    return held,pressed

def report_step(model,stage,before,after):
    delta=np.array([model.fk(i,after[4*i:4*i+4])-model.fk(i,before[4*i:4*i+4]) for i in (1,2,3)])
    fixed=slice(8,16) if stage==0 else slice(4,8)
    drift=float(np.degrees(np.max(abs(after[fixed]-before[fixed]))))
    print('关节反馈推算，依次为食指、中指、无名指。回撤 mm:',delta[:,2].round(2),
          '横向合偏移 mm:',np.linalg.norm(delta[:,:2],axis=1).round(2),
          '保持指最大角度变化 °:',round(drift,3),flush=True)
    return dict(time=time.time(),step=stage+1,before_rad=before.tolist(),after_rad=after.tolist(),
                wrist_delta_mm=delta.tolist(),held_max_deg=drift)

def wait_for_rb(pad,states,diag):
    # Both SDK subscriptions are high-rate and bounded, even before enable.
    end=clock()+30
    while clock()<end:
        status(diag)
        position(states)
        held,pressed=controls(pad)
        if held=={RB} and pressed=={RB}:
            status(diag)
            return position(states)
        time.sleep(.01)
    print('30 秒内没有单独按下 RB，未使能，结束等待。',flush=True)
    return None

def trial(hand,pad,states,diag,record=None):
    require(not controls(pad)[0],'请先松开全部按钮')
    print('悬空测试，X 食指、Y 中指和无名指沿手腕 +Z 向基座回撤 5 mm。按住 RB 后单击 X，动作完成后松开 X 再单击 Y。松开 RB 结束。',flush=True)
    q=wait_for_rb(pad,states,diag)
    if q is None:return
    plans=paths(q)
    model=Model()
    pub=hand.joint_command().publish()
    def send(target):
        pub.send([w.JointCommand(float(v),0.,0.) for v in target])
    try:
        status(diag)
        require(np.max(abs(position(states)-q))<.01,'初始姿态变化')
        require(controls(pad)[0]=={RB},'RB 已松开')
        send(q)
        print('正在使能三指，请保持 RB，等提示再按 X。',flush=True)
        hand.enable(joints=MASK)
        held,pressed=controls(pad)
        if held!={RB} or getattr(pad,'rb_released',False):
            print('使能期间松开 RB 或检测到其他按键，取消动作。',flush=True)
            return
        require(np.max(abs(position(states)[4:16]-q[4:16]))<.055,'使能后姿态偏差超限')
        send(q)
        status(diag,True)
        target=q
        for stage,path in enumerate(plans):
            key=KEYS[stage]
            print('等待 RB + '+('X' if stage==0 else 'Y'),flush=True)
            idx=None
            ready=False
            end=clock()+15
            while clock()<end:
                held,pressed=controls(pad)
                if RB not in held or getattr(pad,'rb_released',False):
                    print('RB 松开，结束测试。',flush=True)
                    return
                require((held|pressed)<={RB,*KEYS},'意外按键')
                if held=={RB} and not pressed: ready=True
                if idx is None and ready and pressed:
                    require(pressed=={key} and held<={RB,key},'按键顺序错误')
                    before=position(states).copy()
                    idx=0
                status(diag,True,.04)
                measured=position(states)
                require(np.max(abs(measured[4:16]-target[4:16]))<.055,'跟踪偏差超限')
                if idx is not None:
                    target=path[min(idx,100)]
                    idx+=1
                send(target)
                if idx is not None and idx>=140:
                    result=report_step(model,stage,before,measured)
                    if record is not None:record.append(result)
                    require(np.max(abs(measured[4:16]-target[4:16]))<.025,'到位误差超限')
                    print('本步完成',flush=True)
                    break
                time.sleep(.01)
            else:raise RuntimeError('等待超时')
    finally:
        try:
            hand.disable(joints=MASK)
            status(diag)
            print('已回读确认退出使能')
        except BaseException:
            print('未能确认失能，请使用独立硬件断电措施！',flush=True)
            hand.emergency_stop()
            raise
        finally:pub.close()

def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--air-test',action='store_true')
    live=parser.parse_args().air_test
    require_hardware()
    pad=LinuxGamepad()
    if live:
        require(subprocess.run(['fuser','-s',pad.path]).returncode==1,'手柄被占用')
        require(subprocess.run(['pgrep','-x','delta_ctrl_node']).returncode==1,'请先停止机械臂控制程序')
        require(input('仅限右手悬空，无刀、无接触、双臂固定、可独立断电，确认输入 AIR：')=='AIR','取消')
    h=w.SdkManager.instance().connect(sn=SN,device_name='right_air',options=w.ConnectOptions(enable_bridge=False))
    states=diag=None
    try:
        require(h.handedness().get()=='right' and h.ip().get()=='6.6.7.191','设备不匹配')
        require(str(h.firmware_version().get())=='v3.0.0' and h.control_mode().get()==w.ControlMode.Mit,'固件或模式不匹配')
        gains=h.mit_params().get()
        limits=h.effort_limit().get()
        require(len(gains)==len(limits)==20 and all(g and np.isclose(g.kp,5.) and np.isclose(g.kd,.1) for g in gains)
                and all(v and 0<v<=1 for v in limits),'增益或电流限制变化')
        states=Feedback(h.joint_states())
        diag=Feedback(h.joint_diagnostics(),True)
        status(diag)
        paths(position(states))
        print('右手 MIT，20 关节 Ready，5 mm 双步规划通过，尚未使能',flush=True)
        if live:
            records=[]
            try:trial(h,pad,states,diag,records)
            finally:
                if records:
                    dest=recording('wuji-air-'+str(time.time_ns())+'.json')
                    dest.write_text(json.dumps(records,indent=2))
                    print('反馈记录',dest)
    finally:
        pad.close()
        try:
            if diag is not None:diag.close()
            if states is not None:states.close()
        finally:h.disconnect()
if __name__=='__main__':
    signal.signal(signal.SIGTERM,signal.default_int_handler)
    main()
