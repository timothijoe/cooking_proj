"""Independent unloaded wrist and finger jogs."""
from cooking.real import wuji_jog as jog
import sys, time, json, signal, subprocess, contextlib
from .resources import POSE, recording, require_hardware
from . import wuji_air as hand
from .wuji_air import np,w,Model,require,clock,RB,MASK,KEYS
from cooking.real.receiver_preflight import inspect_receiver
from ros2.arm_delta_cmd.arm_delta_cmd.wrist_step import (
    PAIR_START_DEG, WRIST_JOG_START_DEG, verify_position_ratios, verify_position_start)
TOPIC='/omi/xbox0408/frames_v1'
FB='/tj/info/sdk_feedback'
POLICY='/omi/action/decision'
TOOL=[.886397,.772105,-15.452606,88.281996,.007492,0,0,.001,0,.008881]

class Released(Exception):pass
class TrialStop(RuntimeError):pass

def key_check(stage,pressed,started):
    if not pressed:return
    name='XY'[stage]
    got='+'.join('XY'[KEYS.index(k)] if k in KEYS else str(k) for k in sorted(pressed))
    if started:
        raise TrialStop(f'{name} 尚未完成，又收到 {got}，终止本轮，不执行后续动作')
    if pressed!={KEYS[stage]}:
        raise TrialStop(f'等待 {name} 时收到 {got}，终止本轮')

class Progress:
    def __init__(self,t,a):
        self.t=self.report=t
        self.a=a
    def check(self,t,a,b,goal):
        detail=f'实际 {a:.3f} mm，参考 {b:.3f} mm，累计目标 {goal:g} mm'
        if t-self.t>=1.5:
            if goal-b>.025 and b-a>.5 and a-self.a<.03:
                raise TrialStop('腕部跟踪停滞，1.5 秒内回撤不足 0.03 mm，'+detail)
            self.a,self.t=a,t
        if t-self.report>=1:
            print(detail,flush=True)
            self.report=t

FINGER_MM=5.0
WRIST_MM={'A':10.,'B':5.}
RADIUS=21.
A_MAX_SPEED=1.5

class Plan:
    def __init__(self,q,mode,active=(1,2,3)):
        self.mode=mode
        self.q=np.asarray(q).reshape(5,4).copy()
        require(mode in ('A','B') and np.isfinite(self.q).all(),'姿态或方案错误')
        self.m=Model()
        self.table=[]
        for dz in np.linspace(-FINGER_MM,FINGER_MM,201):
            x=self.q.copy()
            for i in active:
                if dz<0 and (mode=='A' or i==1):
                    continue
                x[i]=self.m.step(i,self.q[i],dz)
                # Share distal flexion along the fingertip Jacobian null space.
                if mode=='B' and dz<0:
                    fk=lambda a:self.m.fk(i,a)
                    J=np.column_stack([(fk(x[i]+e)-fk(x[i]))/1e-5 for e in np.eye(4)*1e-5])
                    n=np.linalg.svd(J)[2][-1]
                    diff=x[i]-self.q[i]
                    if abs(n[2]-n[3])>.1:
                        x[i]+=n*(diff[3]-diff[2])/(n[2]-n[3])
                for a,(_,_,j) in zip(x[i],self.m.chain[i][:4]):
                    require(j[1]+.03<a<j[2]-.03,'接近手指限位')
                change=np.degrees(abs(x[i]-self.q[i]))
                require(change.max()<8,f'{("食指","中指","无名指")[i-1]} S{change.argmax()+1} 增量 {change.max():.3f}° 达到 8° 限制，指尖目标 {dz:.2f} mm')
                err=self.m.fk(i,x[i])-self.m.fk(i,self.q[i])-[0,0,dz]
                require(np.linalg.norm(err)<.025,'手指路径误差')
            self.table.append(x)
        self.table=np.asarray(self.table)
        require(np.max(abs(np.diff(self.table,axis=0)))<.005,'手指轨迹不连续')

    def target(self,stage,progress):
        # B offsets return to zero on step 2, A retains first-step joint angles.
        p=np.clip(progress,0.,1.)
        u,v=((p,0.) if stage==0 else (1.,p)) if self.mode=='A' else (
            (p,-p) if stage==0 else (1-p,p-1))
        result=self.q.copy()
        for i,d in ((1,u),(2,v),(3,v)):
            a=(d+1)*100
            k=min(199,int(a))
            result[i]=self.table[k,i]+(a-k)*(self.table[k+1,i]-self.table[k,i])
        return result.ravel()

def pose(data, *, position=False):
    st=data.get('controller_state') or {}
    if data.get('position_jog', False) is not position:
        raise RuntimeError('接收端模式不匹配，请核对 position receiver 与手柄入口')
    mode = 1 if position else 2
    require(data.get('valid') and data.get('arm')=='B' and data.get('control_armed')
            and not data.get('control_fault') and data.get('calib_mode')=='identity'
            and data.get('frame')=='sdk_base' and data.get('pose_unit')=='mm'
            and st.get('cur')==st.get('cmd')==mode and st.get('err')==0,'臂状态异常 '+str(st))
    tool=data['controller_tool']
    if position:
        require(data.get('wrist_jog_start') is True, '需要右腕位置点动接收端')
        verify_position_ratios(tool)
    require(np.allclose(tool['tool_kine'],np.zeros(6)) and
            np.allclose(tool['tool_dyna'],TOOL,atol=1e-8,rtol=1e-6),'右手负载或 TCP 不符')
    mats=np.array([data['tcp_pose'],data['reference_tcp_pose']])
    require(mats.shape==(2,4,4) and np.isfinite(mats).all(),'位姿无效')
    for r in mats[:,:3,:3]:
        require(np.allclose(r.T@r,np.eye(3),atol=1e-5) and np.linalg.det(r)>.999,'旋转矩阵错误')
    return mats

# B arm mount Rx(+90°): SDK base +Z is body -Y.
BASE_TO_BODY=np.array([[1.,0.,0.],[0.,0.,-1.],[0.,1.,0.]])
RIGHT_BASE=BASE_TO_BODY.T @ np.array([0.,-1.,0.])

class Arm:
    position_jog = False
    def __init__(self,node,ros):
        from std_msgs.msg import String,Float64MultiArray,MultiArrayDimension
        self.node=node;self.ros=ros;self.data=None;self.seq=None
        self.msg=Float64MultiArray()
        self.msg.layout.dim=[MultiArrayDimension(label='xbox:flange',size=6,stride=6)]
        self.pub=None
        node.create_subscription(String,FB,self.update,1)
    def update(self,m):
        self.data=json.loads(m.data)
    def sample(self,timeout=.08):
        end=clock()+timeout
        while clock()<end:
            self.ros.spin_once(self.node,timeout_sec=.01)
            d=self.data
            if d and d['rt_frame']!=self.seq:
                self.seq=d['rt_frame']
                require(0<=time.time_ns()-d['host_ns']<80000000,'臂数据过期')
                require(self.node.count_publishers(TOPIC)==int(self.pub is not None)
                        and self.node.count_publishers(POLICY)==0
                        and self.node.count_publishers(FB)==1,'发布者冲突或反馈丢失')
                return pose(d, position=self.position_jog)
        raise RuntimeError('右臂反馈超时')
    def publish(self,v):
        require(np.isfinite(v) and abs(v)<=A_MAX_SPEED,'速度超限')
        if hasattr(self,'jog_axis'):
            self.msg.layout.dim[0].label='xbox:base'
            require(not v or hasattr(self,'jog_vector'),'未锁定本体方向')
            xyz=self.jog_vector*float(v)/10 if v else np.zeros(3)
            self.msg.data=xyz.tolist()+[0.,0.,0.]
        else:self.msg.data=[0.,0.,float(v)/10,0.,0.,0.]
        self.pub.publish(self.msg)

def displacements(base,now,sign,step=5.,axis=2,*,sdk_base=False,bidirectional=False):
    d=now[:,:3,3]-base[:,:3,3]
    if not sdk_base:d=d@base[0,:3,:3]
    require(np.max(np.linalg.norm(np.delete(d,axis,axis=1),axis=1))<.6,'手腕横向漂移')
    require(np.max(np.linalg.norm(now[:,:3,:3]-base[:,:3,:3],axis=(1,2)))<.012,'手腕旋转超限')
    a,b=sign*d[:,axis]
    detail=f'实际 {a:.4f} mm，参考 {b:.4f} mm，差值 {abs(a-b):.4f} mm'
    if bidirectional:
        require(abs(a)<2*step+.35 and abs(b)<2*step+.16,'本轮总位移超限，'+detail)
    else:require(-.25<a<2*step+.35 and -.1<b<2*step+.16,'回撤方向或总量异常，'+detail)
    require(abs(a-b)<.85,'跟踪偏差达到 0.85 mm，'+detail)
    return a,b

def tracking_target(data):
    # Until the first position command is echoed, the input register may be
    # left over from impedance. Keep the raw signal intact for diagnostics.
    if data.get('position_jog') and data.get('position_bootstrap'):
        target = data.get('servo_cmd_deg')
        require(target is not None and len(target)==7 and np.isfinite(target).all(), '位置模式缺少输出指令角')
        return target
    return data['controller_cmd_deg']

def controller_offset(data):
    # First-order independent cross-check, even after receiver reinitialization.
    jac=np.asarray(data['jacobian'],dtype=float)
    delta=np.asarray(tracking_target(data))-np.asarray(data['q_deg'])
    require(jac.shape==(6,7) and delta.shape==(7,) and
            data['jacobian_rows']=='v_m_per_rad,w_rad_per_rad','关节反馈或雅可比格式错误')
    return 1000*jac[:3]@np.deg2rad(delta)

def controller_error(data):
    return np.linalg.norm(controller_offset(data))

def tracking(offset,baseline):
    total=np.linalg.norm(offset)
    added=np.linalg.norm(offset-baseline)
    require(total<10.,f'控制器绝对偏差达到 10 mm，估算 {total:.3f} mm')
    require(added<.85,f'控制器新增偏差 {added:.3f} mm，静态 {np.linalg.norm(baseline):.3f} mm')
    return float(added)

class JointOffsetError(RuntimeError):
    pass

def start_sample(m,data,*,wrist_jog=False):
    if data.get('position_jog'):
        require(wrist_jog, '位置模式仅允许右腕点动')
        verify_position_start(*m, data['q_deg'], tracking_target(data))
    bias=controller_offset(data)
    gap=np.linalg.norm(m[1,:3,3]-m[0,:3,3]-bias)
    ref=data.get('reference_joint_deg')
    require(ref is not None and len(ref)==7,'缺少接收端参考关节角')
    cmd=np.asarray(tracking_target(data))
    require(np.linalg.norm(bias)<10 and np.linalg.norm(m[1,:3,3]-m[0,:3,3])<10,'绝对偏差达到 10 mm')
    err=cmd-data['q_deg']
    continuous=gap<.1 and np.max(abs(cmd-ref))<.005
    discontinuity=f'起步目标不连续，差 {gap:.3f} mm，请核对联动 receiver 版本及状态'
    require(np.isfinite(err).all(),'关节偏差无效')
    # Both processes must opt in. Old receivers and non-jog operations
    # (notably K changes and mode re-entry) retain the original limits.
    limits = (WRIST_JOG_START_DEG if wrist_jog and data.get('wrist_jog_start') is True
              else PAIR_START_DEG)
    for n,value in enumerate(err,1):
        limit=limits[n-1]
        if abs(value)>=limit-1e-10:
            detail=f'J{n} 偏差 {value:+.5f}°，启动限值 {limit:.2f}°'
            require(continuous,detail+'，'+discontinuity)
            raise JointOffsetError(detail)
    require(continuous,discontinuity)
    return bias

def j2_sample(data):
    x,y=tracking_target(data)[1],data['q_deg'][1]
    return np.array([x,y,x-y])

def preflight(arm, *, settling=False, wrist_jog=False):
    history=[]
    joints=[]
    try:
        deadline=clock()+3.
        waiting=False
        while len(history)<100:
            m=arm.sample(3. if not settling and not history else .08)
            try:
                bias=start_sample(m,arm.data,wrist_jog=wrist_jog)
            except JointOffsetError as exc:
                if not settling or clock()>=deadline:
                    raise
                if not waiting:
                    print(f'{exc}，三指已失能，等待关节恢复，最多 3 秒',flush=True)
                    waiting=True
                history.clear()
                joints.clear()
                continue
            joints.append(j2_sample(arm.data))
            history.append(np.stack([m[0,:3,3],m[1,:3,3],bias]))
        require(np.max(np.ptp(joints,axis=0))<.01,"J2 目标、实测或偏差不稳定")
        drift=np.max(np.linalg.norm(np.asarray(history)-history[0],axis=2))
        require(drift<.1,f'腕部或偏差不稳定，变化 {drift:.3f} mm')
    except RuntimeError as exc:
        raise SystemExit(str(exc)) from None
    print(f'100 帧起步检查通过，静态偏差 {np.linalg.norm(bias):.3f} mm，最大变化 {drift:.3f} mm')
    arm.start_snapshot=history[-1]
    arm.j2_start=joints[-1]
    if abs(arm.j2_start[2])>=.15:print(f'J2 静态偏差 {arm.j2_start[2]:+.5f}°，稳定性通过')

def speed(goal,ref,actual,added=0.):
    # Bound reference advance. Never command beyond the nominal endpoint.
    lag=max(abs(ref-actual),added)
    if lag>=.65 or goal-ref<=.025 or actual>=goal:
        return 0.
    return min(.7,max(.30,.7-1.5*max(0.,lag-.30)),4*(goal-ref))

class Follow:
    """Wait for measured recovery before advancing again. No integral wind-up."""
    pause_mm = .65
    speed_limit = A_MAX_SPEED
    acceleration = 1.35

    def __init__(self,soft=False):
        self.soft=soft
        self.ramp=None
        self.paused=None

    def advance_cap(self,lag):
        return min(A_MAX_SPEED,max(.12,(.65-lag)/.32))

    def command(self,t,goal,ref,actual,added):
        lag=max(abs(ref-actual),added)
        detail=f'轴向实际减参考 {actual-ref:+.3f} mm，三维新增偏差 {added:.3f} mm'
        if self.paused is not None:
            if t-self.paused>=1.:
                raise TrialStop(f'暂停 1 秒后跟踪未恢复，实际 {actual:.3f}，参考 {ref:.3f}，{detail}')
            if lag>.48:return 0.
            self.paused=None
            self.ramp=None
        if lag>=self.pause_mm:
            self.paused=t
            print(f'{detail}，暂停推进，等待反馈恢复',flush=True)
            return 0.
        v=speed(goal,ref,actual,added)
        if not self.soft:return v
        if self.ramp is None:self.ramp=t
        if goal-ref<=.025 or actual>=goal:return 0.
        # Leave headroom for feedback latency and the receiver watchdog.
        cap=self.advance_cap(lag)
        lead_cap=max(.12,self.speed_limit-6.*max(0.,actual-ref-.04))
        return min(cap,lead_cap,.15+self.acceleration*(t-self.ramp),4*(goal-ref))

def synced_target(plan,stage,step,actual,ref,velocity,holding,paused):
    if plan.mode!='A':
        return plan.target(stage,actual/step-stage)
    if paused:return None
    # Match the receiver's next nominal 10 ms of motion; clamp at the endpoint.
    progress=1. if holding else (ref+velocity*.01)/step-stage
    return plan.target(stage,progress)

class Endpoint:
    def __init__(self):
        self.since=None

    def check(self,t,a,b,goal,finger_error,holding):
        if not (holding and abs(goal-b)<=.025 and abs(goal-a)<.25 and finger_error<.017):
            self.since=None
            return False
        if self.since is None:
            self.since=t
            self.lo=self.hi=a
        self.lo=min(self.lo,a)
        self.hi=max(self.hi,a)
        if self.hi-self.lo>.025:
            self.since=t
            self.lo=self.hi=a
        return t-self.since>=.35

def travel(m,data,sign,step=5.,count=2,vector=None):
    require(count in (1,2),"步数错误")
    anchor=np.asarray(data.get('envelope_anchor_mm'),float)
    require(anchor.shape==(3,) and np.isfinite(anchor).all(),'缺少工作空间锚点，请更新接收端')
    d=m[:,:3,3]-anchor
    direction=m[:,:3,2] if vector is None else vector
    peak=np.max(np.linalg.norm(np.vstack([d,d+sign*count*step*direction]),axis=1))
    require(peak<RADIUS,f'{count} 步预计距锚点 {peak:.3f} mm，超出 {RADIUS:g} mm 包络，取消启动')
    return peak

class JogFollow(Follow):
    """Bound the next reference advance by measured tracking headroom."""
    def __init__(self):
        super().__init__(soft=True)

    def advance_cap(self,lag,limit=.63):
        room=max(0.,limit-lag)
        if self.axial is None:
            return room/.60
        # Bound both axial advance and the full 3D error for a stationary wrist.
        # Keep an independent scalar bound even when the residual is transverse.
        axial=max(self.pose_lag,abs(self.axial))
        transverse2=max(0.,self.added**2-self.axial**2)
        available=max(0.,np.sqrt(max(0.,limit**2-transverse2))-axial)
        return min(self.speed_limit,available/.32,room/.24)

    def command(self,t,goal,ref,actual,added,axial=None):
        self.axial=axial
        self.added=added
        self.pose_lag=abs(ref-actual)
        v=super().command(t,goal,ref,actual,added)
        # Limit acceleration on recovery as well as on initial press.
        if hasattr(self,'last_t'):
            v=min(v,self.last_v+self.acceleration*max(0.,min(.1,t-self.last_t)))
        self.last_t,self.last_v=t,v
        return v

def jog_loop(model,paths,target,base,baseline,sign,arm,s,d,poll,send,record):
    arm.jog_trace=[]
    edge=jog.Edges()
    resume=jog.Edges()
    waiting=False
    used={key:0 for key in jog.LABEL}
    active=None
    pending=set()
    last=clock()
    end=last+90
    hold=base
    require(sign==1,"本体 -Y 对应 SDK 基座 +Z")
    origin=None
    print('三指已使能，持续按住 RB。单击 A 向右、B 向左各 10 mm，X 食指 5 mm，Y 中指和无名指 5 mm。松开 RB 结束。',flush=True)
    while clock()<end:
        held,pressed=poll()
        events=pressed|pending
        key=edge.read(held-{RB},events,active is not None)
        hand.status(d,True,.04)
        actual=hand.position(s)
        now=arm.sample()
        t=clock()
        require(t-last<.1,'控制周期超时')
        last=t
        require(np.max(abs(actual[4:16]-target[4:16]))<.04,'三指跟踪偏差超限')
        require(np.linalg.norm(now[1,:3,3]-now[0,:3,3])<10,'腕部绝对偏差超限')
        offset=controller_offset(arm.data) if baseline is not None else None
        added=tracking(offset,baseline) if baseline is not None else 0.
        axial=float((offset-baseline)@RIGHT_BASE) if baseline is not None else None
        a,b=displacements(base,now,1,jog.ARM_MM,sdk_base=True,bidirectional=True)
        if origin is not None:
            a,b=displacements(origin,now,sign,jog.ARM_MM,sdk_base=True)
        if active not in jog.DIRECTION:
            require(np.linalg.norm(now[0,:3,3]-hold[0,:3,3])<.35 and
                    np.linalg.norm(now[1,:3,3]-hold[1,:3,3])<.1,'手腕保持期间发生位移')
        if key is not None:
            limit=2 if key in jog.DIRECTION else len(paths[key])
            if used[key]>=limit:
                print(jog.LABEL[key]+' 本轮无剩余行程',flush=True)
            else:
                if key in jog.DIRECTION:
                    sign=jog.DIRECTION[key]
                    origin=now.copy()
                    arm.jog_vector=RIGHT_BASE.copy()
                    a=b=0.
                    print('本步法兰起点 mm',origin[0,:3,3].round(3),'基座系单步位移 mm',(sign*jog.ARM_MM*arm.jog_vector).round(3),flush=True)
                    travel(now,arm.data,sign,jog.ARM_MM,1,arm.jog_vector)
                    follow=JogFollow()
                    monitor=Progress(t,a)
                    finish=Endpoint()
                    goal=jog.ARM_MM
                    endpoint=None
                else:
                    path=paths[key][used[key]]
                    before=actual.copy()
                active=key
                started=t
                stable=None
                print(jog.LABEL[key]+' 开始，请等待完成',flush=True)
        velocity=0.
        done=False
        if active in jog.DIRECTION:
            require(t-started<66 and b<=goal+.12 and a<=goal+.25,'手腕寸动超时或越界')
            if follow.paused is not None:
                recovered=max(abs(a-b),added)<=.48
                if recovered and not waiting:
                    print('偏差已恢复，松开动作键再按原动作键继续本步，松 RB 结束',flush=True)
                waiting=recovered
                if resume.read(held-{RB},events,not recovered)==active:
                    follow=JogFollow()
                    monitor=Progress(t,a)
                    waiting=False
                    print(f'继续原单步目标 {goal:g} mm',flush=True)
            if follow.paused is None:monitor.check(t,a,b,goal)
            if goal-b<=.025 and endpoint is None:endpoint=t
            if endpoint is None:
                require(t-started<60,'手腕推进超时')
            else:require(t-endpoint<6,'手腕未稳定')
            if follow.paused is None:
                velocity=follow.command(t,goal,b,a,added,axial)
                if follow.paused is not None:
                    resume=jog.Edges()
                    print('暂停中，恢复后需重新按原动作键，原步超时仍有效',flush=True)
            if endpoint is not None:velocity=0.
            done=finish.check(t,a,b,goal,np.max(abs(actual[4:16]-target[4:16])),
                              endpoint is not None and follow.paused is None)
        elif active is not None:
            require(t-started<3.,'手指寸动超时')
            reached=jog.interpolate(target,active,path,t-started)
            if reached and np.max(abs(actual[4:16]-target[4:16]))<.025:
                if stable is None:stable=t
                done=t-stable>=.3
            else:stable=None
        _,pending=poll()
        if active is not None and not (active in jog.DIRECTION and follow.paused is not None):pending=set()
        send(target)
        require(clock()-last<.04,'手指指令发送超时')
        arm.publish(sign*velocity)
        data=getattr(arm,'data',{})
        trace={k:data.get(k) for k in ('rt_frame','host_ns','reference_joint_deg','controller_cmd_deg','q_deg','ext_torque')}
        if origin is not None:
            trace['body_right_axis_base']=arm.jog_vector.tolist()
            trace['step_axis_body']='-Y' if sign==1 else '+Y'
            trace['actual_in_body_mm']=(BASE_TO_BODY@(now[0,:3,3]-origin[0,:3,3])).tolist()
            trace['actual_in_start_flange_mm']=((now[0,:3,3]-origin[0,:3,3])@origin[0,:3,:3]).tolist()
        trace['added_axial_mm']=axial
        trace['actual_xyz_mm']=now[0,:3,3].tolist()
        trace['reference_xyz_mm']=now[1,:3,3].tolist()
        record.append([time.time(),active,float(a),float(b),actual.tolist(),target.tolist(),added,float(sign*velocity)])
        arm.jog_trace.append(trace)
        if done:
            if active in jog.DIRECTION:
                hold=now
                print(f'腕部本步 {a:.3f} mm')
            else:
                hand.report_step(model,int(active==jog.PAIR),before,actual)
            used[active]+=1
            print(jog.LABEL[active]+' 完成，保持姿态。松开动作键后可再单击。',flush=True)
            active=None
            edge.ready=False
        time.sleep(.006)
    raise TrialStop('90 秒悬空测试结束')


def run(h,pad,s,d,arm,mode,sign,record,count=2,combo=None):
    step=jog.ARM_MM if mode=="J" else WRIST_MM[mode]
    if combo is not None:
        combo.wait(pad,arm,d)
        q=hand.position(s)
    else:
        require(not hand.controls(pad)[0],'先松开所有按键')
        print('仅悬空。30 秒内单独按住 RB，松开即结束。',flush=True)
        q=hand.wait_for_rb(pad,s,d)
        if q is None:return
    if mode=="J":
        model=Model()
        plan=jog.paths(q,Plan)
    else:plan=Plan(q,mode)
    base=arm.sample()
    baseline=None
    if hasattr(arm,'data'):
        if mode!="J":travel(base,arm.data,sign,step,count)
        baseline=start_sample(base,arm.data)
        require(np.max(abs(j2_sample(arm.data)-arm.j2_start))<.01,"等待 RB 期间 J2 变化过大")
        snapshot=np.stack([base[0,:3,3],base[1,:3,3],baseline])
        require(np.max(np.linalg.norm(snapshot-arm.start_snapshot,axis=1))<.1,'等待 RB 期间腕部或偏差改变')
        arm.baseline=baseline.tolist()
    pub=h.joint_command().publish()
    def send(x):
        pub.send([w.JointCommand(float(a),0.,0.) for a in x])
    allowed={RB,*jog.LABEL} if mode=="J" else {RB,*KEYS}
    if combo is not None:allowed={RB,*KEYS,318}
    def poll():
        held,pressed=hand.controls(pad)
        if RB not in held or pad.rb_released:raise Released()
        require((held|pressed)<=allowed,'意外按键')
        return held,pressed
    pending=set()
    target=q.copy()
    try:
        hand.status(d)
        require(np.max(abs(hand.position(s)-q))<.01 and poll()[0]=={RB},'起始姿态或按键改变')
        if combo is not None:
            require(combo.neutral(pad),'使能前请回中')
            require(arm.pub.get_subscription_count()==1,'组合接收端数量异常')
        send(q)
        h.enable(joints=MASK)
        require(poll()[0]=={RB},'使能期间请只按 RB')
        hand.status(d,True)
        require(np.max(abs(hand.position(s)[4:16]-q[4:16]))<.04,'使能后手指偏差过大')
        send(q)
        arm.publish(0.)
        if combo is not None:
            require(poll()[0]=={RB} and combo.neutral(pad),'使能期间请保持回中')
            def check_arm():
                now=arm.sample()
                require(arm.pub.get_subscription_count()==1,'接收端数量异常')
                require(np.linalg.norm(now[1,:3,3]-now[0,:3,3])<10,'腕部绝对偏差超限')
                added=tracking(controller_offset(arm.data),baseline)
                anchor=np.asarray(arm.data.get('envelope_anchor_mm'),float)
                require(anchor.shape==(3,) and np.max(np.linalg.norm(now[:,:3,3]-anchor,axis=1))<RADIUS,'手腕包络异常')
                return added
            return combo.drive(pad,arm,plan,target,s,d,poll,send,check_arm)
        if mode=="J":return jog_loop(model,plan,target,base,baseline,sign,arm,s,d,poll,send,record)
        last=clock()
        for stage,key in enumerate(KEYS[:count]):
            print('保持 RB，等待 '+('X 食指' if stage==0 else 'Y 中指和无名指')+
                  ('，指尖相对手腕 5 mm，手腕 10 mm' if mode=='A' else ''),flush=True)
            follow=Follow(soft=mode=='A')
            finish=Endpoint()
            endpoint=None
            ready=False; start=None; settled=False; deadline=clock()+15
            while clock()<deadline:
                held,pressed=poll()
                pressed=pressed|pending
                pending=set()
                if not pressed and held=={RB}:ready=True
                if pressed:
                    key_check(stage,pressed,start is not None)
                    if not ready or not held<={RB,key}:raise TrialStop('请先只保持 RB，再单击提示的按键')
                    print('已收到 '+ 'XY'[stage]+'，正在回撤，请只保持 RB，等待本步完成',flush=True)
                    start=clock();deadline=start+(32. if mode=='A' else 11.)
                    progress=None
                hand.status(d,True,.04)
                actual=hand.position(s)
                now=arm.sample()
                if baseline is not None:
                    require(np.linalg.norm(now[1,:3,3]-now[0,:3,3])<10,'腕部绝对偏差达到 10 mm')
                offset=controller_offset(arm.data) if baseline is not None else None
                added=tracking(offset,baseline) if baseline is not None else None
                delta=(offset-baseline)@base[0,:3,:3] if baseline is not None else None
                a,b=displacements(base,now,sign,step)
                require(clock()-last<.1,'控制周期超时')
                last=clock()
                require(np.max(abs(actual[4:16]-target[4:16]))<.04,'指关节跟踪偏差')
                vel=0.
                if start is None:
                    require(abs(a-stage*step)<.35 and abs(b-stage*step)<.1,'等待时臂位置异常')
                else:
                    require(b<=(stage+1)*step+.12 and a<=(stage+1)*step+.25,'未在步长或时间内稳定')
                    goal=(stage+1)*step
                    if progress is None:progress=Progress(clock(),a)
                    progress.check(clock(),a,b,goal)
                    if endpoint is None and goal-b<=.025:
                        endpoint=clock()
                        deadline=endpoint+2.
                    vel=follow.command(clock(),goal,b,a,added if added is not None else 0.)
                    if endpoint is not None:vel=0.
                    desired=synced_target(plan,stage,step,a,b,vel,endpoint is not None,follow.paused is not None)
                    if desired is None:desired=target.copy()
                    target+=np.clip(desired-target,-.0015,.0015)
                    settled=finish.check(clock(),a,b,goal,
                        np.max(abs(actual[4:16]-desired[4:16])),
                        endpoint is not None and follow.paused is None and not vel)
                _,pending=poll()
                key_check(stage,pending,start is not None)
                send(target)
                require(clock()-last<.04,"手指指令发送超时")
                arm.publish(sign*vel)
                record.append([time.time(),stage,float(a),float(b),actual.tolist(),target.tolist(),added,float(sign*vel),
                               dict(axial_actual_minus_ref_mm=float(a-b),
                                    added_xyz_start_flange_mm=delta.tolist() if delta is not None else None,
                                    wrist_xyz_start_flange_mm=((now[0,:3,3]-base[0,:3,3])@base[0,:3,:3]).tolist())])
                if settled:
                    tips=[plan.m.fk(i,actual[4*i:4*i+4])[2]-plan.m.fk(i,plan.q[i])[2] for i in (1,2,3)]
                    print(f'本步完成，手腕累计回撤 {a:.3f} mm，食/中/无名指相对腕累计估算 {np.round(tips,2)} mm',flush=True)
                    break
                time.sleep(.006)
            else:
                if start is None:raise TrialStop('等待按键超时')
                raise TrialStop(f'本步推进或终点等待超时，实际 {a:.3f}，参考 {b:.3f} mm')
    finally:
        try:
            if combo is not None:combo.publish(arm,[0.]*6)
            else:arm.publish(0.)
        finally:
            try:
                h.disable(joints=MASK)
                hand.status(d)
                print('已确认右手失能')
            except BaseException:
                print('未确认失能，请使用独立硬件停止措施！',flush=True)
                h.emergency_stop()
                raise
            finally:pub.close()

def network_check():
    require_hardware()
    from pathlib import Path
    import re
    for ip in ('6.6.7.191','6.6.7.190'):
        route=subprocess.check_output(['ip','-j','route','get',ip],text=True)
        dev=json.loads(route)[0]['dev']
        speed_mbps=int((Path('/sys/class/net')/dev/'speed').read_text())
        print(f'{ip} 经 {dev}，协商速率 {speed_mbps} Mbps',flush=True)
        require(speed_mbps>=100,'联动预检要求至少 100 Mbps，请检查电脑到交换机的网线和端口。')
        ping=subprocess.run(['env','LC_ALL=C','ping','-n','-c','4','-i','0.25','-W','1',ip],
                            capture_output=True,text=True,timeout=6)
        if ping.returncode and 'Operation not permitted' in ping.stderr:
            raise RuntimeError(f'{ip} 当前进程无权执行 ping，无法确认时延，未通过网络预检')
        rtt=re.findall(r'time[=<]([0-9.]+) ms',ping.stdout)
        require(ping.returncode==0 and len(rtt)==4 and max(map(float,rtt))<20,
                f'{ip} 探测丢包或延迟过高，往返毫秒 {rtt}，禁止联动')

def open_right_hand(stack, *, observe_only=False):
    opts = {'auto_time_sync_interval_ms': None} if observe_only else {}
    h=hand.w.SdkManager.instance().connect(address="6.6.7.191:50001",
        device_name='right_observer' if observe_only else 'pair_right',
        options=w.ConnectOptions(enable_bridge=False, **opts))
    stack.callback(h.disconnect)
    require(h.serial_number==hand.SN,"右手序列号不符，停止")
    require(h.handedness().get()=='right' and h.ip().get()=='6.6.7.191' and
            str(h.firmware_version().get())=='v3.0.0' and h.control_mode().get()==w.ControlMode.Mit,'右手设备或模式不符')
    gains=h.mit_params().get();limits=h.effort_limit().get()
    require(len(gains)==len(limits)==20 and all(g and np.isclose(g.kp,5.) and np.isclose(g.kd,.1) for g in gains)
            and all(v and 0<v<=1 for v in limits),'右手增益或电流限制变化')
    s=hand.Feedback(h.joint_states());stack.callback(s.close)
    d=hand.Feedback(h.joint_diagnostics(),True);stack.callback(d.close)
    hand.status(d)
    return h,s,d

def main(action):
    if action=='simulate':
        q=np.array(json.loads((POSE).read_text())['q_rad'])
        for mode in 'AB':
            plan=Plan(q,mode)
            for k in range(2):
                z=plan.target(k,1).reshape(5,4)
                tips=[plan.m.fk(i,z[i])[2]-plan.m.fk(i,plan.q[i])[2]+(k+1)*WRIST_MM[mode] for i in (1,2,3)]
                print(mode,'XY'[k],'腕部累计 mm',(k+1)*WRIST_MM[mode],'指尖累计 mm',np.round(tips,3))
        return
    if action=='simulate-jog':
        q=np.array(json.loads(POSE.read_text())['q_rad'])
        jog.paths(q.reshape(-1),Plan)
        return
    require(action in ('check','ready','jog','combo'),'旧联动入口已停用，请改用 jog')
    require_hardware()
    live=action in ('jog','combo')
    mode='J'
    if live or action=='ready':
        try:network_check()
        except (OSError,ValueError,RuntimeError,subprocess.SubprocessError) as e:
            raise SystemExit(f'网络预检未通过，未使能右手。{e}') from None
    pad=hand.LinuxGamepad()
    if live:
        require(subprocess.run(['fuser','-s',pad.path]).returncode==1,'手柄已占用')
        require(pad.poll() and not any(pad.buttons.values()),'检查手柄并松开所有键')
        print('仅悬空、无刀无接触，左臂静止，确认独立急停和断电措施。')
        if action=='combo':
            require({RB,*KEYS}<=set(pad.button_map),'缺少 RB/X/Y 按键')
            print('连续摇杆 + X 食指 / Y 中指和无名指，各 5 mm，每键每次启动最多两次。A/B/LB 仅切坐标系。')
            print('启用 RB+R3 前须核实圆盖外法向为法兰 +X，桌面朝上为 SDK +Y，手指有旋转净空。')
            choice=input('核实负载、净空、独立急停和控制独占。普通输入 COMBO，含调平输入 COMBO LEVEL：').strip()
            require(choice in ('COMBO','COMBO LEVEL'),'取消')
            enable_level=choice=='COMBO LEVEL'
            require(not enable_level or 318 in pad.button_map,'未检测到 R3')
        else:
            print('按住 RB 保持三指，A 本体 -Y 向右、B 本体 +Y 向左各 10 mm，X 食指、Y 中指和无名指相对手腕 +Z 各 5 mm，每键最多两次。')
            axis,sign={'A':'-Y','B':'+Y'},1
            require(input('确认净空、负载及机器人自身左右方向后输入 JOG：').strip()=='JOG','取消')
    with contextlib.ExitStack() as stack:
        stack.callback(pad.close)
        if live or action=='ready':
            import rclpy
            from rclpy.signals import SignalHandlerOptions
            from std_msgs.msg import Float64MultiArray
            rclpy.init(args=[],signal_handler_options=SignalHandlerOptions.NO)
            stack.callback(rclpy.shutdown)
            node=rclpy.create_node('wuji_pair_air')
            stack.callback(node.destroy_node)
            try:
                inspect_receiver(TOPIC,timeout=8.,require_connected=True,expected_manual_rate=10.,
                                 existing_node=node,expected_limits=(RADIUS,.12))
            except ValueError as exc:
                raise SystemExit(f'接收端预检失败，未使能右手。{exc}') from None
            arm=Arm(node,rclpy)
            preflight(arm)
            if live:
                if action=='jog':arm.jog_axis='body Y'
                arm.pub=node.create_publisher(Float64MultiArray,TOPIC,1)
                deadline=clock()+3.
                while arm.pub.get_subscription_count()==0 and clock()<deadline:
                    arm.sample()
                require(arm.pub.get_subscription_count()==1,'接收端数量异常')
                arm.sample()
        h,s,d=open_right_hand(stack)
        q=hand.position(s)
        print('三指 MIT 主动保持，Kp=5，Kd=0.1，沿用设备输出限制')
        jog.paths(q,Plan)
        if action=='ready':
            preflight(arm)
            m0=arm.sample()
            print("当前实测法兰中心，SDK 基座系 mm",m0[0,:3,3].round(3))
            from cooking.real.distance_jog import plan as plan_distance, linear_preview
            for key,direction in jog.DIRECTION.items():
                label=jog.LABEL[key]
                delta=direction*RIGHT_BASE*jog.ARM_MM
                print(label,'本体单步 ΔXYZ mm',BASE_TO_BODY@delta,'SDK 基座系 mm',delta)
                try:
                    preview=plan_distance(m0[0],label[0],arm.data['envelope_anchor_mm'])
                except ValueError as exc:
                    print('定距预览不可用，',exc)
                else:
                    print('定距预览（未解 IK）基座终点 mm',preview.poses[-1,:3,3].round(3))
                    try:
                        estimate=linear_preview(preview,arm.data)
                    except (ValueError,KeyError,np.linalg.LinAlgError) as exc:
                        print('关节估算不可用，',exc)
                    else:
                        print('起点雅可比线性估算 J1–J7 增量 °（仅诊断）',estimate.round(3))
                for n in (1,2):
                    try:peak=travel(m0,arm.data,direction,jog.ARM_MM,n,RIGHT_BASE)
                    except RuntimeError as exc:print(f'{label} {n} 步不可用，{exc}')
                    else:print(f'{label} {n} 步预计距锚点最大 {peak:.3f} mm')
            print('只读检查结束，未发布控制指令。')
        if not live:return
        record=[]
        network_check()
        preflight(arm)
        if action=='combo':
            from cooking.real.wuji_combo import Combo
            combo=Combo(enable_level)
            while True:
                try:run(h,pad,s,d,arm,'J',1,[],combo=combo)
                except Released:
                    print('RB 松开，已发送零指令。等待重新检查，Ctrl+C 退出。',flush=True)
                    preflight(arm,settling=True)
                except KeyboardInterrupt:return
                except RuntimeError as exc:raise SystemExit(f'组合控制停止，{exc}') from None
        try:run(h,pad,s,d,arm,mode,sign,record)
        except TrialStop as exc:raise SystemExit(f"寸动停止：{exc}") from None
        except Released:print('RB 松开，已结束寸动')
        finally:
            if record:
                out=recording(f'pair-{mode}-{time.time_ns()}.json')
                out.write_text(json.dumps(dict(mode='jog',frame='base_link',axis=axis,wrist_step_mm=jog.ARM_MM,finger_step_mm=FINGER_MM,static_offset_mm=arm.baseline,samples=record,arm_trace=arm.jog_trace)))
                print(out)

if __name__=='__main__':
    signal.signal(signal.SIGTERM,signal.default_int_handler)
    main(sys.argv[1] if len(sys.argv)>1 else 'simulate')
