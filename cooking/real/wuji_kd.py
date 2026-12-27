"""Read B-arm SG impedance settings via the existing receiver. No commands."""
import time,sys,json
import numpy as np
from .resources import require_hardware

def main(timeout):
    require_hardware()
    import rclpy
    from std_msgs.msg import String
    rclpy.init(args=[])
    node=rclpy.create_node('read_b_impedance',enable_rosout=False,start_parameter_services=False)
    frames=[]
    last=None
    def update(msg):
        nonlocal last
        data=json.loads(msg.data)
        if data.get('arm')!='B' or not data.get('valid') or data.get('control_fault'):return
        st=data['controller_state']
        if st['cur']!=2 or st['cmd']!=2 or st['err'] or not 0<=time.time_ns()-data['host_ns']<100000000:return
        tool=data.get('controller_tool') or {}
        if not all(key in tool for key in ('joint_k','joint_d')):
            if last is None:print('旧接收端无 SG 阻抗反馈，等待更新',flush=True)
            last='old'
            return
        kd=np.array([tool['joint_k'],tool['joint_d']],float)
        if kd.shape!=(2,7) or not np.isfinite(kd).all() or (kd<0).any():return
        if frames and (time.monotonic()-frames[-1][0]>.3 or not np.array_equal(frames[-1][2],kd)):frames.clear()
        dq=np.subtract(data['controller_cmd_deg'],data['q_deg'])
        j=np.array(data['jacobian'])[:3]
        frames.append((time.monotonic(),tool['sg_frame'],kd,dq,j*np.deg2rad(dq)*1000))
    node.create_subscription(String,'/tj/info/sdk_feedback',update,1)
    end=time.monotonic()+timeout
    try:
        while time.monotonic()<end:
            rclpy.spin_once(node,timeout_sec=.1)
            if len(frames)<100 or len({f[1] for f in frames})<3:continue
            k,d=frames[-1][2]
            dq=np.mean([f[3] for f in frames],0)
            xyz=np.mean([f[4] for f in frames],0)
            print('B SG',frames[0][1],frames[-1][1],len(frames),'RT samples')
            print('joint K D cmd-minus-actual(deg) approximate contribution XYZ(mm)')
            for i in range(7):print(i+1,k[i],d[i],round(dq[i],5),xyz[:,i].round(4))
            print('total mm',np.linalg.norm(xyz.sum(1)))
            return
        raise SystemExit('未收到三帧不同序号的有效 SG 阻抗数据')
    finally:
        node.destroy_node()
        rclpy.shutdown()
if __name__=='__main__':main(float(sys.argv[1]) if len(sys.argv)>1 else 10)
