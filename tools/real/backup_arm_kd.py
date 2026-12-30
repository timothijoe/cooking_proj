"""Read-only. Subscribe to the existing SDK04 B feedback, never create a control publisher."""
from datetime import datetime
import json
import time

import numpy as np

from cooking.real.resources import recording, require_hardware
from cooking.real import wuji_pair as pair


def capture(frames):
    if len(frames) < 100:
        raise ValueError('有效帧不足')
    ids = [row['controller_tool']['sg_frame'] for row in frames]
    if len(set(ids)) < 3 or np.any(np.diff(ids)<0):
        raise ValueError('SG 反馈没有连续更新')
    for key in ('rt_frame','host_ns'):
        if np.any(np.diff([row[key] for row in frames])<=0):
            raise ValueError(f'{key} 未递增')
    kd = np.array([[row['controller_tool'][key] for key in ('joint_k','joint_d')]
                   for row in frames],dtype=float)
    if (kd.shape != (len(frames),2,7) or not np.isfinite(kd).all() or
            (kd<0).any() or not np.all(kd==kd[0])):
        raise ValueError('关节参数不稳定或无效')
    matrices = np.array([pair.pose(row) for row in frames])
    last = frames[-1]
    dq = np.subtract(last['controller_cmd_deg'],last['q_deg'])
    return dict(schema='b-joint-impedance-backup-v1',arm='B',
                acquired=datetime.fromtimestamp(last['host_ns']/1.e9).astimezone().isoformat(),
                joint_k=kd[-1,0].tolist(),joint_d=kd[-1,1].tolist(), samples=len(frames),
                sg_frames=list(dict.fromkeys(ids)), source=pair.FB,
                rt_frame_range=[frames[0]['rt_frame'],last['rt_frame']],
                spread_mm=np.ptp(matrices[:,0,:3,3],axis=0).tolist(),
                target_minus_feedback_deg=dq.tolist(),
                reference_minus_actual_mm=(matrices[-1,1,:3,3]-matrices[-1,0,:3,3]).tolist(),
                latest_feedback=last)


def collect(*, validate_frame=None):
    require_hardware()
    import rclpy as ros
    from std_msgs.msg import String
    ros.init(args=[])
    node=ros.create_node('save_b_joint_settings',enable_rosout=False,start_parameter_services=False)
    frames=[]
    def accept(msg):
        row=json.loads(msg.data)
        now=time.time_ns()
        if not 0<=now-row['host_ns']<100_000_000:
            raise RuntimeError('反馈过期')
        if validate_frame is not None:
            validate_frame(row, frames[-1]['rt_frame'] if frames else -1, now)
        frames.append(row)
    try:
        node.create_subscription(String,pair.FB,accept,1)
        end=time.monotonic()+8.
        while time.monotonic()<end:
            ros.spin_once(node,timeout_sec=.05)
            if len(frames)>=100 and len({r['controller_tool']['sg_frame'] for r in frames})>=3:
                break
        if node.count_publishers(pair.FB)!=1:
            raise RuntimeError('需要唯一反馈源')
        result=capture(frames)
        result['control_publisher_counts']={t:node.count_publishers(t) for t in (pair.TOPIC,pair.POLICY)}
    finally:
        node.destroy_node()
        ros.shutdown()
    return result, frames


def main():
    result, frames = collect()
    path=recording('b_kd_'+str(frames[-1]['host_ns'])+'.json')
    with path.open('x') as f:
        json.dump(result,f,ensure_ascii=False,allow_nan=False,indent=2)
    if json.loads(path.read_text())!=result:
        raise IOError('备份复核失败')
    print(path)
    print({k:v for k,v in result.items() if k!='latest_feedback'})
    print('XYZ',np.array(frames[-1]['tcp_pose'])[:3,3])
    print('reference vs controller',np.max(abs(np.subtract(frames[-1]['reference_joint_deg'],frames[-1]['controller_cmd_deg']))))
if __name__=='__main__':
    main()
