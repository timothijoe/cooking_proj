"""Read-only B wrist orientation preview. No command publisher."""
import argparse
import json
import time
import numpy as np

MAX_TILT_DEG = 15.
TOLERANCE_DEG = .25
TIMEOUT_S = 40.
START_DELAY_S = .35
DEFAULT_DRIFT_MM = 1.
CONTINUOUS_DRIFT_MM = 4.
CONTINUOUS_DOWN_MM = 4.
DROP_WINDOW_S = .6
RAPID_DROP_MM = 1.


def drift_reason(delta, *, continuous=False):
    """Measured flange displacement from this hold's origin in SDK base mm."""
    delta = np.asarray(delta, float)
    if delta.shape != (3,) or not np.isfinite(delta).all():
        return '法兰中心位移无效'
    # Report the downward violation explicitly even if a jump crosses both limits.
    if continuous and -delta[1] >= CONTINUOUS_DOWN_MM:
        return f'法兰中心沿基座 −Y 下降 {-delta[1]:.3f} mm，限值 {CONTINUOUS_DOWN_MM:g} mm'
    limit = CONTINUOUS_DRIFT_MM if continuous else DEFAULT_DRIFT_MM
    distance = np.linalg.norm(delta)
    if distance >= limit:
        return f'法兰中心漂移 {distance:.3f} mm，限值 {limit:g} mm'
    return None


def step_degrees(angle):
    """Nominal correction for a single 10 Hz update."""
    return min(.05, angle * .06)


def level_blocker(angle, upward):
    if not upward:
        return '法兰 +X 未朝上，停止调平。请核对安装朝向和基座坐标。'
    if not 0 <= angle <= MAX_TILT_DEG:
        return (f'当前倾角 {angle:.3f}° 超出 {MAX_TILT_DEG:g}° 调平范围。'
                '请松开 RB 和 R3，先检查起姿。')
    return None


def unit(v):
    v = np.asarray(v, float)
    if v.shape != (3,) or not np.isfinite(v).all() or np.linalg.norm(v) < 1e-7:
        raise ValueError('方向无效或两轴退化')
    return v / np.linalg.norm(v)


def level(data, normal):
    if (data['arm'], data['frame'], data['pose_unit'], data['calib_mode'],
        data['jacobian_rows']) != ('B','sdk_base','mm','identity','v_m_per_rad,w_rad_per_rad'):
        raise ValueError('需要右臂 SDK 基座系法兰反馈')
    j = np.asarray(data['jacobian'], float)
    pose = np.array(data['tcp_pose'], float)
    if (j.shape != (6,7) or pose.shape != (4,4) or not np.isfinite(j).all()
            or not np.isfinite(pose).all() or not np.allclose(pose[3], [0,0,0,1])
            or not np.allclose(pose[:3,:3].T@pose[:3,:3], np.eye(3), atol=1e-5)
            or np.linalg.det(pose[:3,:3]) < 0):
        raise ValueError('位姿或雅可比无效')
    n = unit(normal)
    # Link7 side cap symmetry axis maps to flange X on the right wrist.
    v = pose[:3,0].copy()
    if abs(unit(j[3:,6])@v) < .99999:
        raise ValueError('J7 与法兰 X 轴不一致，无法使用侧盖模型')
    if v@n < 0:
        v = -v
    w = np.cross(v,n)
    x,y,z = w
    k = np.array([[0,-z,y],[z,0,-x],[-y,x,0]])
    rotation = np.eye(3)+k+k@k/(1+v@n)
    pose[:3,:3] = rotation@pose[:3,:3]
    angle = np.degrees(np.arctan2(np.linalg.norm(w),v@n))
    return angle,pose


def screen(data, goal):
    """Local screw model, not a hardware trajectory."""
    from cooking.real.arm_reach import LocalChain
    from math import ceil
    chain = LocalChain(data)
    start = np.asarray(data['tcp_pose'])[:3,:3]
    rot = goal[:3,:3] @ start.T
    angle = np.arccos(np.clip((np.trace(rot)-1)/2,-1,1))
    if angle < 1e-7:
        return 0.,0.,0.
    k = (rot-rot.T)/(2*np.sin(angle))
    q = np.zeros(7)
    peak = drift = 0.
    steps = max(1,ceil(np.degrees(angle)))
    for t in np.linspace(angle/steps,angle,steps):
        desired = np.eye(3)+np.sin(t)*k+(1-np.cos(t))*k@k
        def residual(x):
            pos,r = chain.fk(x)
            return np.r_[pos,.2*(r-desired).ravel()]
        for _ in range(24):
            err = residual(q)
            if np.linalg.norm(err)<1e-6:
                break
            jac = np.column_stack([(residual(q+h)-err)*1e6 for h in np.eye(7)*1e-6])
            dq = np.linalg.lstsq(jac,-err,rcond=1e-5)[0]
            q += dq/max(1.,np.linalg.norm(dq)/.025)
        else:
            raise ValueError('局部模型逆解未收敛')
        drift = max(drift,np.linalg.norm(err[:3])*1000)
        peak = max(peak,np.degrees(abs(q)).max())
    return peak,drift,np.linalg.norm(err[3:])/.2


def read_feedback():
    from cooking.real.resources import require_hardware
    require_hardware()
    import rclpy
    from std_msgs.msg import String
    rclpy.init(args=[])
    node = rclpy.create_node('wrist_level_preview',enable_rosout=False,start_parameter_services=False)
    samples = []
    node.create_subscription(String,'/tj/info/sdk_feedback',lambda m:samples.append(json.loads(m.data)),1)
    end = time.monotonic()+4
    try:
        while time.monotonic()<end:
            rclpy.spin_once(node,timeout_sec=.1)
            if samples:
                d = samples.pop()
                if (d.get('valid') and not d.get('control_fault') and d.get('arm')=='B'
                        and 0<=time.time_ns()-d['host_ns']<100000000):
                    return d
        raise SystemExit('没有新鲜有效的 B 臂反馈，请检查接收端和 ROS 域')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--snapshot')
    parser.add_argument('--normal',type=float,nargs=3,help='SDK 基座系桌面法向')
    args = parser.parse_args()
    if args.snapshot:
        with open(args.snapshot) as f:
            data = json.load(f)
        print('离线快照')
    else:
        data = read_feedback()
        print('实时只读采样')
    if args.normal is None:
        print('假设桌面法向为本体 +Z，即右臂 SDK +Y，未标定')
    normal = args.normal or [0,1,0]
    angle,target = level(data,normal)
    print(f'方案 A，假定圆盖法向沿法兰 X，平面倾角 {angle:.3f}°')
    if args.normal is None:
        reason = level_blocker(angle, data['tcp_pose'][1][0] > 0)
        print('原手柄程序将拒绝调平。'+reason if reason else '倾角在程序范围内，仅检查了方向和角度。')
    print('保持法兰中心的几何目标',target.round(5),sep='\n')
    peak,drift,_ = screen(data,target)
    print(f'局部模型采样点最大关节变化 {peak:.3f}°，中心最大偏移 {drift:.6f} mm')
    print('只读预览，未验证圆盖朝向、手心方向、厂商逆解、关节限位或碰撞')
