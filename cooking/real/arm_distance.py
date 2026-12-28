"""Offline only. The recorded first A press is the example start."""
import argparse
from pathlib import Path
import numpy as np
from cooking.real.distance_jog import plan, BASE_TO_BODY

def main():
    parser = argparse.ArgumentParser(description='离线定距离寸动，不连接设备')
    parser.add_argument('key', choices=['A','B'])
    parser.add_argument('--seconds', type=float, default=3.)
    parser.add_argument('--csv', type=Path)
    args = parser.parse_args()
    # Rounded historical values, not the current robot state.
    start = np.eye(4)
    start[:3,3] = [455.297,-195.094,.727]
    line = plan(start,args.key,[456.3,-195.7,-1.5],duration=args.seconds)
    xyz = (line.poses[:,:3,3]-start[:3,3])@BASE_TO_BODY.T
    print('离线示例，历史起点，示意姿态。未连接设备，未执行 SDK 逆解。')
    print('本体位移 mm',xyz[-1], '点数',len(xyz),'时长 s',args.seconds,
          '设计峰值 mm/s',round(float(line.speed.max()),3))
    if args.csv:
        with args.csv.open('x') as f:
            np.savetxt(f,np.column_stack([line.times,xyz,line.speed]),delimiter=',',
                       header='time_s,body_dx_mm,body_dy_mm,body_dz_mm,speed_mm_s',comments='')
if __name__=='__main__':
    main()
