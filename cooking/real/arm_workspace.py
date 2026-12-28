"""Offline design review only. No robot connection or executable commands."""
import argparse
from pathlib import Path
import numpy as np
from cooking.real.distance_jog import BASE_TO_BODY, STEP_MM, array

HALF_MM = 400
EXAMPLE = (455.648, -195.392, 10.539)


def review(center):
    center = array(center, (3,))
    y = np.arange(-HALF_MM, HALF_MM + STEP_MM, STEP_MM)
    body_delta = np.zeros((len(y), 3))
    body_delta[:, 1] = y
    sdk = center + body_delta @ BASE_TO_BODY
    # Stand URDF B shoulder origin has body Y = -200.5 mm.
    body_y = -200.5 + (sdk @ BASE_TO_BODY.T)[:, 1]
    return y, sdk, body_y, np.linalg.norm(sdk, axis=1)


def main():
    parser = argparse.ArgumentParser(description='本体左右各 400 mm 的离线几何检查')
    parser.add_argument('--center', nargs=3, type=float, metavar=('X','Y','Z'),
                        help='SDK 右臂基座坐标下的法兰中心 mm')
    parser.add_argument('--snapshot',type=Path,help='右臂实测反馈快照，离线筛查')
    parser.add_argument('--history',type=Path,help='历史寸动记录，复核局部模型')
    args = parser.parse_args()
    if args.snapshot:
        if args.center:parser.error('快照已包含中心')
        from cooking.real.arm_reach import screen
        args.center=screen(args.snapshot,args.history).tolist()
    elif args.history:parser.error('历史复核需要快照')
    if args.center is None:
        print('采用历史示例中心，未读取实时位置。')
    y, sdk, body_y, radius = review(args.center or EXAMPLE)
    print(f'总跨度 {y[-1]-y[0]:g} mm，步距 {STEP_MM:g} mm，共 {len(y)} 个位置（含中心）')
    for name,i in [('A 右端',0),('中心',len(y)//2),('B 左端',-1)]:
        print(name,'SDK XYZ mm',sdk[i].round(3),f'本体 Y {body_y[i]:.3f} mm，距右臂基座 {radius[i]:.1f} mm')
    if body_y[0] <= 0 <= body_y[-1]:
        print(f'路径穿过本体中线，交点相对中心的本体 ΔY 为 {-body_y[len(y)//2]:+.3f} mm，需核对另一臂和支架净空。')
    print('未验证厂商 SDK 逆解、关节限位和碰撞。未修改实机包络。')


if __name__ == '__main__':
    main()
