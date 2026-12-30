"""Read only the Xbox pad. Run LevelGate on synthetic feedback, with no transport."""
import argparse
import json
from pathlib import Path
import time
from types import SimpleNamespace

import numpy as np

from cooking.real.gamepad_control import BTN_TR as RB, Mapping
from cooking.real.linux_gamepad import LinuxGamepad
from cooking.real import wrist_level as wrist
from cooking.real.wuji_combo import R3
from cooking.real.xbox_hand_step import LevelGate


def estimate_time(angle, efficiency=1.):
    """10 Hz scalar timing model only. No six-axis output or LevelGate instance."""
    if not (0 <= angle <= 90 and 0 < efficiency <= 1):
        raise ValueError('invalid scalar model')
    tick = 0
    while angle > wrist.TOLERANCE_DEG and tick < 1200:
        if tick / 10 >= wrist.START_DELAY_S:
            angle -= efficiency * wrist.step_degrees(angle)
        tick += 1
    return tick / 10 if angle <= wrist.TOLERANCE_DEG else float('inf')


def compare_snapshot(path):
    feedback = json.loads(path.read_text(encoding='utf-8'))
    angle, _ = wrist.level(feedback, [0, 1, 0])
    upward = feedback['tcp_pose'][1][0] > 0
    print('离线快照，只估算时间，不读取手柄或连接机器人。假设基座 +Y 朝上。')
    print(f'快照倾角 {angle:.3f}°。真机限制保持 {wrist.MAX_TILT_DEG:g}°、{wrist.TIMEOUT_S:g} 秒。')
    print(wrist.level_blocker(angle, upward) or '仅方向和起始角度检查通过。')
    if wrist.level_blocker(angle, upward):
        return
    print('仅离线估算到达容差的用时，不含松键复核。')
    for gain in (1., .9, .8, .7):
        duration = estimate_time(angle, gain)
        print(f'假设每步实现 {gain:.0%}，耗时 {duration:.1f} 秒。'
              + ' '.join(f'{t:g} 秒{"内到达" if duration < t else "超时"}'
                         for t in (25., wrist.TIMEOUT_S)))


def synthetic(angle):
    a = np.radians(90. - angle)
    pose = np.eye(4)
    pose[:2, :2] = [[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]]
    jac = np.zeros((6, 7))
    jac[3:, 6] = pose[:3, 0]
    return dict(arm='B', frame='sdk_base', pose_unit='mm', calib_mode='identity',
                jacobian_rows='v_m_per_rad,w_rad_per_rad', jacobian=jac, tcp_pose=pose,
                valid=True, control_armed=True, host_ns=time.time_ns())


def practice(demo=False, angle=1.):
    gate = LevelGate(level_only=True)
    pad = LinuxGamepad() if not demo else SimpleNamespace(axes={})
    mapping = Mapping()
    hints = {'ready': '按住 RB，先别按 R3', 'armed': '保持 RB，垂直按下右摇杆 R3 并保持',
             'level': '两键保持，别推摇杆', 'reset': '松开全部按键，摇杆回中',
             'settle': '松开 RB 和 R3，回中，等待复核', 'locked': '练习通过，程序退出'}
    print('仅练习：模拟倾角 %.2f°，不连接机器人。输入源：%s' %
          (angle, '模拟按键' if demo else '/dev/input/js0'), flush=True)
    print('请松开全部按键，摇杆回中。Ctrl+C 退出。', flush=True)
    prev = None
    try:
        for i in range(1200):
            if demo:
                pressed = () if i == 0 or gate.state == 'settle' else (RB,) if i < 4 else (RB, R3)
                pad.buttons = dict.fromkeys(pressed, True)
                pad.button_events = [(k, True, False) for k in pressed if k not in (prev[0] if prev else ())]
                now = i / 10.
            else:
                if not pad.poll():
                    raise SystemExit('手柄不可用：' + pad.error)
                if not {RB, R3}.issubset(pad.button_map):
                    raise SystemExit('缺少 RB 或 R3')
                now = time.monotonic()
            held = tuple(sorted(k for k, v in pad.buttons.items() if v))
            moved = bool(mapping.action(pad.axes).any())
            data = gate.tick(pad, mapping, True, (now, synthetic(angle)), now)
            info = held, moved, gate.state
            if info != prev:
                print(f'RB={int(RB in held)} R3={int(R3 in held)} 回中={int(not moved)} '
                      f'[{gate.state}] {hints[gate.state]}', flush=True)
                prev = info
            if gate.state == 'locked':
                return
            # Pure scalar simulation of a fixed-axis tilt, no arm or hand session.
            angle = max(0., angle - data[5])
            if not demo:
                time.sleep(.1)
        raise SystemExit('练习超时，未完成。')
    finally:
        if not demo:
            pad.close()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--demo', action='store_true', help='simulate the buttons too')
    mode.add_argument('--snapshot', type=Path, help='offline timing comparison only, without a pad')
    args = parser.parse_args()
    try:
        if args.snapshot is not None:
            compare_snapshot(args.snapshot)
        else:
            practice(args.demo)
    except (KeyboardInterrupt, RuntimeError) as exc:
        raise SystemExit(f'练习结束 {exc}') from None
