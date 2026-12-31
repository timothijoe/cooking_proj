"""Read both SG gain sets on one exclusive SDK04 connection. Never issue control commands."""
from contextlib import ExitStack
import json
import time

from cooking.real.resources import recording, require_hardware
from cooking.real.wuji_air import require
from ros2.arm_delta_cmd.arm_delta_cmd.joint_impedance import (
    PROJECT_K, PROJECT_D, matches_project, validate_joint_impedance)
from .arm_k import connect_feedback, exclusive


def summarize(rows):
    require(len(rows) >= 100, '双臂采样不足')
    require(len({r['sg'] for r in rows}) >= 3, 'SG 配置帧未更新')
    require(all(0 < a['rt'] < b['rt'] and 0 < a['sg'] <= b['sg']
                for a, b in zip(rows, rows[1:])), 'RT 或 SG 帧顺序异常')
    results = {}
    for arm in 'AB':
        current = rows[-1][arm]
        k, d = current['joint_k'], current['joint_d']
        validate_joint_impedance(k, d)
        require(all(r[arm]['joint_k'] == k and r[arm]['joint_d'] == d for r in rows),
                f'{arm} 臂采样期间 K/D 发生变化')
        active = all(r[arm]['state']['cur'] == r[arm]['state']['cmd'] == 2
                     and r[arm]['state']['err'] == 0 and r[arm]['imp_type'] == 1 for r in rows)
        results[arm] = dict(matched=matches_project(k, d), joint_impedance=active, k=k, d=d)
    return results


def sample(native):
    sg = native.get_sg_dict()
    rt = native.get_rt_dict()
    require('error' not in sg and 'error' not in rt, 'SDK 反馈异常')
    row = dict(host_ns=time.time_ns(), rt=rt['frame_serial'], sg=sg['frame_serial'])
    for index, arm in enumerate('AB'):
        a, s = rt['arms'][index], sg['arms'][index]
        row[arm] = dict(state=a['state'], q=a['fb']['fb_pos'], cmd=a['cmd']['joint_pos'],
                        qd=a['fb']['fb_vel'], low_speed=s['get']['low_speed_flag'],
                        **{f:s['set'][f] for f in ('joint_k','joint_d','tool_kine','tool_dyna','imp_type')})
    return row


def main():
    require_hardware()
    rows = []
    with ExitStack() as stack:
        clear = exclusive(stack)
        robot = connect_feedback(stack)
        time.sleep(.6)
        deadline = time.monotonic()+6.
        while time.monotonic() < deadline:
            clear()
            row = sample(robot.native)
            if row['rt'] > 0 and row['sg'] > 0 and (not rows or row['rt'] != rows[-1]['rt']):
                rows.append(row)
            if len(rows) >= 100 and len({r['sg'] for r in rows}) >= 3:
                break
            time.sleep(.01)
    results = summarize(rows)
    path = recording(f"dual_kd_{rows[-1]['host_ns']}.json")
    data = dict(schema='dual-joint-impedance-backup-v1', controller=robot.controller_version,
                ip='6.6.7.190', rows=rows)
    with path.open('x') as out:
        json.dump(data, out, allow_nan=False)
    require(json.loads(path.read_text()) == data, '双臂备份复核失败')
    print(f'只读备份 {path}，未写入控制器。')
    print('双臂目标 K', list(PROJECT_K), 'D', list(PROJECT_D))
    for arm, label in [('A', '左臂'), ('B', '右臂')]:
        result = results[arm]
        match = '参数匹配' if result['matched'] else '参数不匹配'
        mode = '关节阻抗' if result['joint_impedance'] else '未确认无故障关节阻抗'
        print(f"{label} {arm}，{match}，{mode}，K {result['k']}，D {result['d']}")


if __name__ == '__main__':
    try:
        main()
    except (RuntimeError, ValueError, KeyError, IndexError, TypeError, OSError) as exc:
        raise SystemExit(f'双臂只读核对退出，未写入。{exc}') from None
