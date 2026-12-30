"""Onsite, one-shot right arm mode re-entry. Never sends a joint position or a finger command."""
from contextlib import ExitStack
import json
import os
import signal
import subprocess
import sys
import time

import numpy as np

from cooking.real import wuji_air as hand, wuji_pair as pair
from cooking.real.arm_reentry import Reentry, SpeedExcursion, ratios
from cooking.real.arm_stiffness import PROJECT_K
from cooking.real.arm_tracking import PAUSE_MM
from cooking.real.linux_gamepad import LinuxGamepad
from cooking.real.resources import recording, require_hardware
from cooking.real.wuji_air import RB, require
from .arm_k import buttons, connect, describe, exclusive, receiver_present
from cooking.real.arm_k_ramp import summary


def sample(robot, kine):
    sg = robot.native.get_sg_dict()
    require('error' not in sg, f"SG 读取失败 {sg.get('error')}")
    arm = sg['arms'][1]
    fields = ('tool_kine','tool_dyna','joint_k','joint_d','vel_ratio','acc_ratio',
              'imp_type','joint_imp_ffd_ratio')
    tool = {key:arm['set'][key] for key in fields}
    tool.update(sg_frame=sg['frame_serial'], low_speed_flag=arm['get']['low_speed_flag'])
    fb = robot.load_feedback(1)
    cmd, q = fb['controller_cmd_deg'], fb['q_deg']
    fb.update(arm='B', host_ns=time.time_ns(), controller_tool=tool,
              sdk_mode=robot.native.current_state(1), tcp_pose=kine.fk(q),
              jacobian=kine.jacobian(q), jacobian_rows='v_m_per_rad,w_rad_per_rad')
    if fb['sdk_mode'] == 2 and cmd is not None:
        fb.update(reference_joint_deg=cmd, reference_tcp_pose=kine.fk(cmd))
    return fb


def onsite(task, native, pad, log):
    """Only a pre-request excursion can invalidate consent and return to neutral."""
    def held():
        require(buttons(pad)[0] == {RB}, 'RB 已松开')

    def neutral():
        require(buttons(pad) == (set(), set()), '请保持松键，等就绪再按 RB')

    for attempt in range(2):
        try:
            task.prepare(neutral)
            print('就绪，单独按住 RB 至复核完成。')
            deadline = task.clock()+30.
            while task.clock() < deadline:
                task.before_idle()
                if buttons(pad) == ({RB},{RB}):
                    break
            else:
                raise RuntimeError('等待 RB 超时')
            require(not receiver_present(), 'receiver 已启动')
            return task.run(native, held, log)
        except SpeedExcursion as exc:
            if task.requested or attempt:
                raise
            log('速度复核 '+str(exc), task.recent[-1])
            print(f'{exc}。未请求切换。松开 RB，保持回中，等重新就绪再按。')
            deadline = task.clock()+6.
            while task.clock() < deadline:
                task.before_idle()
                # Drain a queued press/release. It can never count as the next trigger.
                if buttons(pad, allow_release=True) == (set(), set()):
                    break
            else:
                raise RuntimeError('等待松开 RB 超时')


def main():
    require_hardware()
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    task = None
    try:
        require(len(sys.argv) == 1 and sys.stdin.isatty(), '只能在现场终端运行')
        with ExitStack() as stack:
            clear = exclusive(stack)
            pair.network_check()
            hand.w.set_log_level('warn')
            _, states, diag = pair.open_right_hand(stack, observe_only=True)
            fingers = hand.position(states)
            clear()
            require(not receiver_present(), 'receiver 已启动')
            robot, kine = connect(stack)
            time.sleep(.6)

            def read():
                time.sleep(.005)
                hand.status(diag, timeout=.04)
                require(np.max(abs(hand.position(states)-fingers)) < .02, '右手手型变化')
                clear()
                return sample(robot, kine)

            task = Reentry(read)
            path = recording(f"b_reenter_{time.time_ns()}.jsonl")
            out = stack.enter_context(path.open('x'))
            print(f'备份与记录 {path}')

            def log(event, fb):
                record = dict(event=event, target_k=PROJECT_K, feedback=fb)
                if event.startswith(('速度','停止')):
                    record['recent'] = [{k:r.get(k) for k in ('host_ns','rt_frame','qd','q_deg')}
                                        for r in task.recent]
                out.write(json.dumps(record, allow_nan=False)+'\n')
                out.flush()
                os.fsync(out.fileno())

            try:
                baseline = task.prepare()
            except (Exception, KeyboardInterrupt) as exc:
                log('停止 初始采样 '+str(exc), task.recent[-1] if task.recent else None)
                raise
            describe([baseline])
            tool = baseline['controller_tool']
            if (tool['joint_k'] == list(PROJECT_K) and
                    np.linalg.norm(pair.controller_offset(baseline)) < PAUSE_MM and
                    np.linalg.norm(np.subtract(baseline['tcp_pose'],baseline['reference_tcp_pose'])[:3,3]) < PAUSE_MM):
                print('已是目标 K，位置差在范围内，未请求模式切换。')
                return
            vel, acc = ratios(tool)
            log('baseline', baseline)
            print(f'仅 B 臂，关节阻抗 → IDLE → 关节阻抗，K {list(PROJECT_K)}。'
                  f'沿用实测 D、速度 {vel:g}% 和加速度 {acc:g}%。不自动回位。')
            print('IDLE 期间可能失去支撑，重新进入时可能移动。松开 RB 只阻止后续请求，'
                  '不会撤销已发送的请求，可能停在 IDLE。')
            require(input('确认已按厂家规程保障右臂及负载在 IDLE 时的支撑，双臂停稳、右手失能、'
                          '工作区无人且净空、无其他控制、独立急停可用，输入 BIMP 继续：').strip()
                    == 'BIMP', '取消')
            pad = LinuxGamepad()
            stack.callback(pad.close)
            require(subprocess.run(['fuser','-s',pad.path]).returncode == 1, '手柄被占用')
            require(buttons(pad) == (set(),set()), '先松开全部按键')
            try:
                after = onsite(task, robot.native, pad, log)
            except (Exception, KeyboardInterrupt) as exc:
                log('停止 '+task.phase+' '+str(exc), task.recent[-1] if task.recent else task.last)
                raise
            print('复核完成，请松开 RB。未发送回位。')
            describe([after])
    except (Exception, KeyboardInterrupt) as exc:
        phase = task.phase if task else '未请求切换'
        print(f'退出，{str(exc) or "已中断"}。{phase}。', file=sys.stderr)
        if task and task.phase != '未请求切换':
            if task.last is not None:
                print(summary(task.last['controller_tool']), file=sys.stderr)
                print(f"最后采样状态 {task.last['controller_state']}，可能早于请求生效。", file=sys.stderr)
            print('松开 RB，保持现场支撑，核实控制器实际模式和 K/D。禁止直接回位，不自动重试或回滚。', file=sys.stderr)
        raise SystemExit(1) from None


if __name__ == '__main__':
    main()
