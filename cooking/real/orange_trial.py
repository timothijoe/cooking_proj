"""Supervised V5-B trials. Read and verify the original MIT settings without writing gains."""
from contextlib import contextmanager
import json
import os
import time

import numpy as np

from . import wuji_air as hand, fingers_only, cplus_once
from .orange_profile import OFFSETS_MM
from .resources import recording, require_hardware, w
from .wuji_air import require

BASE = [(5., .1)]*20
PROFILE = dict(version=4, middle_s1_settle_deg=fingers_only.ORANGE_MIDDLE_S1_DEG,
               sn=hand.SN, offsets_mm=list(OFFSETS_MM), kp=[v[0] for v in BASE],
               kd=.1, lift_mm=4, speed=1.5, retreat_mm=5)


class PresetPacer:
    """Slow the common A phase only. Never catch up by jumping ahead."""
    def __init__(self):
        self.frames = []
        self.hold_since = None

    def advance(self, now, target, actual, error):
        # Always compare feedback to the last sent target, even on a fault.
        frame = dict(time_s=now,target_rad=target.tolist(),actual_rad=actual.tolist(),phase_rate=0.)
        self.frames.append(frame)
        if not error < .04:
            return 0.  # segment raises its original tracking error immediately
        degrees = float(np.degrees(error))
        if degrees >= 1.6 and self.hold_since is None:
            self.hold_since = now
        if self.hold_since is not None:
            if degrees <= 1.2:
                self.hold_since = None
            elif now-self.hold_since >= .35:
                raise RuntimeError('A 预摆保持目标 0.35 秒后仍未跟上，'+
                                   fingers_only.joint_error(actual,target,slice(None)))
        frame['phase_rate'] = (0. if self.hold_since is not None else
                               min(1.,max(.25,1.-(degrees-1.2)*1.875)))
        return frame['phase_rate']


def read_params(device):
    require(device.serial_number == hand.SN and device.control_mode().get() == w.ControlMode.Mit,
            'V5-B 仅接受指定右手旧 MIT 模式')
    gains = device.mit_params().get()
    limits = device.effort_limit().get()
    require(len(gains)==len(limits)==20 and all(g is not None for g in gains)
            and all(v is not None and 0<v<=1 for v in limits), '右手增益或电流上限回读异常')
    return [(g.kp,g.kd) for g in gains], list(limits)


def verify_base(device, diag, limits=None):
    gains, current = read_params(device)
    require(np.allclose(gains,BASE,rtol=0,atol=1e-5),
            '右手须保持原 MIT 参数 Kp 5、Kd 0.1，参数不符，未写入')
    require(limits is None or current==limits,'右手电流上限变化')
    hand.status(diag)
    return gains, current


def require_air():
    path = recording('orange_last_air.json')
    msg = '尚无原阻抗版悬空单轮及失能复核通过记录，请先运行 air'
    require(path.is_file(),msg)
    data = json.loads(path.read_text())
    require(data.get('profile')==PROFILE and data.get('passed') is True,msg)


def air_result(path, passed):
    dest = recording('orange_last_air.json')
    tmp = dest.with_suffix('.tmp')
    tmp.write_text(json.dumps(dict(profile=PROFILE,record=str(path),passed=passed)))
    tmp.replace(dest)


@contextmanager
def trial_params(device, diag, task):
    """Verify the same baseline before A and after the inner trial disables."""
    require_hardware()
    phase = task.orange
    require(phase in ('air','fruit'), '未知试验')
    if phase=='fruit':
        require_air()
    original, limits = verify_base(device,diag)
    path = recording(f'orange_{phase}_{time.time_ns()}.jsonl')
    with path.open('x') as out:
        def log(event, **data):
            print(json.dumps(dict(event=event,ns=time.time_ns(),**data),allow_nan=False),file=out,flush=True)
            os.fsync(out.fileno())
        log('baseline',profile=PROFILE,original=original,limits=limits)
        print('右手失能，沿用原 MIT 阻抗，20 关节 Kp 5、Kd 0.1。试验记录',path,flush=True)
        if phase=='air':
            air_result(path,False)
        task.pacer = PresetPacer()
        normal = False
        reason = None
        try:
            yield
            normal = True
        except BaseException as exc:
            normal = isinstance(exc,(fingers_only.ReleasedRB,cplus_once.RequestHome))
            reason = f'{type(exc).__name__} {exc}'
            raise
        finally:
            try:
                verify_base(device,diag,limits)
            except BaseException:
                print('右手失能或原阻抗复核未通过，请停止试验并核对设备。',flush=True)
                raise
            passed = normal and task.orange_complete
            log('disabled',passed=passed,reason=reason,completed=getattr(task,'completed',None))
            print('右手已失能，原 MIT 参数复核通过。',flush=True)
            if task.pacer.frames:
                trace = path.with_suffix('.preset.json')
                with trace.open('x') as f:
                    json.dump(task.pacer.frames,f,allow_nan=False)
                print('A 预摆逐帧记录',trace,flush=True)
            if passed and phase=='air':
                air_result(path,True)
                print('V5-B 原阻抗悬空倒手与失能复核通过。',flush=True)
