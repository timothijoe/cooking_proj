"""Compare saved B-arm motion across directions, without a ROS or SDK session."""
import argparse
import json
from pathlib import Path

import numpy as np

from cooking.real.arm_response import response, summary
from cooking.real import flat_home as home
from .arm_tracking_replay import FILES, OUT, ROOT, integrate, recording

SNAPSHOTS = {'home': 'post_1798632040189254782.json', 'trip': 'post_1798631846619248083.json'}
LEGACY = {'old_positive':'pair-J-1798381362275603604.json',
          'old_negative':'pair-J-1798381788660768817.json'}


def start_response(rows, retreat):
    """Stress test against measured motion as a function of requested Z travel.

    Use only the first monotone branch in the same direction. This is a
    displacement-dependent hypothesis, not a prediction of the new time law.
    Do not synthesize a reversal from an unrelated stroke.
    """
    sign = 1 if retreat else -1
    ref = np.array([r['reference_tcp_pose'] for r in rows])
    pose = np.array([r['tcp_pose'] for r in rows])
    z = sign*(ref[:,2,3]-ref[0,2,3])
    end = next((i+1 for i,v in enumerate(np.diff(z)) if v < 0.),len(z))
    if end < 2 or z[end-1] <= 0:
        raise ValueError('方向不符或无有效参考行程')
    p, r = pose[0], ref[0]
    task = (home.RoundTrip if retreat else home.Return)(p,0.,reference=r)
    reason = '预览结束'
    for tick in range(1,251):
        now = tick/home.RATE
        advance = sign*(r[2,3]-ref[0,2,3])
        if not 0. <= advance <= z[end-1]:
            reason = '超出已记录行程，未外推'
            break
        j = int(np.searchsorted(z[:end], advance, side='left'))
        if j:
            frac = (advance-z[j-1])/(z[j]-z[j-1])
            p = pose[j-1]*(1-frac)+pose[j]*frac
            u,_,vt = np.linalg.svd(p[:3,:3])
            p[:3,:3] = u@vt
        try:
            cmd = task.tick(p,now,reference=r)
        except RuntimeError as exc:
            reason = str(exc)
            break
        if task.done or (retreat and not task.outbound):
            reason = '本段通过复核'
            break
        r = integrate(r,cmd)
    return dict(result=reason, time_s=now, requested_dz_mm=float(r[2,3]-ref[0,2,3]),
                measured_dz_mm=float(p[2,3]-pose[0,2,3]))


def audit(old):
    results = {}
    for k,filename in FILES.items():
        rows = recording(k)
        snapshot = json.loads((ROOT/'experiments/flat_hover_retreat5_01'/SNAPSHOTS[k]).read_text())
        if snapshot['arm'] != 'B' or not snapshot['valid']:
            raise ValueError('存档不匹配')
        r = response(rows, snapshot=snapshot)
        r.update(record=filename,snapshot=SNAPSHOTS[k],
                 snapshot_age_s=(rows[0]['host_ns']-snapshot['host_ns'])*1e-9,
                 matched_start=start_response(rows,k=='trip'))
        results[k] = r
    for k,filename in LEGACY.items():
        rows = json.loads((old/filename).read_text())['arm_trace']
        results[k] = dict(record=filename,**response(rows))
    return results


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--old',type=Path,default=ROOT/'recordings/omi_right',
                        help='旧版 pair-J 记录所在目录，默认使用本地迁移副本')
    args = parser.parse_args()
    data = audit(args.old)
    for k, item in data.items():
        print(k,summary(item))
        print('J2 目标首次变化 0.075° 时实测变化',round(item['j2_measured_at_0p075_deg'],6),'°')
        if k in FILES:
            print('局部估算最大残差',round(item['max_residual_mm'],4),'mm')
            print('按历史位移响应模拟起步',item['matched_start'])
    OUT.mkdir(parents=True,exist_ok=True)
    (OUT/'joint_response.json').write_text(json.dumps(data,indent=2,ensure_ascii=False)+'\n')


if __name__ == '__main__':
    main()
