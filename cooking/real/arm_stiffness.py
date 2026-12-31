"""B-arm stiffness profiles and read-only preflight. No transport here."""
import numpy as np
from ros2.arm_delta_cmd.arm_delta_cmd.joint_impedance import (
    PROJECT_K, PROJECT_D, validate_joint_impedance as check_firm_range)

from .arm_tracking import PAUSE_MM
from .flat_home import HOME, error
from .wuji_pair import pose, start_sample

BACKUP_K = (3.,3.,2.400000095,2.400000095,1.799999952,1.799999952,1.799999952)
BACKUP_D = (.180000007,)*7

# B-only onsite ramp uses the shared A/B endpoint. Preserve the original backup.
FIRM_K, FIRM_D = PROJECT_K, PROJECT_D


def check_backup(b):
    if (b['schema'] != 'b-joint-impedance-backup-v1' or b['arm'] != 'B' or
            b['samples']<100 or len(set(b['sg_frames']))<3):
        raise ValueError('右臂备份不完整')
    f=b['latest_feedback']
    pose(f)
    for k,expected in [('joint_k',BACKUP_K),('joint_d',BACKUP_D)]:
        if not np.array_equal(b[k],expected) or not np.array_equal(f['controller_tool'][k],expected):
            raise ValueError('备份与控制器记录不符')


def review(fb):
    actual,ref=pose(fb)
    start_sample(np.stack([actual,ref]),fb)
    delta,distance,_=error(actual,HOME)
    gap=ref[:3,3]-actual[:3,3]
    err=np.subtract(fb['controller_cmd_deg'],fb['q_deg'])
    k=fb['controller_tool']['joint_k']
    return dict(home_error_mm=float(distance),gap_xyz_mm=gap.tolist(),
                projected_lead_mm=float(gap@delta[:3]/max(distance,1.e-9)),
                gap_mm=float(np.linalg.norm(gap)),joint_gap_deg=err.tolist(),
                spring_delta_nm=(np.subtract(PROJECT_K,k)*err).tolist(),
                profile_k=list(PROJECT_K),preserved_d=fb['controller_tool']['joint_d'])


def check_unloaded(report):
    # Use the same lag budget in every direction for a gain change at rest.
    if report['gap_mm'] >= PAUSE_MM:
        raise RuntimeError(f"参考与实测相差 {report['gap_mm']:.3f} mm，禁止切换刚度")
