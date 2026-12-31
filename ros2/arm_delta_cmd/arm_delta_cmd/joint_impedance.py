"""Shared A (left) and B (right) M6 Lite joint impedance targets. No device I/O."""
import math


PROJECT_K = (6., 6., 6., 5., 3., 3., 2.)
PROJECT_D = (.3,) * 7
MAX_K = (8., 8., 6., 6., 5., 5., 5.)


def validate_joint_impedance(k, d):
    if len(k) != 7 or len(d) != 7:
        raise ValueError('M6 Lite 需要七轴 K 和七轴 D')
    for joint, (stiffness, damping, limit) in enumerate(zip(k, d, MAX_K), 1):
        if not .1 <= stiffness <= limit:
            raise ValueError(f'J{joint} K 超出 M6 Lite 范围 0.1～{limit:g} N·m/°')
        if not .1 <= damping <= .6:
            raise ValueError(f'J{joint} D 超出 M6 Lite 范围 0.1～0.6')


def matches_project(k, d):
    """Allow the SDK float32 representation, e.g. 0.300000012 for 0.3."""
    return all(len(values) == 7 and all(math.isclose(x, y, abs_tol=1e-6, rel_tol=0.)
                                       for x, y in zip(values, target))
               for values, target in ((k, PROJECT_K), (d, PROJECT_D)))
