"""Recorded right-hand references. No transport, IK, or robot commands."""
import json
import math
from pathlib import Path

STANDARD_RIGHT = 'flat_hover_01'


def right_standard(height_offset_mm=0.):
    """Return the measured SDK-base flange and fixed fingers for offline planning.

    Positive offsets are upward (+Y on B). The stored seven arm angles describe
    only the recorded reference and cannot serve as IK for a different height.
    """
    dz = float(height_offset_mm)
    if not math.isfinite(dz):
        raise ValueError('height_offset_mm must be finite')
    ref = json.loads(Path(__file__).with_name(STANDARD_RIGHT + '.json').read_text(encoding='utf-8'))
    ref['height_offset_mm'] = dz
    for row, axis in zip(ref['tcp_pose'][:3], ref['axis_up_sdk_base'], strict=True):
        row[3] += dz * axis
    if dz:
        ref['reference_q_deg'] = ref.pop('q_deg')
    return ref
