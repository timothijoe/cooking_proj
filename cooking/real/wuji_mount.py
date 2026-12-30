"""Right B arm mounting geometry. SDK +Y is up and +Z is travel."""
import numpy as np

# Right M6Lite750 + Wuji Hand 2. Columns are hand axes in SDK flange.
# Rx(pi) @ Rz(+pi/2): dorsal -Y -> +X, thumb +X -> -Y, distal -Z -> +Z.
FLANGE_FROM_HAND = np.array([[0., -1., 0.], [-1., 0., 0.], [0., 0., -1.]])
MOUNT_LABEL = '右手安装 Rx(180°) @ Rz(+90°)，手背沿法兰 +X，拇指侧沿法兰 -Y'

FLANGE_FROM_HAND.setflags(write=False)
LEGACY_MOUNT = np.diag([1., -1., -1.])
LEGACY_MOUNT.setflags(write=False)


def palm_rotation(rotation):
    """Rotation from hand coordinates to the SDK base, given raw flange feedback."""
    return np.asarray(rotation) @ FLANGE_FROM_HAND
