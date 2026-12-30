"""Hand geometry checks and height estimates, without actuator commands."""
from functools import lru_cache
from xml.etree import ElementTree

import numpy as np

from .poses import right_standard
from .resources import MODEL
from .wuji_mount import palm_rotation

# StationaryArm accepts TCPs within 2 mm of flat_hover_01. Use the lowest
# allowed TCP height, the v6 mount, and an infinite plane at the model sponge top.
BASE_Z_MM = 454.812088
SPONGE_Z_MM = 92.49973
WRIST_IN_MOUNT_MM = np.array([3., .25016, -28.5])
MIN_HEIGHT_MM = 20.
MIN_GAP_MM = 2.
DIGITS = ('thumb', 'index_finger', 'middle_finger', 'ring_finger', 'pinky')
PARTS = ('proximal', 'proximal_abd', 'middle', 'distal', 'tip_sensor_frame')


@lru_cache(maxsize=1)
def _hand():
    import mujoco as mj
    root = ElementTree.parse(MODEL).getroot()
    for mesh in root.iter('mesh'):
        mesh.set('filename', str((MODEL.parent/mesh.get('filename')).resolve(strict=True)))
    ElementTree.SubElement(ElementTree.SubElement(root, 'mujoco'), 'compiler',
                           strippath='false', fusestatic='false')
    model = mj.MjModel.from_xml_string(ElementTree.tostring(root, encoding='unicode'))
    names = tuple(model.body(i).name for i in model.geom_bodyid)
    expected = {'r_wrist', *(f'r_{n}_{p}' for n in DIGITS for p in PARTS)}
    if (model.nq != 20 or model.ngeom != len(expected) or set(names) != expected
            or [model.joint(i).name for i in range(model.nq)] != right_standard()['right_hand']['joint_names']
            or not np.all(model.geom_type == mj.mjtGeom.mjGEOM_MESH)
            or not np.all(model.geom_contype & model.geom_conaffinity)):
        raise RuntimeError('右手碰撞网格或关节顺序不符，拒绝预摆')
    # The palm and the two proximal components of each MCP share their
    # mechanical joint. Keep palm-to-middle/distal/tip and inter-digit checks.
    wrist = names.index('r_wrist')
    shared = {tuple(sorted((wrist, names.index(f'r_{n}_{p}'))))
              for n in DIGITS for p in PARTS[:2]}
    model.geom_margin[:] = MIN_GAP_MM / 1000.
    return model, names, shared


def _vertical(rotation, tcp_y_mm):
    up = palm_rotation(rotation)[1]
    a = 2*np.arctan(8.1995e-6)  # v6 wrist mounting rotation
    wrist_up = up @ np.array([[np.cos(a),-np.sin(a),0.],
                              [np.sin(a),np.cos(a),0.],[0.,0.,1.]])
    return wrist_up, BASE_Z_MM + tcp_y_mm + up @ WRIST_IN_MOUNT_MM - SPONGE_Z_MM


def pad_heights(q, tcp):
    """Lowest distal and sensor mesh vertices above the model sponge plane, mm."""
    import mujoco as mj
    model, names, _ = _hand()
    d = mj.MjData(model)
    d.qpos[:] = np.asarray(q).reshape(20)
    mj.mj_fwdPosition(model, d)
    tcp = np.asarray(tcp)
    up, origin = _vertical(tcp[:3,:3], tcp[1,3])
    def low(i):
        mesh = model.geom_dataid[i]
        v = model.mesh_vertadr[mesh]
        verts = model.mesh_vert[v:v+model.mesh_vertnum[mesh]]
        z = verts @ (up @ d.geom_xmat[i].reshape(3,3))
        return origin + 1000*(d.geom_xpos[i] @ up + z.min())
    return np.array([min(low(names.index(f'r_{digit}_{part}')) for part in PARTS[-2:])
                     for digit in DIGITS[1:4]])


def check_sweep(paths, rotation):
    """Sample the controller's linear interpolants without stepping or commanding hardware."""
    try:
        import mujoco as mj
        model, names, shared = _hand()
        data = mj.MjData(model)
    except (ImportError, OSError, ValueError, ElementTree.ParseError) as exc:
        raise RuntimeError(f'无法加载右手碰撞模型，拒绝预摆。{exc}') from exc
    ref = right_standard()
    wrist_up, origin = _vertical(rotation, ref['tcp_pose'][1][3] - 2.)
    lower_bound = np.inf
    samples = 0
    labels = ('A 预摆', '食指', '中指和无名指')
    if len(paths) == 4:
        labels += ('三指回到 C+',)
    for stage, path in zip(labels, paths, strict=True):
        # Adjacent samples differ by at most 0.15 degrees in every joint.
        n = max(1, int(np.ceil(np.max(abs(np.diff(path,axis=0)))/np.deg2rad(.15))))
        for i in range(100*n+1):
            k = min(i//n,99)
            data.qpos[:] = path[k]+(i/n-k)*(path[k+1]-path[k])
            mj.mj_fwdPosition(model, data)
            samples += 1
            for c in data.contact:
                x,y = sorted(map(int,c.geom))
                if (x,y) in shared:
                    continue
                if not np.isfinite(c.dist) or c.dist*1000 < MIN_GAP_MM:
                    raise RuntimeError(f'{stage} {i/n:.1f}% 模型间距不足，{names[x]} 与 '
                                       f'{names[y]} 间距 {c.dist*1000:.2f} mm，未使能')
            # Project oriented boxes enclosing all 26 meshes onto SDK +Y.
            axes = wrist_up @ data.geom_xmat.reshape(-1,3,3)
            low = data.geom_xpos @ wrist_up + (
                axes*model.geom_aabb[:,:3] - abs(axes)*model.geom_aabb[:,3:]).sum(axis=1)
            height = origin + 1000*low.min()
            if not np.isfinite(height) or height < MIN_HEIGHT_MM:
                raise RuntimeError(f'{stage} {i/n:.1f}% 模型净空下界 {height:.1f} mm，'
                                   f'要求至少 {MIN_HEIGHT_MM:g} mm，未使能')
            lower_bound = min(lower_bound, height)
    return samples, lower_bound
