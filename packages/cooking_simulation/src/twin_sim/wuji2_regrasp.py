"""Tianji-mounted Wuji Hand 2 Beta 2 reference regrasp migration.

The mounting transform is a simulation adapter, not a measured hardware flange
calibration. Official hand geometry/inertias and force limits are retained.
"""
from types import SimpleNamespace
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

from robot_core.paths import data_root
from twin_sim.kinematics import Kinematics
from twin_sim.model import SimulationModel, HandIndices
from twin_sim.names import LEFT_ARM
from twin_sim.potato_contact import PotatoConfig, read_contact_patch
from twin_sim.regrasp_microskill import MicroSkillConfig, RegraspMicroSkill, build_microskill_xml
from twin_sim.wuji2 import FINGERS, joint_names, scene_xml


# Hand-2-specific parked poses, in its official joint coordinates. These fingers
# do not support the potato; flex them clear of the three working fingertips.
# Do not reuse Hand 1 recording angles or alter the official actuator limits.
PARKED_JOINTS_DEG = {
    'l_thumb_cmc_flex': 0.,
    'l_thumb_cmc_abd': -15.,
    'l_thumb_mcp': 55.,
    'l_thumb_ip': 25.,
    'l_pinky_mcp_flex': 10.,
    'l_pinky_mcp_abd': 10.,
    'l_pinky_pip': 65.,
    'l_pinky_dip': 35.,
}


def build_wuji2_regrasp_xml(shape):
    root = ET.fromstring(build_microskill_xml(shape))
    for asset in root.findall('asset'):
        for model in list(asset.findall('model')):
            if model.get('name') == 'left_wuji_hand':
                asset.remove(model)
    mount = root.find(".//body[@name='left_hand_mount']")
    mount.remove(mount.find('attach'))
    # Map new +X (index side) to old -Y and new -Z (fingers) to old +Z.
    # Compensate official mount->wrist offset to retain the old wrist origin.
    mount.set('pos', '-0.00030011 0.003 0.0665')
    mount.set('quat', '0 0.7071067811865476 -0.7071067811865476 0')
    hand = ET.fromstring(scene_xml('left', 'beta2', with_mount=True))
    root.find('asset').extend(list(hand.find('asset')))
    hand_body = hand.find("./worldbody/body[@name='l_mount']")
    for joint in hand_body.iter('joint'):
        joint.attrib.setdefault('armature', '0.0002')
        joint.attrib.setdefault('damping', '0')
    wrist = hand_body.find("body[@name='l_wrist']")
    ET.SubElement(wrist, 'site', name='left_palm_tcp_site', pos='0 0 -0.07',
                  quat='0 0.7071067811865476 -0.7071067811865476 0', size='.003', rgba='0 1 1 1')
    mount.append(hand_body)
    root.find('actuator').extend(list(hand.find('actuator')))
    contact = root.find('contact')
    if contact is None:
        contact = ET.SubElement(root, 'contact')
    contact.extend(list(hand.find('contact')))
    root.set('model', 'Tianji + Wuji Hand 2 Beta 2 regrasp reference')
    return ET.tostring(root, encoding='unicode')


class Wuji2FingerSolver:
    """Constrained IK of the actual sensor mesh centre, with a DIP target."""

    def __init__(self, model, data, finger):
        self.model, self.data, self.finger = model, data, finger
        self.name = FINGERS[finger-1]
        ids = np.array([model.joint(n).id for n in joint_names()[4*(finger-1):4*finger]])
        self.qids, self.dids = model.jnt_qposadr[ids], model.jnt_dofadr[ids]
        self.limits = model.jnt_range[ids].copy()
        body = model.body(f'l_{self.name}_tip_sensor_frame').id
        self.tip = int(np.flatnonzero((model.geom_bodyid == body) & (model.geom_contype != 0))[0])
        self.potato = model.geom('potato_collision').id

    def distance(self):
        # Convex-mesh distance queries can return zero even for separated
        # meshes. A positive vertical bounding gap proves suspended clearance.
        def vertices(geom):
            mesh = self.model.geom_dataid[geom]
            start, count = self.model.mesh_vertadr[mesh], self.model.mesh_vertnum[mesh]
            return (self.model.mesh_vert[start:start+count] @ self.data.geom_xmat[geom].reshape(3, 3).T
                    + self.data.geom_xpos[geom])
        gap = float(vertices(self.tip)[:, 2].min() - vertices(self.potato)[:, 2].max())
        if gap > 0:
            return gap
        return float(mujoco.mj_geomDistance(self.model, self.data, self.potato, self.tip, .2, None))

    def solve(self, target, dip_angle):
        m, d = self.model, self.data
        def error():
            mujoco.mj_fwdPosition(m, d)
            return np.r_[np.asarray(target)-d.geom_xpos[self.tip], .03*(dip_angle-d.qpos[self.qids[3]])]
        for _ in range(160):
            residual = error()
            if np.max(np.abs(residual)) < 2e-5:
                return
            jac = np.zeros((3, m.nv))
            mujoco.mj_jacGeom(m, d, jac, None, self.tip)
            jac = np.vstack((jac[:, self.dids], [0, 0, 0, .03]))
            delta = jac.T @ np.linalg.solve(jac@jac.T+1e-8*np.eye(4), residual)
            delta *= min(1., .05/max(np.max(abs(delta)), 1e-12))
            previous = d.qpos[self.qids].copy()
            for fraction in (1, .5, .2, .1, .05, .01):
                d.qpos[self.qids] = np.clip(previous+fraction*delta, *self.limits.T)
                trial = error()
                if trial@trial < residual@residual:
                    break
            else:
                d.qpos[self.qids] = previous
                break
        residual = error()
        if np.max(abs(residual)) > .00015:
            raise ValueError(f'Wuji2 {self.name} IK residual: {residual*1000} mm')


class Wuji2RegraspSkill(RegraspMicroSkill):
    _build_scene = staticmethod(build_wuji2_regrasp_xml)
    _initial_wrist_offset = (.024, .036)
    model_metadata = {
        'hand': 'Wuji Hand 2 Beta 2 left with mount',
        'hand_joint_order': joint_names(),
        'mount_position_m': [-.00030011, .003, .0665],
        'mount_quaternion_wxyz': [0., 2**-.5, -2**-.5, 0.],
        'mount_status': 'simulation coordinate adapter; not measured hardware calibration',
        'main_finger_kp_scale': 8., 'main_finger_kv_scale': 8**.5,
        'arm_bias_force_feedforward': True,
        'force_limits': 'official bounds retained; no external applied robot force',
        'contact_feedback': 'ideal distal shell plus pad; pad loads also logged separately',
        'policy': 'reference controller; no Hand 1 PPO weights loaded',
        'parked_joint_targets_deg': PARKED_JOINTS_DEG,
    }

    def __init__(self, config=MicroSkillConfig(support_repeats=3), *, park_auxiliary=True):
        self.config = config
        self.park_auxiliary = park_auxiliary
        self.model_metadata = {**type(self).model_metadata,
                               'parked_joint_targets_deg': PARKED_JOINTS_DEG.copy() if park_auxiliary else {}}
        rng = np.random.default_rng(config.seed)
        scale = rng.uniform(.95, 1.05, 3) if config.randomize_shape else np.ones(3)
        self.shape = PotatoConfig(radii_m=tuple(np.array([.04, .065, .03])*scale),
                                  mass_kg=.22*float(np.prod(scale)), bottom_cut_m=.003,
                                  shape_seed=config.seed if config.randomize_shape else 0)
        self.model = m = mujoco.MjModel.from_xml_string(self._build_scene(self.shape))
        self.data, self.scratch = mujoco.MjData(m), mujoco.MjData(m)
        self.arm = SimulationModel._arm_indices(m, LEFT_ARM)
        ids = np.array([m.joint(n).id for n in joint_names()])
        aids = np.array([np.flatnonzero(m.actuator_trnid[:, 0] == j)[0] for j in ids])
        self.hand = HandIndices(ids, m.jnt_qposadr[ids], m.jnt_dofadr[ids], aids)
        sim = SimpleNamespace(model=m, data=self.scratch, left=self.arm,
                              require_site=lambda n: m.site(n).id)
        self.ik = Kinematics(sim, self.arm, 'left_palm_tcp_site')
        self.fingers = [Wuji2FingerSolver(m, self.scratch, f) for f in (2, 3, 4)]
        self.qids = m.jnt_qposadr[m.actuator_trnid[:, 0]]
        self.dids = m.jnt_dofadr[m.actuator_trnid[:, 0]]
        self.pq = int(m.jnt_qposadr[m.joint('potato_free').id])
        self.pv = int(m.jnt_dofadr[m.joint('potato_free').id])
        # Hand 2 task tracking gains; preserve official actuator torque bounds.
        # These simulation gains are not hardware calibration.
        controlled = aids[4:16]
        m.actuator_gainprm[controlled, 0] *= 8
        m.actuator_biasprm[controlled, 1] *= 8
        m.actuator_biasprm[controlled, 2] *= np.sqrt(8)
        self.distal_contact_geoms = []
        for finger in self.fingers:
            body = m.body(f'l_{finger.name}_distal').id
            geoms = np.flatnonzero((m.geom_bodyid == body) & (m.geom_contype != 0)).tolist()
            self.distal_contact_geoms.append(geoms + [finger.tip])
        self.reset()

    def loads(self):
        # The official distal shell also touches the object. Count its contact
        # in the reference feedback so an unsensed shell cannot be overdriven.
        # This is ideal distal-segment load, NOT the hardware pad sensor signal.
        return np.array([read_contact_patch(self.model, self.data, ids).normal_force_n
                         for ids in self.distal_contact_geoms])

    def reset(self):
        self.model.actuator_biasprm[self.arm.actuator_ids, 0] = 0
        super().reset()
        self.peak_self_contact_n = 0.
        self.peak_helper_contact_n = 0.
        self.peak_object_penetration_m = 0.
        self.peak_actuator_utilization = 0.
        self.landing_checks = []

    def step(self):
        completed = self.completed
        super().step()
        if self.completed > completed:
            actual = np.array([self.data.geom_xpos[f.tip] for f in self.fingers])
            displacement = ((actual[:, 1]-self.support_tips[:, 1])
                            -(self.data.qpos[self.pq+1]-self.start_potato[1]))
            self.landing_checks.append({'round': self.completed,
                                        'retreat_mm': (displacement*1000).tolist(),
                                        'error_mm': ((displacement-self.config.retreat_m)*1000).tolist(),
                                        'max_object_drift_mm': self.max_drift*1000})
        return self.status()

    def _initialize_pose(self, m, d, k):
        with np.load(data_root()/'recordings/recorded_hand_guarded_chop_200hz_latest.npz', allow_pickle=False) as rec:
            d.qpos[self.arm.qpos_ids] = rec['left_arm_target_rad'][0]
        # Only the arm seed is reused: hand angles are solved for Hand 2.
        k.qpos[:] = d.qpos
        for name, degrees in (PARKED_JOINTS_DEG.items() if self.park_auxiliary else ()):
            joint = m.joint(name)
            target = np.radians(degrees)
            if not joint.range[0] <= target <= joint.range[1]:
                raise ValueError(f'Wuji2 parked joint outside limits: {name}')
            k.qpos[joint.qposadr[0]] = target
        for f in self.fingers:
            k.qpos[f.qids] = [.6, 0, .8, np.radians(30)]
        self.palm = self.ik.fk(k.qpos[self.arm.qpos_ids])
        self.palm[1, 3] += self._initial_wrist_offset[0]
        self.palm[2, 3] += self._initial_wrist_offset[1]
        result = self.ik.ik(self.palm, k.qpos[self.arm.qpos_ids])
        if not result.success:
            raise ValueError('Wuji2 initial wrist unreachable')
        k.qpos[self.arm.qpos_ids] = result.joints_rad
        mujoco.mj_forward(m, k)
        self.targets = np.array([[.410, -.017, .326], [.434, -.019, .326], [.454, -.013, .326]])
        for f, target in zip(self.fingers, self.targets):
            f.solve(target, dip_angle=np.radians(getattr(self, 'distal_curl_deg', 30)))
        d.qpos[self.qids] = k.qpos[self.qids]
        d.ctrl[:] = d.qpos[self.qids]
        mujoco.mj_forward(m, d)
        m.actuator_biasprm[self.arm.actuator_ids, 0] = d.qfrc_bias[self.arm.dof_ids]
        if any(f.distance() < .005 for f in self.fingers):
            raise ValueError(f'Wuji2 fingers must start clear of the potato: {[f.distance() for f in self.fingers]}')

    def _integrate(self):
        # Model-based arm bias-force feedforward through the position actuator;
        # MuJoCo still clips the sum to the original actuator/joint force limit.
        self.model.actuator_biasprm[self.arm.actuator_ids, 0] = self.data.qfrc_bias[self.arm.dof_ids]
        m, d = self.model, self.data
        potato = m.geom('potato_collision').id
        for _ in range(10):
            mujoco.mj_step(m, d)
            self._observe_substep()
            force = np.zeros(6)
            for i, contact in enumerate(d.contact):
                mujoco.mj_contactForce(m, d, i, force)
                bodies = [m.body(m.geom_bodyid[g]).name for g in (contact.geom1, contact.geom2)]
                if all(name.startswith('l_') for name in bodies):
                    self.peak_self_contact_n = max(self.peak_self_contact_n, float(force[0]))
                if potato in (contact.geom1, contact.geom2):
                    self.peak_object_penetration_m = max(self.peak_object_penetration_m, -float(contact.dist))
                    if any(name.startswith(('l_thumb_', 'l_pinky_')) for name in bodies):
                        self.peak_helper_contact_n = max(self.peak_helper_contact_n, float(force[0]))
            limits = np.max(np.abs(m.actuator_forcerange), axis=1)
            self.peak_actuator_utilization = max(self.peak_actuator_utilization,
                                               float(np.max(np.abs(d.actuator_force)/limits)))
        drift = float(np.linalg.norm(d.qpos[self.pq:self.pq+3]-self.initial_potato))
        self.max_drift = max(self.max_drift, drift)
        if (not all(np.isfinite(v).all() for v in (d.qpos, d.qvel, d.ctrl))
                or drift > .025 or np.max(self.loads()) > 8 or np.any(d.warning.number)
                or self.peak_self_contact_n > .5 or self.peak_helper_contact_n > .1
                or self.peak_object_penetration_m > .004):
            self.reason = 'nonfinite_or_excess_motion_load_or_collision'
            self._phase('FAULT')
        return self.status()

    def _observe_substep(self):
        """Optional diagnostics for composed scenes; standalone behavior unchanged."""
        pass

    def status(self):
        status = super().status()
        status.update({
            'hand_model': 'wuji2_beta2',
            'load_source': 'ideal distal-shell + sensor-pad contact (not hardware tactile)',
            'sensor_pad_loads_n': [read_contact_patch(self.model, self.data, [f.tip]).normal_force_n
                                   for f in self.fingers],
            'tip_positions_m': [self.data.geom_xpos[f.tip].tolist() for f in self.fingers],
            'wrist_position_m': self.data.site_xpos[self.model.site('left_palm_tcp_site').id].tolist(),
            'object_position_m': self.data.qpos[self.pq:self.pq+3].tolist(),
            'peak_hand_self_contact_n': self.peak_self_contact_n,
            'peak_helper_object_contact_n': self.peak_helper_contact_n,
            'peak_object_penetration_mm': self.peak_object_penetration_m*1000,
            'peak_actuator_utilization': self.peak_actuator_utilization,
            'landing_checks': list(self.landing_checks),
        })
        return status
