"""Separate dual-arm Hand 2 reference demo; rigid food, no cutting mechanics."""
from types import SimpleNamespace
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

from robot_core.paths import data_root
from twin_sim.kinematics import Kinematics
from twin_sim.model import SimulationModel
from twin_sim.names import RIGHT_ARM
from twin_sim.potato_contact import build_robot_potato_xml
from twin_sim.wuji2_regrasp import Wuji2RegraspSkill, build_wuji2_regrasp_xml


def build_wuji2_chopping_xml(shape):
    root = ET.fromstring(build_wuji2_regrasp_xml(shape))
    original = ET.fromstring(build_robot_potato_xml(shape))
    root.find(".//body[@name='robot_base']").append(original.find(".//body[@name='right_link1']"))
    for asset in original.findall('asset'):
        for item in asset:
            if item.get('name', '').startswith('right_'):
                root.find('asset').append(item)
    for item in original.find('actuator'):
        if item.get('name', '').startswith('act_right_'):
            root.find('actuator').append(item)
    root.find('sensor').extend(list(original.find('sensor')))
    # Restore only the original structural exclusions belonging to the right
    # arm. No new knife/hand/food exclusion is introduced.
    for item in original.find('contact'):
        if any(value.startswith('right_') for value in item.attrib.values()):
            root.find('contact').append(item)
    root.set('model', 'Wuji2 dual-arm chopping + left-hand regrasp')
    return ET.tostring(root, encoding='unicode')


def world_bounds(model, data, geoms):
    geoms = np.asarray(geoms, dtype=int)
    rotation = data.geom_xmat[geoms].reshape(-1, 3, 3)
    boxes = model.geom_aabb[geoms]
    centers = data.geom_xpos[geoms] + np.einsum('nij,nj->ni', rotation, boxes[:, :3])
    extent = np.einsum('nij,nj->ni', np.abs(rotation), boxes[:, 3:])
    return centers-extent, centers+extent


class DualArmWuji2Plant(Wuji2RegraspSkill):
    """Unchanged left skill with the original Tianji right arm restored."""
    _build_scene = staticmethod(build_wuji2_chopping_xml)

    def _observe_substep(self):
        observer = getattr(self, 'motion_observer', None)
        if observer is not None:
            observer()

    def _integrate(self):
        self.model.actuator_biasprm[self.right.actuator_ids, 0] = self.data.qfrc_bias[self.right.dof_ids]
        return super()._integrate()

    def _initialize_pose(self, m, d, k):
        self.right = SimulationModel._arm_indices(m, RIGHT_ARM)
        super()._initialize_pose(m, d, k)
        with np.load(data_root()/'recordings/recorded_hand_guarded_chop_200hz_latest.npz', allow_pickle=False) as rec:
            d.qpos[self.right.qpos_ids] = rec['right_arm_target_rad'][0]
        sim = SimpleNamespace(model=m, data=k, right=self.right, require_site=lambda n: m.site(n).id)
        ik = Kinematics(sim, self.right, 'right_tool_tip_site')
        target = ik.fk(d.qpos[self.right.qpos_ids])
        target[1, 3] -= .08
        target[2, 3] += .02
        solved = ik.ik(target, d.qpos[self.right.qpos_ids], tolerance=1e-6)
        if not solved.success:
            raise ValueError('Right knife initial pose unreachable')
        d.qpos[self.right.qpos_ids] = solved.joints_rad
        d.ctrl[self.right.actuator_ids] = d.qpos[self.right.qpos_ids]
        mujoco.mj_forward(m, d)

    def __init__(self):
        super().__init__()
        self.knife_data = mujoco.MjData(self.model)
        sim = SimpleNamespace(model=self.model, data=self.knife_data, right=self.right,
                              require_site=lambda n: self.model.site(n).id)
        self.knife_ik = Kinematics(sim, self.right, 'right_tool_tip_site')
        self.blade = self.model.geom('right_knife_blade').id
        self.food = self.model.geom('potato_collision').id
        self.hand_geoms = np.array([g for g in range(self.model.ngeom)
            if self.model.body(self.model.geom_bodyid[g]).name.startswith('l_')
            and (self.model.geom_contype[g] or self.model.geom_conaffinity[g])])


class Wuji2ChoppingDemo:
    """Alternate three support/cut segments and one regrasp, for three rounds.

    The knife is fixed during finger relocation; strokes share the wrist's
    supported-retreat clock. A full sampled Cartesian/IK path is
    checked before every knife movement, and actual geometry/contact is checked
    during integration. The rigid food is deliberately not penetrated.
    """
    def __init__(self, *, pip_guided=True, plant=None):
        self.pip_guided = pip_guided
        if plant is not None:
            self.hand = s = plant
        elif pip_guided:
            from twin_sim.wuji2_pip_guidance import PipGuidedWuji2Plant
            self.hand = s = PipGuidedWuji2Plant()
        else:
            self.hand = s = DualArmWuji2Plant()
        self.model, self.data = s.model, s.data
        self.phase, self.fault = 'HAND', ''
        self.cuts = 0
        self.followed = 0
        self.events = []
        self.queue = []
        self.motion = None
        self.stable = 0.
        self.hold_time = 0.
        self.min_hand_gap = float('inf')
        self.min_food_clearance = float('inf')
        self.peak_knife_contact = 0.
        self.last_completed = 0
        self.done = False
        self.gap = .009 if pip_guided else .012
        self.depth = .024
        self.high_clearance = .032
        self._measure()
        s.motion_observer = self._observe_motion
        self._plan(self._guide(), 1.2, 'APPROACH_KNIFE')

    def _observe_motion(self):
        self._measure()
        if self.fault:
            raise ValueError(self.fault)

    def _bounds(self, data=None):
        s = self.hand
        data = self.data if data is None else data
        lo, hi = world_bounds(self.model, data, s.hand_geoms)
        bl, bh = world_bounds(self.model, data, [s.blade])
        pl, ph = world_bounds(self.model, data, [s.food])
        return float(lo[:, 1].min()-bh[0, 1]), float(bl[0, 2]-ph[0, 2])

    def _measure(self):
        gap, food = self._bounds()
        self.min_hand_gap = min(self.min_hand_gap, gap)
        self.min_food_clearance = min(self.min_food_clearance, food)
        force = np.zeros(6)
        for i, contact in enumerate(self.data.contact):
            if self.hand.blade in (contact.geom1, contact.geom2):
                mujoco.mj_contactForce(self.model, self.data, i, force)
                self.peak_knife_contact = max(self.peak_knife_contact, float(force[0]))
        if gap < .002 or food < .002 or self.peak_knife_contact > .1:
            self.fault = 'knife_clearance_or_contact'
        if self.hand.phase == 'FAULT':
            self.fault = 'left_hand: '+self.hand.reason
        if not all(np.isfinite(x).all() for x in (self.data.qpos, self.data.qvel, self.data.ctrl)):
            self.fault = 'nonfinite'
        if self.data.warning.number.any():
            self.fault = 'mujoco_warning'
        if self.fault:
            self.phase, self.done = 'FAULT', True

    def _integrate(self):
        # Longer knife pauses need the same contact-load regulation as the
        # original support phase; keep XY/wrist fixed, regulate only tip height.
        if self.hand.phase in ('SUPPORT_RETREAT', 'HOLD'):
            self.hand.targets[:, 2] += np.clip((self.hand.loads()-self.hand.load_target)*.00010,
                                               -.00008, .00008)
            self.hand._command(np.radians(30))
        self.hand._integrate()
        self._measure()

    def _pose(self):
        s = self.hand
        s.knife_data.qpos[:] = self.data.qpos
        return s.knife_ik.fk(self.data.ctrl[s.right.actuator_ids])

    def _guide(self):
        """A separating Y plane protects every hand collision mesh, not a site."""
        target = self._pose()
        gap, food = self._bounds()
        target[1, 3] += max(0., gap-self.gap)
        target[2, 3] += self.high_clearance-food
        return target

    def _plan(self, target, duration, label):
        s, d, m = self.hand, self.data, self.model
        start = self._pose()
        s.knife_data.qpos[:] = d.qpos
        previous = d.ctrl[s.right.actuator_ids].copy()
        commands = []
        for u in np.linspace(0, 1, round(duration/s.dt)+1)[1:]:
            alpha = u**3*(10-15*u+6*u*u)
            pose = start.copy()
            pose[:3, 3] += alpha*(target[:3, 3]-start[:3, 3])
            solved = s.knife_ik.ik(pose, previous, tolerance=1e-6)
            if not solved.success or np.max(np.abs(solved.joints_rad-previous)) > .035:
                raise ValueError('knife path IK/joint-step preflight failed')
            s.knife_data.qpos[s.right.qpos_ids] = solved.joints_rad
            mujoco.mj_forward(m, s.knife_data)
            gap, food = self._bounds(s.knife_data)
            if gap < .006 or food < .004:
                raise ValueError(f'knife path clearance preflight failed: {gap}, {food}')
            previous = solved.joints_rad
            commands.append(previous.copy())
        self.queue = commands
        self.motion = label
        self.phase = label
        self.events.append({'time_s': float(d.time), 'event': label+'_START',
                            'completed_regrasps': s.completed, 'cuts': self.cuts})

    def _support_valid(self):
        s = self.hand
        return (np.all(s.loads() > .1) and np.max(s.loads()) < 3
                and np.linalg.norm(self.data.qvel[s.pv:s.pv+3]) < .02)

    def step(self):
        if self.done:
            return self.status()
        s = self.hand
        try:
            if self.queue:
                if self.motion != 'APPROACH_KNIFE' and not self._support_valid():
                    self.fault = 'support_lost_during_knife_motion'
                else:
                    self.data.ctrl[s.right.actuator_ids] = self.queue.pop(0)
                if self.motion in ('CUT_DOWN', 'CUT_UP'):
                    # Three strokes share the original support clock. Adding
                    # long pauses here changes the contact/slip dynamics.
                    s.step()
                    self._measure()
                else:
                    self._integrate()
                if not self.queue and not self.done:
                    label = self.motion
                    self.events.append({'time_s': float(self.data.time), 'event': label+'_END',
                                        'completed_regrasps': s.completed, 'cuts': self.cuts})
                    if label == 'CUT_DOWN':
                        target = self._pose()
                        target[2, 3] += self.depth
                        self._plan(target, .36, 'CUT_UP')
                    elif label == 'CUT_UP':
                        self.cuts += 1
                        self.phase = 'HAND'
                    elif label == 'APPROACH_KNIFE':
                        self.phase = 'HAND'
                    elif label == 'FOLLOW_HAND':
                        self.followed += 1
                        self.phase = 'FINAL_HOLD' if s.completed == 3 else 'HAND'
            elif self.phase == 'WAIT_FOR_HAND':
                self._integrate()
                self.stable = self.stable+s.dt if self._support_valid() else 0.
                if self.stable >= .12 and not self.done:
                    self._plan(self._guide(), .8, 'FOLLOW_HAND')
                elif self.data.time-self.wait_start > 3:
                    self.fault = 'hand_support_timeout'
            elif self.phase == 'FINAL_HOLD':
                self._integrate()
                self.hold_time += s.dt
                if self.hold_time >= 2:
                    self.done = True
                    self.phase = 'COMPLETE'
            else:
                if s.phase in ('READY', 'HOLD') and s.completed < 3:
                    s.request(f'cut-round-{s.completed}')
                s.step()
                self._measure()
                expected = s.completed*3+min(int(s.phase_clock*3), 2)+1
                if not self.done and s.phase == 'SUPPORT_RETREAT' and self.cuts < expected:
                    if not self._support_valid():
                        raise ValueError('support missing before cut')
                    target = self._pose()
                    target[2, 3] -= self.depth
                    self._plan(target, .36, 'CUT_DOWN')
                elif not self.done and s.completed > self.last_completed:
                    self.last_completed = s.completed
                    self.phase, self.stable = 'WAIT_FOR_HAND', 0.
                    self.wait_start = self.data.time
            if self.data.time > 60:
                self.fault = 'demo_timeout'
            if self.fault:
                self.phase, self.done = 'FAULT', True
        except ValueError as exc:
            self.fault = str(exc)
            self.phase, self.done = 'FAULT', True
        return self.status()

    def status(self):
        s = self.hand
        landing_error = None
        if s.completed:
            actual = np.array([self.data.geom_xpos[f.tip, 1] for f in s.fingers])
            delta = actual-s.support_tips[:, 1]-(self.data.qpos[s.pq+1]-s.start_potato[1])
            landing_error = float(np.max(np.abs(delta-s.config.retreat_m))*1000)
        return {'phase': self.phase, 'fault': self.fault, 'time_s': float(self.data.time),
                'success': bool(self.done and not self.fault and self.cuts == 9 and self.followed == 3
                                and s.completed == 3 and s.max_drift < .005
                                and landing_error is not None and landing_error < 3
                                and (not self.pip_guided or len(s.pip_gate_events) == 3)
                                and self._support_valid()),
                'pip_guided': self.pip_guided,
                'final_landing_error_mm': landing_error,
                'cuts': self.cuts, 'knife_follows': self.followed,
                'min_knife_hand_y_gap_mm': self.min_hand_gap*1000,
                'min_knife_food_z_gap_mm': self.min_food_clearance*1000,
                'peak_knife_contact_n': self.peak_knife_contact,
                'hand': s.status(),
                'scope': 'reference motion, rigid potato, no physical slicing, no hardware or PPO'}
