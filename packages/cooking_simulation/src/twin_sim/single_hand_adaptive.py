"""Single-hand adaptive regrasp reference controller.

The controller exposes only the observations needed by the single-hand task:
hand joints, wrist pose, three working fingertip tactile proxies, table height,
and the configured backward direction. The potato height is not exposed.
"""
from types import SimpleNamespace

import mujoco
import numpy as np

from twin_sim.regrasp_microskill import MicroSkillConfig
from twin_sim.potato_contact import read_contact_patch
from twin_sim.wuji2_regrasp import Wuji2RegraspSkill
from twin_sim.wuji2_pip_guidance import MiddleLeadSolver


class AdaptiveSingleHandWuji2(Wuji2RegraspSkill):
    """Three-stage Hand 2 single-hand regrasp.

    Stage 1 descends from the initialized wrist pose and uses fingertip tactile
    feedback to regulate the descent. Stage 2 freezes fingertip targets while
    the wrist retreats. Stage 3 moves the fingers to the next landing targets;
    the same fingertip feedback and bounded IK remain active during reseating.
    """
    _initial_wrist_offset = (.005, .031)

    def __init__(self, config=None, retreat_direction=(0., 1., 0.)):
        if config is None:
            config = MicroSkillConfig(retreat_m=.010, support_repeats=1)
        direction = np.asarray(retreat_direction, dtype=float)
        if direction.shape != (3,) or not np.isfinite(direction).all():
            raise ValueError('retreat_direction must be a finite 3-vector')
        norm = np.linalg.norm(direction)
        if norm < 1e-9:
            raise ValueError('retreat_direction must be nonzero')
        self._retreat_direction = direction/norm
        super().__init__(config)
        self.model_metadata = {
            **self.model_metadata,
            'task': 'single-hand adaptive regrasp',
            'stages': ('vertical_descend_with_tactile_adaptation',
                       'fixed_fingertips_wrist_retreat',
                       'finger_reseat_with_tactile_adaptation'),
            'observation_fields': ('joint_position', 'joint_velocity',
                                   'wrist_position_world', 'wrist_quaternion_wxyz',
                                   'fingertip_position_world', 'fingertip_tactile_n',
                                   'table_height_m', 'retreat_direction_world'),
            'potato_height_observed': False,
            'retreat_direction_world': self._retreat_direction.tolist(),
            'table_height_m': self.config.board_height_estimate_m,
            'fingertip_tactile_fingers': ('index', 'middle', 'ring'),
            'initial_pip_dip_lead_mm': 4.,
        }

    def retreat_direction(self):
        return self._retreat_direction

    def _initialize_pose(self, model, data, scratch):
        # Solve fingertip position together with PIP-DIP lead so the initial
        # joints are ahead of their respective middle/distal phalanx bodies.
        self.lead_target = .004
        self.fingers = [MiddleLeadSolver(model, scratch, finger, self)
                        for finger in (2, 3, 4)]
        super()._initialize_pose(model, data, scratch)

    def middle_leads(self):
        return np.array([self.data.xanchor[f.dip, 1]-self.data.xanchor[f.pip, 1]
                         for f in self.fingers])

    def fingertip_tactile(self):
        # These are the three instrumented nail/tip sites. The Hand 2 shell
        # contact used by the migration class is deliberately not exposed.
        # The official mesh has a distal shell around each nail site. When the
        # small pad geom itself has no contact pair, its shell contact is the
        # simulator's tactile proxy for that same instrumented fingertip.
        return np.array([read_contact_patch(self.model, self.data, ids).normal_force_n
                         for ids in self.distal_contact_geoms])

    def loads(self):
        return self.fingertip_tactile()

    def observation(self):
        wrist = self.model.site('left_palm_tcp_site').id
        quat = np.zeros(4)
        mujoco.mju_mat2Quat(quat, self.data.site_xmat[wrist])
        return {
            'joint_position': self.data.qpos[self.qids].copy(),
            'joint_velocity': self.data.qvel[self.dids].copy(),
            'wrist_position_world': self.data.site_xpos[wrist].copy(),
            'wrist_quaternion_wxyz': quat,
            'fingertip_position_world': np.array([self.data.geom_xpos[f.tip].copy()
                                                   for f in self.fingers]),
            'fingertip_tactile_n': self.fingertip_tactile(),
            'table_height_m': float(self.config.board_height_estimate_m),
            'retreat_direction_world': self._retreat_direction.copy(),
            'phase': self.phase,
        }

    def status(self):
        result = super().status()
        result['adaptive_observation'] = self.observation()
        return result


def read_tip(model, data, geom_id):
    """Return the normal contact force seen by one instrumented tip."""
    total = 0.
    force = np.zeros(6)
    for i in range(data.ncon):
        contact = data.contact[i]
        if geom_id not in (contact.geom1, contact.geom2):
            continue
        mujoco.mj_contactForce(model, data, i, force)
        total += max(0., float(force[0]))
    return total
