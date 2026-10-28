"""Independent index/middle regrasp variant; simulation reference, not RL."""
import mujoco
import numpy as np

from twin_sim.single_hand_adaptive import AdaptiveSingleHandWuji2


class AdaptiveTwoFingerWuji2(AdaptiveSingleHandWuji2):
    """Use two load channels and park the ring finger before physics starts.

    Reuses the existing state machine without changing the three-finger class.
    Both working fingers lift together; the table supports the object then.
    """

    ring_park_deg = (10., 0., 65., 35.)

    def __init__(self, config=None, retreat_direction=(0., 1., 0.)):
        super().__init__(config, retreat_direction)
        self.model_metadata.update(
            task='two-finger adaptive regrasp',
            working_fingers=['index_finger', 'middle_finger'],
            fingertip_tactile_fingers=['index', 'middle'],
            parked_fingers=['thumb', 'ring_finger', 'pinky'],
            ring_park_deg=list(self.ring_park_deg),
            policy='rule-based contact feedback and bounded IK; no RL',
            release_mode='both working fingers lift; table supports object',
        )
        self.model_metadata['parked_joint_targets_deg'].update({
            f'l_ring_finger_{joint}': degrees
            for joint, degrees in zip(('mcp_flex', 'mcp_abd', 'pip', 'dip'), self.ring_park_deg)
        })

    def _initialize_pose(self, model, data, scratch):
        # Reuse the suspended geometry seed, then remove the ring solver before
        # any physical settling or online control. Its collisions stay enabled.
        super()._initialize_pose(model, data, scratch)
        ring = self.fingers[2]
        self.ring_qids = ring.qids.copy()
        pose = np.radians(self.ring_park_deg)
        if np.any(pose < ring.limits[:, 0]) or np.any(pose > ring.limits[:, 1]):
            raise ValueError('ring parking pose exceeds official joint limits')
        data.qpos[ring.qids] = pose
        data.ctrl[:] = data.qpos[self.qids]
        scratch.qpos[:] = data.qpos
        self.fingers = self.fingers[:2]
        self.targets = self.targets[:2].copy()
        self.distal_contact_geoms = []
        for finger in self.fingers:
            body = model.body(f'l_{finger.name}_distal').id
            geoms = np.flatnonzero((model.geom_bodyid == body)
                                  & (model.geom_contype != 0)).tolist()
            self.distal_contact_geoms.append(geoms + [finger.tip])
        self.ring_geoms = [i for i in range(model.ngeom)
                           if model.body(model.geom_bodyid[i]).name.startswith('l_ring_finger_')]
        mujoco.mj_forward(model, data)
        model.actuator_biasprm[self.arm.actuator_ids, 0] = data.qfrc_bias[self.arm.dof_ids]

    def reset(self):
        super().reset()
        self.load_target = np.full(2, .65)
        self.peak_ring_object_contact_n = 0.
        self.max_object_rotation_deg = 0.
        self.initial_object_quaternion = self.data.qpos[self.pq+3:self.pq+7].copy()

    def _observe_substep(self):
        potato = self.model.geom('potato_collision').id
        force = np.zeros(6)
        for i, contact in enumerate(self.data.contact):
            pair = (contact.geom1, contact.geom2)
            if potato in pair and any(g in self.ring_geoms for g in pair):
                mujoco.mj_contactForce(self.model, self.data, i, force)
                self.peak_ring_object_contact_n = max(self.peak_ring_object_contact_n,
                                                       float(force[0]))
                self.peak_helper_contact_n = max(self.peak_helper_contact_n, float(force[0]))
        quat = self.data.qpos[self.pq+3:self.pq+7]
        angle = np.degrees(2*np.arccos(np.clip(abs(quat @ self.initial_object_quaternion), 0., 1.)))
        self.max_object_rotation_deg = max(self.max_object_rotation_deg, float(angle))

    def status(self):
        result = super().status()
        result.update(
            working_fingers=['index_finger', 'middle_finger'],
            peak_ring_object_contact_n=self.peak_ring_object_contact_n,
            max_object_rotation_deg=self.max_object_rotation_deg,
        )
        return result
