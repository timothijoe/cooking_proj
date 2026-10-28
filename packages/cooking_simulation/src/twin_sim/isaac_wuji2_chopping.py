"""Existing reference state machine with native PhysX feedback and integration.

MuJoCo supplies the existing model's FK/IK scratch calculations only. Native
joint and food state, contact feedback and all physical integration are owned
by the injected PhysX transport. No MuJoCo mj_step is used by this adapter.
"""
import mujoco
import numpy as np

from twin_sim.regrasp_microskill import RegraspMicroSkill
from twin_sim.wuji2_pip_guidance import PipGuidedWuji2Plant
from twin_sim.wuji2_chopping import Wuji2ChoppingDemo


class PhysxWuji2Plant(PipGuidedWuji2Plant):
    # Native rigid-contact feedback fluctuates more than the source's compliant
    # contact. Increase the commanded support load; keep all success/fault gates.
    target_load = .65

    def __init__(self, transport, initial):
        self.transport = transport
        self.initial = initial
        super().__init__()
        self.model_metadata.update(
            physical_backend='Isaac Sim Kit native PhysX',
            kinematics_backend='MuJoCo model FK/IK only; no mj_step',
            contact_feedback='native PhysX normal contact forces, distal shell + tip',
            force_limits='native drive budget plus gravity feedforward bounded by original effort limits',
            tactile_measurement='normal impulse integrated over each 20 ms control interval',
        )

    def reset(self):
        m, d, k = self.model, self.data, self.scratch
        mujoco.mj_resetData(m, d)
        self._initialize_pose(m, d, k)
        d.qpos[:] = self.initial['qpos']; d.qvel[:] = self.initial['qvel']
        d.ctrl[:] = self.initial['ctrl']
        self.palm = self.initial['palm'].copy()
        self.targets = self.initial['targets'].copy()
        mujoco.mj_forward(m, d)
        self.initial_potato = d.qpos[self.pq:self.pq+3].copy()
        self.phase, self.reason = 'READY', ''
        self.elapsed = self.stable = self.phase_clock = 0.
        self.completed = self.wrist_retreats = self.support_segment_done = 0
        self.seen_requests = set(); self.events = []
        self.max_drift = 0.; self.cancelled = False; self.first_support = None
        self.load_target = np.full(3, self.target_load)
        self.approach_scale = 1.; self.support_duration = 2.4
        self.release_duration = 1.; self.lift_height = .012; self.dip_curl_deg = 24.
        self.peak_self_contact_n = self.peak_helper_contact_n = 0.
        self.peak_object_penetration_m = self.peak_actuator_utilization = 0.
        self.landing_checks = []
        self.pip_gate_events = []; self.pip_support_events = []; self.pip_gate_stable = 0.
        self._control_loads = np.zeros(3)
        self._missing_contact_s = np.zeros(3)

    def loads(self):
        return self._control_loads.copy()

    def _start_support(self):
        # Freeze the actual XY contact anchors while retaining the existing
        # normal-force command. Resetting Z to measured tip positions drops the
        # actuator's pressure error and briefly unloads a rigid contact.
        pressure_height=self.targets[:,2].copy()
        super()._start_support()
        if self.phase=='SUPPORT_RETREAT':
            self.targets[:,2]=pressure_height

    def _integrate(self):
        m, d, transport = self.model, self.data, self.transport
        count=round(self.dt/transport.dt)
        impulse=np.zeros(3)
        for _ in range(count):
            transport.step(d.ctrl)
            impulse += transport.finger_loads*transport.dt
            d.qpos[self.qids] = transport.joint_position
            d.qvel[self.dids] = transport.joint_velocity
            pose = transport.food_pose
            d.qpos[self.pq:self.pq+3] = pose[:3]
            d.qpos[self.pq+3:self.pq+7] = pose[[6, 3, 4, 5]]
            d.qvel[self.pv:self.pv+3] = transport.food_velocity[:3]
            rotation = np.zeros(9); mujoco.mju_quat2Mat(rotation, d.qpos[self.pq+3:self.pq+7])
            d.qvel[self.pv+3:self.pv+6] = rotation.reshape(3,3).T@transport.food_velocity[3:]
            d.time = .5+transport.time
            mujoco.mj_fwdPosition(m, d)
            self.peak_self_contact_n = max(self.peak_self_contact_n, transport.self_contact_n)
            self.peak_helper_contact_n = max(self.peak_helper_contact_n, transport.helper_contact_n)
            self.peak_object_penetration_m = max(self.peak_object_penetration_m, transport.penetration_m)
            self.peak_actuator_utilization = max(self.peak_actuator_utilization, transport.force_budget_fraction)
            if np.max(transport.finger_loads)>8:
                self.reason='native_instantaneous_overload';self._phase('FAULT')
            if self.phase in ('SUPPORT_RETREAT','PIP_ALIGN','HOLD'):
                self._missing_contact_s=np.where(transport.finger_contact_counts>0,0.,
                                                 self._missing_contact_s+transport.dt)
                if np.max(self._missing_contact_s)>=self.dt-1e-10:
                    self.reason='native_contact_feedback_lost';self._phase('FAULT')
            else:
                self._missing_contact_s[:]=0.
            self._observe_substep()
        self._control_loads=impulse/(count*transport.dt)
        drift = float(np.linalg.norm(d.qpos[self.pq:self.pq+3]-self.initial_potato))
        self.max_drift = max(self.max_drift, drift)
        if (not all(np.isfinite(x).all() for x in (d.qpos, d.qvel, d.ctrl))
                or drift>.025 or np.max(self.loads())>8
                or self.peak_self_contact_n>.5 or self.peak_helper_contact_n>.1
                or self.peak_object_penetration_m>.004):
            self.reason = 'native_nonfinite_motion_load_or_collision'
            self._phase('FAULT')
        return self.status()

    def status(self):
        result = RegraspMicroSkill.status(self)
        result.update(
            hand_model='wuji2_beta2', physical_backend='native PhysX',
            load_source='native normal contact magnitudes on distal shell + sensor body',
            sensor_pad_loads_n=None,
            sensor_pad_loads_note='not separately queried; controller uses combined distal+tip contacts',
            tactile_window_s=self.dt,
            instantaneous_finger_loads_n=np.asarray(self.transport.finger_loads).tolist(),
            tip_positions_m=[self.data.geom_xpos[f.tip].tolist() for f in self.fingers],
            wrist_position_m=self.data.site_xpos[self.model.site('left_palm_tcp_site').id].tolist(),
            object_position_m=self.data.qpos[self.pq:self.pq+3].tolist(),
            peak_hand_self_contact_n=self.peak_self_contact_n,
            peak_helper_object_contact_n=self.peak_helper_contact_n,
            peak_object_penetration_mm=self.peak_object_penetration_m*1000,
            configured_force_budget_fraction=self.peak_actuator_utilization,
            landing_checks=list(self.landing_checks),
            pip_lead_mm=(self.middle_leads()*1000).tolist(),
            pip_target_lead_mm=self.lead_target*1000,
            pip_gate_events=list(self.pip_gate_events), pip_support_events=list(self.pip_support_events),
        )
        return result


class PhysxWuji2ChoppingDemo(Wuji2ChoppingDemo):
    def _measure(self):
        gap, food = self._bounds()
        self.min_hand_gap = min(self.min_hand_gap, gap)
        self.min_food_clearance = min(self.min_food_clearance, food)
        self.peak_knife_contact = max(self.peak_knife_contact, self.hand.transport.knife_contact_n)
        if gap<.002 or food<.002 or self.peak_knife_contact>.1:
            self.fault='native_knife_clearance_or_contact'
        if self.hand.phase=='FAULT': self.fault='left_hand: '+self.hand.reason
        if not all(np.isfinite(x).all() for x in (self.data.qpos,self.data.qvel,self.data.ctrl)):
            self.fault='native_nonfinite'
        if self.fault:self.phase,self.done='FAULT',True

    def status(self):
        result=super().status()
        result['scope']='native PhysX rigid-food reference chopping and regrasp; no physical slicing, no hardware, no PPO'
        return result
