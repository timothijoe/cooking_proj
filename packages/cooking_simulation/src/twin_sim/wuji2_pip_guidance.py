"""Middle-phalanx geometry for Hand 2 knife guidance (world forward = -Y)."""
from dataclasses import replace
import mujoco
import numpy as np

from twin_sim.wuji2 import FINGERS
from twin_sim.wuji2_regrasp import Wuji2FingerSolver
from twin_sim.wuji2_chopping import DualArmWuji2Plant


class MiddleLeadSolver(Wuji2FingerSolver):
    def __init__(self, model, data, finger, owner):
        super().__init__(model, data, finger)
        self.owner = owner
        self.pip = model.joint(f'l_{FINGERS[finger-1]}_pip').id
        self.dip = model.joint(f'l_{FINGERS[finger-1]}_dip').id

    def solve(self, target, dip_angle):
        m, d = self.model, self.data
        def error():
            mujoco.mj_fwdPosition(m, d)
            lead = d.xanchor[self.dip, 1]-d.xanchor[self.pip, 1]
            residual = [*(np.asarray(target)-d.geom_xpos[self.tip]),
                         self.owner.lead_target-lead]
            if getattr(self.owner, 'extension_active', False):
                u = self.owner.extension_u
                idx = self.owner.fingers.index(self)
                desired = self.owner.extension_start[idx]*(1-u)+self.owner.extension_end[idx]*u
                residual.extend(self.owner.extension_weight *
                                (desired-d.qpos[[self.qids[2], self.qids[3]]]))
            return np.asarray(residual)
        for _ in range(200):
            residual = error()
            if np.max(np.abs(residual)) < 2e-5:
                return
            tip = np.zeros((3, m.nv))
            pip, dip = np.zeros_like(tip), np.zeros_like(tip)
            mujoco.mj_jacGeom(m, d, tip, None, self.tip)
            mujoco.mj_jac(m, d, pip, None, d.xanchor[self.pip], m.jnt_bodyid[self.pip])
            mujoco.mj_jac(m, d, dip, None, d.xanchor[self.dip], m.jnt_bodyid[self.dip])
            rows = [*tip[:, self.dids], (dip-pip)[1, self.dids]]
            if residual.size == 6:
                rows.extend([self.owner.extension_weight*np.eye(4)[2],
                             self.owner.extension_weight*np.eye(4)[3]])
            jac = np.vstack(rows)
            delta = jac.T @ np.linalg.solve(jac@jac.T+1e-8*np.eye(jac.shape[0]), residual)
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
        hard_error = np.max(abs(residual[:4]))
        soft_error = np.max(abs(residual[4:])) if residual.size == 6 else hard_error
        if hard_error > .00015 or soft_error > (.001 if residual.size == 6 else .00015):
            raise ValueError(f'{self.name} middle-lead IK residual mm: {residual*1000}')


class PipGuidedWuji2Plant(DualArmWuji2Plant):
    """Keep PIP ahead of DIP, then gate relocation on measured Y alignment.

    Four joint DOFs solve three pad-position coordinates and the PIP-DIP lead.
    The isolated hand and the legacy timed demo keep their original DIP solver.
    """
    initial_lead = .004
    target_load = .45
    # Keep the distal phalanx almost aligned with the near-vertical middle
    # phalanx, while retaining a small protective curl.
    distal_curl_deg = 12.
    extension_weight = .001
    _initial_wrist_offset = (.009, .031)
    busy_phases = DualArmWuji2Plant.busy_phases | {'PIP_ALIGN'}

    def __init__(self):
        super().__init__()
        # Make the supported retreat visibly distinct from the 4 mm regrasp
        # landing offset; the fixed fingertip targets still remain unchanged.
        self.config = replace(self.config, retreat_m=.010)
        self.model_metadata.update(
            middle_geometry='lead = DIP_y - PIP_y; world forward is -Y',
            initial_middle_lead_mm=self.initial_lead*1000,
            pip_alignment_tolerance_mm=.5,
            pip_alignment_dwell_s=.06,
            initial_wrist_offset_yz_m=list(self._initial_wrist_offset),
            main_finger_load_target_n=self.target_load,
            distal_curl_deg=self.distal_curl_deg,
            supported_retreat_mm=10.,
            supported_retreat_mm_note='wrist translation plus progressive PIP/DIP extension',
            extension_target='soft hint: PIP relaxes 10 deg; DIP opens toward 0 deg during retreat',
            policy='PIP-guided dual-arm reference; no PPO')

    def _initialize_pose(self, m, d, k):
        self.lead_target = self.initial_lead
        self.extension_u = 0.
        self.extension_active = False
        self.fingers = [MiddleLeadSolver(m, k, f, self) for f in (2, 3, 4)]
        super()._initialize_pose(m, d, k)

    def reset(self):
        super().reset()
        self.load_target[:] = self.target_load
        self.pip_gate_events = []
        self.pip_support_events = []
        self.pip_gate_stable = 0.

    def _start_support(self):
        if np.min(self.middle_leads()) < .002:
            self.reason = 'pip_not_leading_at_support_start'
            super()._phase('FAULT')
            return
        super()._start_support()
        self.extension_start = np.array([[self.data.qpos[f.qids[2]], self.data.qpos[f.qids[3]]]
                                         for f in self.fingers])
        self.extension_end = self.extension_start.copy()
        self.extension_end[:, 0] -= np.radians(10.)
        self.extension_end[:, 1] = 0.
        self.extension_active = True
        self.pip_support_events.append({'time_s': float(self.data.time),
            'round': self.completed+1, 'pip_lead_mm': (self.middle_leads()*1000).tolist()})

    def _command(self, dip):
        if self.phase == 'SUPPORT_RETREAT':
            u = min(self.phase_clock, 1.)
            segment = min(int(u*3), 2)
            v = np.clip((u*3-segment)/.75, 0, 1)
            progress = (segment+v**3*(10-15*v+6*v*v))/3
            self.lead_target = self.initial_lead*(1-progress)
            self.extension_u = progress
        elif self.phase == 'PIP_ALIGN':
            self.lead_target = 0.
            self.extension_u = 1.
            self.extension_active = False
        elif self.phase != 'RELEASE_MOVE':
            self.lead_target = self.initial_lead
            self.extension_u = 0.
        super()._command(dip)

    def _release_pose(self, u):
        result = super()._release_pose(u)
        self.lead_target = self.initial_lead*u**3*(10-15*u+6*u*u)
        return result

    def _preflight_release(self):
        saved = self.lead_target
        try:
            super()._preflight_release()
        finally:
            self.lead_target = saved

    def _phase(self, phase):
        if phase == 'RELEASE_MOVE':
            super()._phase('PIP_ALIGN')
            self.pip_gate_stable = 0.
        else:
            super()._phase(phase)

    def step(self):
        if self.phase != 'PIP_ALIGN':
            return super().step()
        self.elapsed += self.dt
        self.targets[:, 2] += np.clip((self.loads()-self.load_target)*.0001, -.00008, .00008)
        try:
            self._command(np.radians(self.distal_curl_deg))
            self._integrate()
            ready = (np.all(np.abs(self.middle_leads()) <= .0005)
                     and np.all(self.loads() > .1) and np.max(self.loads()) < 3)
            self.pip_gate_stable = self.pip_gate_stable+self.dt if ready else 0.
            if self.phase != 'FAULT' and self.pip_gate_stable >= .06:
                self.release_targets = self.targets.copy()
                self.release_palm = self.palm.copy()
                self._preflight_release()
                self.pip_gate_events.append({'time_s': float(self.data.time),
                    'round': self.completed+1, 'pip_lead_mm': (self.middle_leads()*1000).tolist()})
                super()._phase('RELEASE_MOVE')
            elif self.elapsed > 2:
                self.reason = 'pip_alignment_timeout'
                super()._phase('FAULT')
        except ValueError as exc:
            self.reason = str(exc)
            super()._phase('FAULT')
        return self.status()

    def status(self):
        result = super().status()
        result.update(pip_lead_mm=(self.middle_leads()*1000).tolist(),
                      pip_target_lead_mm=self.lead_target*1000,
                      pip_gate_events=list(getattr(self, 'pip_gate_events', [])),
                      pip_support_events=list(getattr(self, 'pip_support_events', [])))
        return result

    def middle_leads(self):
        return np.array([self.data.xanchor[f.dip, 1]-self.data.xanchor[f.pip, 1]
                         for f in self.fingers])
