"""Fixed-scene Hand 2 residual PPO; privileged data are evaluation-only."""
import hashlib
from importlib.metadata import version
import json
from pathlib import Path

import gymnasium as gym
from gymnasium import spaces
import numpy as np

from twin_sim.regrasp_microskill import MicroSkillConfig
from twin_sim.wuji2_regrasp import PARKED_JOINTS_DEG, Wuji2RegraspSkill
from twin_sim.wuji2 import ASSET_COMMIT
from twin_sim.wuji2_minimal_control import JointReplayController, PHASES


def actuator_joint_names(skill):
    return [skill.model.joint(int(j)).name for j in skill.model.actuator_trnid[:, 0]]


def generate_reference(path):
    """Offline teacher only. Its contact feedback is not used during replay."""
    s = Wuji2RegraspSkill(MicroSkillConfig(support_repeats=3))
    initial_target = s.data.ctrl.copy()
    initial_joint_position = s.data.qpos[s.qids].copy()
    targets, phases = [], []
    support_index = None
    s.request('offline-teacher')
    for _ in range(1200):
        phase_before = s.phase
        s.step()
        targets.append(s.data.ctrl.copy())
        phases.append(PHASES.index(phase_before))
        if support_index is None and s.phase == 'SUPPORT_RETREAT':
            support_index = len(targets)-1
        if s.phase == 'FAULT':
            raise RuntimeError(s.status())
        if s.completed == 1:
            break
    if s.completed != 1:
        raise RuntimeError('offline reference did not complete one regrasp')
    # Offline teacher settles the landing before freezing the hold command.
    # The original reference accepts an early landing then drifts while holding.
    # Object/contact truth below is baked into commands, never read on replay.
    for _ in range(100):
        desired_y = s.support_tips[:, 1]+.008+(s.data.qpos[s.pq+1]-s.start_potato[1])
        s.targets[:, 1] += np.clip(desired_y-s.targets[:, 1], -.00004, .00004)
        s.targets[:, 2] += np.clip((s.loads()-.65)*.0001, -.00008, .00008)
        s._command(np.radians(30))
        s._integrate()
        if s.phase == 'FAULT':
            raise RuntimeError(s.status())
        targets.append(s.data.ctrl.copy())
        phases.append(PHASES.index('SETTLE'))
    for _ in range(100):
        s.step()
        targets.append(s.data.ctrl.copy())
        phases.append(PHASES.index('HOLD'))
    main = [int(np.flatnonzero(s.qids == q)[0]) for f in s.fingers for q in f.qids]
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(path, targets=targets, phases=phases, main_indices=main,
                        limits=s.model.actuator_ctrlrange, initial_target=initial_target,
                        initial_joint_position=initial_joint_position,
                        joint_names=actuator_joint_names(s), support_index=support_index)
    return s.status()


class MinimalWuji2Env(gym.Env):
    def __init__(self, reference, randomize=False):
        self.reference_path = Path(reference)
        with np.load(reference, allow_pickle=False) as data:
            self.reference = {k: data[k].copy() for k in data.files}
        r = self.reference
        self.controller = JointReplayController(r['targets'], r['phases'], r['main_indices'], r['limits'])
        # Historical bundles froze the auxiliary fingers at zero. Preserve that
        # initial state when loading them; new references use the parked pose.
        auxiliary = [list(r['joint_names']).index(n) for n in PARKED_JOINTS_DEG]
        legacy_zero_pose = np.allclose(r['initial_target'][auxiliary], 0, rtol=0, atol=1e-12)
        self.skill = Wuji2RegraspSkill(MicroSkillConfig(support_repeats=3),
                                      park_auxiliary=not legacy_zero_pose)
        if list(r['joint_names']) != actuator_joint_names(self.skill):
            raise ValueError('reference joint order does not match model')
        self.randomize = randomize
        self.action_space = spaces.Box(-1, 1, (3,), np.float32)
        self.observation_space = spaces.Box(-np.inf, np.inf,
                                           (self.controller.observation_size,), np.float32)
        self.max_steps = len(r['targets']) + len(PHASES)*self.controller.max_wait_steps

    def reset(self, *, seed=None, options=None):
        import mujoco
        super().reset(seed=seed)
        s, c = self.skill, self.controller
        s.reset()
        if not np.allclose(s.data.qpos[s.qids], self.reference['initial_joint_position'],
                           rtol=0, atol=1e-8):
            raise ValueError('simulation initial pose differs from bundled reference')
        if self.randomize:
            s.data.qpos[s.qids[c.main]] += self.np_random.uniform(-.002, .002, 12)
            mujoco.mj_forward(s.model, s.data)
        c.reset(self.reference['initial_target'])
        self.delay = int(self.np_random.integers(0, 2)) if self.randomize else 0
        self.delayed_command = s.data.ctrl.copy()
        self.steps = 0
        self.finished = False
        self.support_tips = self.support_object = None
        self.last_action = np.zeros(3)
        self.action_sum = np.zeros(3)
        self.peak_residual = 0.
        return c.observation(s.data.qpos[s.qids]), {}

    def step(self, action):
        if self.finished:
            raise RuntimeError('reset required after episode')
        s, c = self.skill, self.controller
        index = c.index
        # Evaluation capture only: not supplied to the joint controller.
        if self.support_tips is None and index >= int(self.reference['support_index']):
            self.support_tips = np.array([s.data.geom_xpos[f.tip].copy() for f in s.fingers])
            self.support_object = s.data.qpos[s.pq:s.pq+3].copy()
        command = c.advance(s.data.qpos[s.qids], action)
        s.data.ctrl[:] = self.delayed_command if self.delay else command
        self.delayed_command = command.copy()
        # Existing simulator checks are privileged external safety/evaluation,
        # NOT reference stage logic. No call to skill.step/request online.
        s._integrate()
        self.steps += 1
        actual_action = np.clip(np.asarray(action), -1, 1)
        self.action_sum += np.abs(actual_action)
        self.peak_residual = max(self.peak_residual,
                                float(np.max(np.abs(c.filtered))*c.residual_limit))
        failure = bool(c.fault) or s.phase == 'FAULT'
        terminated = c.done or failure
        truncated = self.steps >= self.max_steps and not terminated
        self.finished = terminated or truncated
        info = self.metrics()
        reward = -.02*float((actual_action**2).sum())
        reward -= .05*float(((actual_action-self.last_action)**2).sum())
        reward -= .1*(info['object_drift_mm']/5)**2
        if self.finished:
            reward += 20. if info['success'] else -20.
            reward -= min(20., info['landing_error_mm'])
        self.last_action = actual_action.copy()
        return c.observation(s.data.qpos[s.qids]), float(reward), terminated, truncated, info

    def metrics(self):
        s, c = self.skill, self.controller
        error = 1000.
        if self.support_tips is not None:
            tips = np.array([s.data.geom_xpos[f.tip] for f in s.fingers])
            delta = tips[:, 1]-self.support_tips[:, 1]-(s.data.qpos[s.pq+1]-self.support_object[1])
            error = float(np.max(np.abs(delta-.008))*1000)
        failure = c.fault or (s.reason if s.phase == 'FAULT' else '')
        success = bool(c.done and not failure and s.max_drift < .005 and error < 3
                       and np.linalg.norm(s.data.qvel[s.pv:s.pv+3]) < .02)
        return {'success': success, 'reference_complete': c.done, 'fault': failure,
                'phase': PHASES[c.phases[min(c.index, len(c.targets)-1)]],
                'steps': self.steps, 'object_drift_mm': s.max_drift*1000,
                'landing_error_mm': error, 'peak_residual_rad': self.peak_residual,
                'mean_abs_action': (self.action_sum/max(1, self.steps)).tolist(),
                'self_contact_n': s.peak_self_contact_n,
                'helper_contact_n': s.peak_helper_contact_n,
                'penetration_mm': s.peak_object_penetration_m*1000,
                'actuator_utilization': s.peak_actuator_utilization}


def write_manifest(directory, env, training_steps):
    directory = Path(directory)
    c = env.controller
    manifest = {'format': 'wuji2-minimal-ppo-v1', 'observation_size': c.observation_size,
                'action_size': 3, 'dt': c.dt, 'joint_names': actuator_joint_names(env.skill),
                'observation': '12 q/pi, 12 clipped command error/0.1, 7 phase one-hot, 3 previous actions',
                'normalization': 'fixed scales only; no running normalization',
                'residual_limit_rad': c.residual_limit, 'mapping': c.mapping.tolist(),
                'filter_alpha': c.filter_alpha, 'slew_limit_rad_per_tick': c.slew_limit,
                'tracking_limit_rad': c.tracking_limit, 'max_wait_steps': c.max_wait_steps,
                'training_steps': training_steps,
                'dependencies': {name: version(name) for name in
                                 ('mujoco', 'numpy', 'gymnasium', 'torch', 'stable-baselines3')},
                'asset_commit': ASSET_COMMIT,
                'reference_sha256': hashlib.sha256((directory/'reference.npz').read_bytes()).hexdigest(),
                'policy_sha256': hashlib.sha256((directory/'policy.zip').read_bytes()).hexdigest(),
                'model': {**env.skill.model_metadata,
                          'policy': '3D PPO residual on frozen joint trajectory',
                          'contact_feedback': 'offline teacher only; absent from online controller'},
                'scope': 'simulation only; fixed scene; hardware calibration and safety backend not implemented'}
    (directory/'manifest.json').write_text(json.dumps(manifest, indent=2)+'\n')


def load_bundle(directory):
    from stable_baselines3 import PPO
    directory = Path(directory)
    manifest = json.loads((directory/'manifest.json').read_text())
    c = JointReplayController
    expected = {'format': 'wuji2-minimal-ppo-v1', 'observation_size': c.observation_size,
                'asset_commit': ASSET_COMMIT,
                'action_size': 3, 'dt': c.dt, 'residual_limit_rad': c.residual_limit,
                'filter_alpha': c.filter_alpha, 'slew_limit_rad_per_tick': c.slew_limit,
                'tracking_limit_rad': c.tracking_limit, 'max_wait_steps': c.max_wait_steps,
                'mapping': np.tile([.5, 0., 1., .5], 3).tolist()}
    if any(manifest.get(k) != v for k, v in expected.items()):
        raise ValueError('incompatible policy manifest')
    if hashlib.sha256((directory/'reference.npz').read_bytes()).hexdigest() != manifest['reference_sha256']:
        raise ValueError('reference checksum mismatch')
    if hashlib.sha256((directory/'policy.zip').read_bytes()).hexdigest() != manifest['policy_sha256']:
        raise ValueError('policy checksum mismatch')
    env = MinimalWuji2Env(directory/'reference.npz')
    if manifest['joint_names'] != actuator_joint_names(env.skill):
        raise ValueError('incompatible policy joint order')
    policy = PPO.load(directory/'policy.zip', device='cpu')
    if policy.observation_space.shape != env.observation_space.shape or policy.action_space.shape != (3,):
        raise ValueError('incompatible policy dimensions')
    return policy, env
