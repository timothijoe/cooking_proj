"""No-contact calibration from encoder feedback and known impedance commands.

The fitter never receives plant parameters, contact labels or constraint forces.
Independent nominal CAD dynamics provide a basis, not a ground-truth model.
"""

from copy import copy
from dataclasses import dataclass

import mujoco as mj
import numpy as np

from .proprio_regrasp import IDS


class NominalDynamics:
    def __init__(self, nominal):
        self.models = [copy(nominal), copy(nominal)]
        self.data = [mj.MjData(m) for m in self.models]
        self.q = nominal.jnt_qposadr[nominal.actuator_trnid[:, 0]]
        self.v = nominal.jnt_dofadr[nominal.actuator_trnid[:, 0]]
        # A fixed hypothesis creates a mass sensitivity basis; it is not the plant.
        bodies = [i for i in range(nominal.nbody) if nominal.body(i).name.startswith('l_')]
        self.models[1].body_mass[bodies] *= 2
        self.models[1].body_inertia[bodies] *= 2
        mj.mj_setConst(self.models[1], mj.MjData(self.models[1]))
        self.gain = nominal.actuator_gainprm[:, 0].copy()
        self.damping = -nominal.actuator_biasprm[:, 2].copy()
        self.force_limits = nominal.actuator_forcerange.copy()

    def inverse(self, q, velocity, acceleration):
        results = []
        for m, d in zip(self.models, self.data):
            d.qpos[self.q], d.qvel[self.v], d.qacc[self.v] = q, velocity, acceleration
            mj.mj_kinematics(m, d)
            mj.mj_comPos(m, d)
            mj.mj_comVel(m, d)
            result = np.empty(m.nv)
            mj.mj_rne(m, d, 1, result)
            results.append(result[self.v] + m.dof_armature[self.v] * acceleration)
        return results[0], results[1] - results[0]

    def commanded_torque(self, sent, previous_q, next_velocity):
        # Implicitfast integrates the linear velocity damping implicitly.
        # Only commanded torque is reconstructed; qfrc_actuator is not read.
        return np.clip(self.gain * (sent - previous_q) - self.damping * next_velocity,
                       self.force_limits[:, 0], self.force_limits[:, 1])


def fit_calibration(nominal_inverse, mass_basis, commanded_torque, velocity):
    """Fit one effective hand mass factor and per-joint Coulomb/viscous terms."""
    inv, basis, torque, v = map(np.asarray, (nominal_inverse, mass_basis, commanded_torque, velocity))
    if inv.shape != torque.shape or inv.shape != v.shape or inv.shape != basis.shape or inv.ndim != 2:
        raise ValueError('Expected matching sample-by-joint arrays')
    count, joints = inv.shape
    moving = (np.abs(v) > .025) & np.isfinite(inv + basis + torque + v)
    if np.min(moving.sum(0)) < 50:
        raise ValueError('Insufficient bidirectional empty-motion excitation')
    time, joint = np.nonzero(moving)
    x = np.zeros((len(time), 1 + 2 * joints))
    x[:, 0] = basis[time, joint]
    x[np.arange(len(time)), 1 + joint] = np.sign(v[time, joint])
    x[np.arange(len(time)), 1 + joints + joint] = v[time, joint]
    y = (torque - inv)[time, joint]
    scale = np.maximum(np.sqrt(np.mean(x * x, axis=0)), 1e-5)
    xn = x / scale
    train = time % 5 != 0
    gram = xn[train].T @ xn[train] / train.sum() + np.eye(x.shape[1]) * 1e-7
    rhs = xn[train].T @ y[train] / train.sum()
    low = np.r_[-.5, np.zeros(2 * joints)] * scale
    high = np.r_[.8, np.full(joints, .03), np.full(joints, .03)] * scale
    beta = np.clip(np.linalg.solve(gram, rhs), low, high)
    for _ in range(250):
        old = beta.copy()
        for j in range(len(beta)):
            beta[j] = np.clip(beta[j] + (rhs[j] - gram[j] @ beta) / gram[j, j], low[j], high[j])
        if np.max(np.abs(beta - old)) < 1e-11:
            break
    coef = beta / scale
    residual = xn[~train] @ beta - y[~train]
    return {'schema': 'empty-encoder-command-dynamics-v1', 'mass_delta': float(coef[0]),
            'friction_nm': coef[1:1 + joints].tolist(), 'viscous_nm_s_rad': coef[1 + joints:].tolist(),
            'held_out_torque_rmse_nm': float(np.sqrt(np.mean(residual ** 2))),
            'moving_samples_per_joint': moving.sum(0).tolist(), 'samples': count,
            'uses_contact_labels': False, 'uses_plant_parameters': False}


def collect_empty_calibration(r, duration=8.):
    """Bench adapter: a separate empty fixture with the same hidden plant errors.

    Task state and commands are restored; calibration cannot read its ErrorSpec.
    Disabling collisions establishes the known-empty experimental condition.
    """
    original_m, original_d = r.m, r.d
    m = copy(original_m)
    d = mj.MjData(m)
    d.qpos[:], d.qvel[:] = original_d.qpos, original_d.qvel
    d.mocap_pos[:], d.mocap_quat[:] = original_d.mocap_pos, original_d.mocap_quat
    geom = [g for g in range(m.ngeom) if m.body(m.geom_bodyid[g]).name.startswith('l_')]
    m.geom_contype[geom] = m.geom_conaffinity[geom] = 0
    model = NominalDynamics(r.dynamics_error.nominal)
    qid, vid = model.q, model.v
    hand = r.hand.u
    origin = original_d.qpos[qid].copy()
    amplitude = np.tile([.20, .10, .30, .22], 5)
    frequency = np.tile([.31, .43, .27, .37], 5)
    phase = np.arange(20) * .31
    inverse, basis, torque, velocities = [], [], [], []
    previous_bias = r.dynamics_error.bias.copy()
    r.m, r.d = m, d
    try:
        mj.mj_forward(m, d)
        r.dynamics_error.update_bias()
        for step in range(round(duration / m.opt.timestep)):
            t = step * m.opt.timestep
            target = origin.copy()
            envelope = min(t / .5, 1.)
            target[hand] += envelope * amplitude * (np.sin(2 * np.pi * frequency * t + phase) - np.sin(phase))
            target[hand] = np.clip(target[hand], r.hand.low + .02, r.hand.high - .02)
            sent = np.clip(target + r.dynamics_error.bias / model.gain, *m.actuator_ctrlrange.T)
            q, v = d.qpos[qid].copy(), d.qvel[vid].copy()
            d.ctrl[:] = sent
            r.dynamics_error.update_bias()
            mj.mj_step(m, d)
            nv = d.qvel[vid].copy()
            if d.warning.number.any() or not np.isfinite(nv).all():
                raise RuntimeError('Invalid empty calibration trajectory')
            if t >= .5:
                inv, unit = model.inverse(q, v, (nv - v) / m.opt.timestep)
                inverse.append(inv[hand]); basis.append(unit[hand])
                torque.append(model.commanded_torque(sent, q, nv)[hand]); velocities.append(nv[hand])
    finally:
        r.m, r.d = original_m, original_d
        r.dynamics_error.bias = previous_bias
    arrays = {'nominal_inverse_nm': np.array(inverse), 'mass_basis_nm': np.array(basis),
              'commanded_torque_nm': np.array(torque), 'velocity_rad_s': np.array(velocities)}
    calibrated = fit_calibration(*arrays.values())
    calibrated.update(duration_s=duration, hand_actuator_indices=hand.tolist())
    return calibrated, arrays


class CalibratedResidual:
    """Causal joint torque residual from encoders, sent commands and empty fit."""
    def __init__(self, nominal, hand, calibration):
        self.model = NominalDynamics(nominal)
        self.hand = np.asarray(hand)
        self.fit = calibration
        self.friction = np.asarray(calibration['friction_nm'])
        self.viscous = np.asarray(calibration['viscous_nm_s_rad'])
        self.samples = []
        self.uncompensated = []

    def observe_transition(self, q, velocity, next_velocity, sent, dt):
        inverse, mass = self.model.inverse(q, velocity, (next_velocity - velocity) / dt)
        torque = self.model.commanded_torque(sent, q, next_velocity)
        speed = next_velocity[self.hand]
        residual = (inverse + self.fit['mass_delta'] * mass - torque)[self.hand] + self.viscous * speed
        self.uncompensated.append(residual[IDS].copy())
        sliding = np.abs(speed) > .005
        # At rest, internal stiction can balance any torque inside its fitted band.
        residual = np.where(sliding, residual + self.friction * np.sign(speed),
                            np.sign(residual) * np.maximum(np.abs(residual) - self.friction, 0.))
        self.samples.append(residual[IDS])

    def features(self, raw):
        if not self.samples:
            raise RuntimeError('Missing encoder transitions for calibrated estimator')
        torque = np.mean(self.samples, axis=0)
        original_torque = np.mean(self.uncompensated, axis=0)
        self.samples.clear()
        self.uncompensated.clear()
        # Preserve the residual before stiction compensation, so weak contact
        # information is not irreversibly removed by a calibrated dead band.
        return np.concatenate((raw[:, :8], 100 * torque, 100 * self.friction[IDS],
                               100 * original_torque), axis=1)
