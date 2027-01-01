"""Offline wrist / C+ finger coordination under delayed arm commands. No devices."""

import argparse
import json
from pathlib import Path

import mujoco as mj
import numpy as np

from cooking.real.arm_stiffness import BACKUP_D, BACKUP_K
from cooking.real.poses.cplus import CPLUS_RAD
from cooking.real.wuji_cycle import ease
from cooking.sponge.dynamics import determinants
from cooking.sponge.omi_cycle import measure, NAMES
from .retreat5_sim import SCENE

DT = 0.01
DIGITS = NAMES[:3]
STRIDE = 5.0
LIFT = 6.0


def setup():
    m = mj.MjModel.from_xml_path(str(SCENE))
    d = mj.MjData(m)
    mj.mj_resetDataKeyframe(m, d, m.key("flat_hover_01").id)
    assert np.isclose(m.opt.timestep, DT / 20)
    # Match the arm_hand_sim linear approximation to the archived joint gains.
    m.actuator_gainprm[:7, 0] = np.degrees(BACKUP_K)
    m.actuator_biasprm[:7, 1] = -np.degrees(BACKUP_K)
    m.actuator_biasprm[:7, 2] = -np.degrees(BACKUP_D)
    d.qpos[7:27] = CPLUS_RAD
    mj.mj_forward(m, d)
    axis = d.body("Base_R").xmat.reshape(3, 3)[:, 2].copy()
    base = d.body("r_mount").xpos.copy()
    # C+ mild horizontal offset, plus 0.85 mm preload for the softer arm.
    offset = np.array([-18.981442, -14.779203, -64.65])
    jac = np.zeros((6, m.nv))
    mount = m.body("r_mount").id

    def ik(delta):
        for _ in range(5):
            mj.mj_jacBody(m, d, jac[:3], jac[3:], mount)
            d.qpos[:7] += np.linalg.lstsq(jac[:, :7], np.r_[delta / 5000, 0.0, 0.0, 0.0], rcond=None)[0]
            mj.mj_forward(m, d)
        return d.qpos[:7].copy()

    for _ in range(12):
        ik(offset / 12)
    q0 = d.qpos[:7].copy()
    travel = (ik(axis * STRIDE) - q0) / STRIDE
    d.qpos[:7] = q0
    mj.mj_forward(m, d)
    up = (ik(np.array([0.0, 0.0, 4.0])) - q0) / 4
    assert np.linalg.norm(d.xpos[mount] - base - (offset + [0, 0, 4]) * 0.001) < 0.0002
    d.ctrl[:] = d.qpos[: m.nu]
    pads = {
        m.body(f"r_{name}_{part}").id: i
        for i, name in enumerate(NAMES)
        for part in ("distal", "tip_sensor_frame")
    }
    return m, d, axis, q0, travel, up, pads


class PadPoints:
    """Track one fixed material point per finger, including through rotations."""

    def __init__(self, m, d, pads):
        self.ids, self.local = [], []
        for i in range(3):
            points = []
            for g, body in enumerate(m.geom_bodyid):
                if pads.get(body) != i or not m.geom_contype[g]:
                    continue
                mesh = m.geom_dataid[g]
                a = m.mesh_vertadr[mesh]
                verts = m.mesh_vert[a : a + m.mesh_vertnum[mesh]]
                xyz = verts @ d.geom_xmat[g].reshape(3, 3).T + d.geom_xpos[g]
                p = xyz[xyz[:, 2].argmin()]
                points.append((p[2], body, p))
            _, body, p = min(points, key=lambda x: x[0])
            self.ids.append(body)
            self.local.append((p - d.xpos[body]) @ d.xmat[body].reshape(3, 3))

    def xyz(self, d):
        return 1000 * (
            d.xpos[self.ids] + np.einsum("ijk,ik->ij", d.xmat[self.ids].reshape(3, 3, 3), self.local)
        )


def step(m, d, pads, unexpected):
    forces = []
    for _ in range(20):
        d.qfrc_applied[:54] = d.qfrc_bias[:54]
        mj.mj_step(m, d)
        forces.append(measure(m, d, pads, unexpected))
    mj.mj_forward(m, d)
    if np.any(d.warning.number) or not np.isfinite(d.qpos).all():
        raise RuntimeError("Invalid simulation")
    return np.mean(forces, axis=0)[:3]


def progress_scale(lag, pad_error):
    """Unitless motion fraction for the next tick. Inputs in millimetres."""
    return min(np.clip((0.88 - lag) / 0.38, 0.0, 1.0), np.clip((0.20 - pad_error) / 0.16, 0.0, 1.0))


def run(out, mode, delay=120, stall=400):
    """Delay and sample/hold on ARM target only, never freeze the physics state."""
    closed = mode == "coupled"
    if min(delay, stall) < 0 or delay % 10 or stall % 10:
        raise ValueError("Delay and stall must be nonnegative multiples of 10 ms")
    if any(out.with_suffix(ext).exists() for ext in (".npz", ".json")):
        raise FileExistsError("Select a new output prefix")
    m, d, axis, q0, travel, up, pads = setup()
    mount = m.body("r_mount").id
    tets = m.flex_elem.reshape(-1, 4)
    volumes = determinants(d.flexvert_xpos, tets)
    unexpected = set()
    for i in range(160):
        d.ctrl[:7] = q0 + 4 * up * (1 - ease(i / 60))
        load = step(m, d, pads, unexpected)
    pts = PadPoints(m, d, pads)
    origin = pts.xyz(d)
    wrist = d.xpos[mount].copy() * 1000
    foam = d.flexvert_xpos.mean(axis=0)
    print(mode, "preload", load, "xyz", origin, flush=True)
    jac = np.empty((3, m.nv))
    # Feed forward the joint path, update the compensation from measured
    # wrist translation AND rotation at each pad. Feedback uses only FK.
    queue = [0.0] * (delay // 10)
    log = []
    arm = applied = 0.0
    xyz = origin.copy()
    prev_goal = origin.copy()
    prev_arm = 0.0
    last_mount = d.xpos[mount].copy()
    last_rot = d.xmat[mount].reshape(3, 3).copy()
    latest = np.zeros((3, 3))
    blocked = False
    for half in range(2):
        moving = np.array([1, 0, 0], bool) if not half else np.array([0, 1, 1], bool)
        start = xyz.copy()
        age = 0.0
        ready = 0
        lower = None
        end = STRIDE / 2 * (half + 1)
        for k in range(820):
            # Commands have a nominal 0.5 s lift, 1.60 s traverse and 0.5 s landing.
            holding = 104 <= k < 104 + stall // 10
            actual = (d.xpos[mount] * 1000 - wrist) @ axis
            error = np.linalg.norm(xyz - start, axis=1)
            speed = 1.0
            if closed and 50 <= k and age < 160:
                # Slow arm progress if either arm lag or support pad error grows.
                speed = progress_scale(arm - actual, error[~moving].max())
            if k >= 50:
                age = min(160.0, age + speed)
            arm = (half + ease(age / 160)) * STRIDE / 2
            # Bounded wrist feedback. The delayed servo input can still stall.
            correction = np.clip(0.90 * (arm - actual), -0.65, 0.65) if closed else 0.0
            queue.append(arm + correction)
            delivered = queue.pop(0)
            if not holding:
                applied += np.clip(delivered - applied, -0.04, 0.04)
            d.ctrl[:7] = q0 + travel * applied
            if age >= 160 and lower is None:
                ready = ready + 1 if abs(end - actual) < 0.25 and error[~moving].max() < 0.25 else 0
                if not closed or ready >= 10:
                    lower = k
            if lower is None:
                t = np.clip((actual if closed else arm) * 2 / STRIDE - half, 0.0, 1.0)
                h = ease((k + 1) / 50)
            else:
                t = 1.0
                h = 1 - ease((k - lower + 1) / 50)
            goal = origin.copy()
            if half:
                goal[0] += STRIDE * axis
            goal[moving] += STRIDE * t * axis + [0.0, 0.0, LIFT * h]
            rot = d.xmat[mount].reshape(3, 3)
            center = d.xpos[mount]
            # Displacement induced at each pad by the latest measured rigid wrist motion.
            rigid = 1000 * (center - last_mount) + (xyz - 1000 * center) @ (np.eye(3) - last_rot @ rot.T).T
            last_mount, last_rot = center.copy(), rot.copy()
            nominal_step = (arm - prev_arm) * axis
            latest = 0.6 * latest + 0.4 * rigid
            # Same differential IK for both. A uses the scheduled wrist motion.
            # B blends in measured twist and closes the loop on pad positions.
            feed = goal - prev_goal - nominal_step
            if closed:
                feed += 0.8 * (nominal_step - latest)
            prev_goal, prev_arm = goal, arm
            for i, body in enumerate(pts.ids):
                sl = slice(11 + 4 * i, 15 + 4 * i)
                mj.mj_jac(m, d, jac, None, xyz[i] * 0.001, body)
                J = jac[:, sl] * 1000
                du = feed[i] + (0.30 * (goal[i] - xyz[i]) if closed else 0.0)
                dq = J.T @ np.linalg.solve(J @ J.T + np.eye(3), du)
                d.ctrl[sl] += np.clip(dq, -0.0048, 0.0048)
            load = step(m, d, pads, unexpected)
            xyz = pts.xyz(d)
            phase = 0 if k < 50 else (1 if lower is None else (2 if k - lower < 50 else 3))
            log.append(
                dict(
                    qpos=d.qpos.copy(),
                    load=load,
                    tip=xyz,
                    anchor=start,
                    goal=goal,
                    arm=arm,
                    delivered=applied,
                    measured=(d.xpos[mount] * 1000 - wrist) @ axis,
                    speed=speed,
                    half=half,
                    phase=phase,
                    stall=holding,
                    foam=1000 * (d.flexvert_xpos.mean(axis=0) - foam),
                    min_volume=(determinants(d.flexvert_xpos, tets) / volumes).min(),
                    command=d.ctrl[:27].copy(),
                )
            )
            if k % 100 == 0:
                print(
                    mode,
                    half,
                    k,
                    np.round([arm, actual, speed, error[~moving].max()], 3),
                    load.round(3),
                    flush=True,
                )
            if closed and lower is None and k > 300 and actual < half * STRIDE / 2 + 0.1:
                blocked = True
                break
            if lower is not None and k - lower >= 84:
                if closed and (np.min(load) < 0.04 or np.max(np.linalg.norm(xyz - goal, axis=1)) > 0.2):
                    continue
                break
        else:
            blocked = True
            break
        if blocked:
            break
    a = {key: np.asarray([r[key] for r in log]) for key in log[0]}
    a.update(axis=axis, origin=origin, wrist=wrist, dt=DT, delay=delay, stall_ms=stall)
    support = a["half"][:, None] == np.array([1, 0, 0])
    e = a["tip"] - a["anchor"]
    a["err"] = np.linalg.norm(e, axis=2)
    a["support"] = support
    report = dict(
        mode=mode,
        delay_ms=delay,
        stall_ms=stall,
        blocked=blocked,
        duration=len(log) * DT,
        max_mm=a["err"][support].max(),
        max_xy_mm=np.linalg.norm(e[:, :, :2], axis=2)[support].max(),
        per_finger_mm=[
            float(v.max()) if len(v) else None for v in [a["err"][support[:, i], i] for i in range(3)]
        ],
        p95_mm=np.percentile(a["err"][support], 95),
        min_N=a["load"][support].min(),
        zero_support_frames=int(np.sum(np.any((a["load"] <= 0) & support, axis=1))),
        foam_xy_mm=np.linalg.norm(a["foam"][:, :2], axis=1).max(),
        min_volume=a["min_volume"].min(),
        unexpected=sorted(unexpected),
        wrist_mm=a["measured"][-1],
        travel_mm=((xyz - origin) @ axis).tolist(),
        lift_mm=(a["tip"][:, :, 2] - origin[:, 2]).max(axis=0).tolist(),
        peak_hand_deg=np.rad2deg(abs(a["command"][:, 7:] - CPLUS_RAD).max()),
        slowed_ticks=int((a["speed"] < 1).sum()),
    )
    print(report, flush=True)
    np.savez_compressed(out.with_suffix(".npz"), **a)
    out.with_suffix(".json").write_text(json.dumps(report, indent=2) + "\n")


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("out", type=Path)
    cli.add_argument("mode", choices=("clock", "coupled"))
    cli.add_argument("--delay", type=int, default=120)
    cli.add_argument("--stall", type=int, default=400)
    args = cli.parse_args()
    args.out.parent.mkdir(exist_ok=True, parents=True)
    run(**vars(args))
