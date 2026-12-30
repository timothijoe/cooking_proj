"""Two alternating placements on the free sponge. All lengths in SI."""

import argparse
import json
from pathlib import Path

import mujoco as mj
import numpy as np

from ..cutting.setup750 import axes
from .dynamics import determinants
from .endpoint import BODY, EndpointIK, audit, point
from .right_hand import FINGERS, PALM, START, Planner, scene

DT = 0.005
GROUPS = np.array([[True, False, False], [False, True, True]])
PROFILES = {
    # Fingertip stride, fingertip lift, wrist lift (endpoint varies by step).
    "coupled": (0.008, 0.0085, 0.0026),
    "endpoint": (0.008, 0.0085, 0.0012),
    "level": (0.008, 0.0085, 0.0),
    "long": (0.010, 0.012, 0.0),
}
LAND = np.array([[-0.029, 0.009, 0.036], [0.0, 0.013, 0.036], [0.029, 0.009, 0.036]])


# Fixed Guard/g72. Move only the index and middle landing targets in world XY.
GUARD_LAND_XY = np.array([[-0.041, -0.001], [0.008, 0.013]])


# Relative to the bench pose. Keep the wrist orientation fixed across both rounds.
COMPACT_SHIFT_MM = np.array([14., 12., -3.])
COMPACT_ROT_DEG = (0, 16, 2)  # axes() takes X, Y, Z and composes Z-X-Y.
COMPACT_APPROACH_M = 0.0015  # clearance for the tilted index pad before load search
COMPACT_XY = np.array([[-0.017, 0.002], [0.003, 0.013]])


# Upright: translate the wrist only. Keep the original palm axes and fixed g72 mount.
UPRIGHT_SHIFT_MM = np.array([-4., 16., 3.])
UPRIGHT_XY = np.array([[-0.016, -0.002], [0.004, 0.013]])


def ease(u):
    x = np.clip(u, 0.0, 1.0)
    return x**3 * (10 - 15 * x + 6 * x * x)


def estimate(m, d, tips, previous):
    """Quasi-static fingertip load proxy from servo tracking and modeled bias."""
    jac = np.empty((3, m.nv))
    # A control tick spans ten physics steps. Use the mean speed over
    # the interval to avoid sampling only the last part of each servo pulse.
    velocity = (d.qpos[:27] - previous) / DT
    error = d.ctrl - 0.5 * (d.qpos[:27] + previous)
    torque = d.qfrc_bias[:27] - (m.actuator_gainprm[:, 0] * error + m.actuator_biasprm[:, 2] * velocity)
    vertical = []
    for i, body in enumerate(tips):
        mj.mj_jacBody(m, d, jac, None, body)
        sl = slice(11 + 4 * i, 15 + 4 * i)
        vertical.append(np.linalg.lstsq(jac[:, sl].T, torque[sl], rcond=None)[0][2])
    return np.array(vertical)


class Alternating:
    def __init__(self, height_offset=0.0, *, profile="coupled", lift_mm=None, origin=START):
        self.stride, self.lift, self.rise = PROFILES[profile]
        self.lifts = np.full(3, self.lift) if lift_mm is None else np.asarray(lift_mm, dtype=float) * 0.001
        if self.lifts.shape != (3,) or not np.isfinite(self.lifts).all() or (self.lifts <= 0).any():
            raise ValueError("Expected three positive fingertip lifts in mm")
        self.guided = profile == "endpoint"
        self.retreat = None
        self.start_y = origin[1]
        self.wrist = origin.copy()
        self.wrist[2] += height_offset
        self.points = LAND.copy()
        self.points[:, 2] += height_offset
        self.step = 0
        self.phase = "press"
        self.age = self.stable = 0
        self.follow = 0.0

    landing_reserve = 0.00060
    tail = 0.0006  # slow retreat in m per 180 ticks, also applied during settling

    def guide(self, u):
        # Continue moving slowly through landing. Reserve part of the second
        # stroke for the load transfer when the middle finger touches down.
        pair = self.step % 2
        self.rise = 0.0032 if pair else 0.0012
        goal = self.stride * (self.step // 2) + (self.stride if pair else 0.00335)
        settling = self.landing_reserve if pair else 0.0
        # Allow 45 more ticks (0.25 swing) for re-establishing three contacts.
        span = goal - self.start_retreat - 1.25 * self.tail - settling
        self.retreat = (
            self.start_retreat
            + self.tail * u
            + span * ease((u - 0.12) / 0.74)
            + settling * ease((u - 0.79) / 0.21)
        )
        return ease((u - 0.05) / 0.90)

    def advance(self, loads, measured_y):
        if not np.isfinite(loads).all() or max(loads) > 1.0:
            raise RuntimeError("Invalid or excessive estimated load")
        self.age += 1
        if self.age > 340:
            raise RuntimeError(f"Timeout during {self.phase}")
        support = np.ones(3, dtype=bool)
        if self.phase == "move":
            moving = GROUPS[self.step % 2]
            support = ~moving
            if min(loads[support]) < 0.06:
                raise RuntimeError(f"Lost support on step {self.step + 1} {loads}")
            u = self.age / 180
            travel = self.guide(u) if self.guided else ease((u - 0.20) / 0.60)
            half = self.stride / 2
            self.wrist[1] = self.start_y - half * (self.step + travel)
            # Synchronize each swing with the observed wrist, keeping the others planted.
            progress = np.clip((self.start_y - measured_y) / half - self.step, 0.0, 1.0)
            self.points[moving, 1] = self.anchor[moving, 1] - self.stride * progress
            lift = ease(u / 0.42) - ease((u - 0.58) / 0.42)
            self.wrist[2] = self.anchor_z + self.rise * lift
            self.points[moving, 2] = self.anchor[moving, 2] + self.lifts[moving] * lift
            self.follow = lift
            if self.age == 180:
                if progress < 0.96:
                    raise RuntimeError("Wrist did not reach target")
                self.points[moving, 1] = self.anchor[moving, 1] - self.stride
                self.step += 1
                self.phase, self.age = "press", 0
        else:
            self.stable = self.stable + 1 if np.all((loads > 0.20) & (loads < 0.42)) else 0
            if self.guided and self.stable < 36:
                # Blend in during the last four ticks of initial stable support.
                if not self.step and self.stable < 32:
                    self.retreat = None
                elif not self.step or self.age < 90:
                    self.retreat = (self.retreat or 0.0) + self.tail / 180
            if self.stable >= 36:
                self.start_retreat = self.retreat
                if self.step == 4:
                    self.phase = "hold"
                    return
                self.anchor = self.points.copy()
                self.anchor_z = self.wrist[2]
                self.phase, self.age, self.stable = "move", 0, 0
                return
        self.points[support, 2] += np.clip((loads[support] - 0.31) * 0.00032, -0.00008, 0.00008)
        if min(self.points[:, 2]) < 0.019:
            raise RuntimeError("No support in search window")


def contact_loads(m, d, pads):
    f = np.zeros(3)
    wrench = np.zeros(6)
    # Exclude the table/foam pairs from the evaluation.
    for i in np.flatnonzero(d.contact.geom.max(axis=1) > 0):
        g = d.contact.geom[i]
        body = m.geom_bodyid[max(g)]
        if min(g) >= 0 or body not in pads:
            raise RuntimeError(f"Unexpected collision {g} {m.body(body).name}")
        mj.mj_contactForce(m, d, i, wrench)
        f[pads[body]] += wrench[0]
    return f


def run(
    out, height_offset=0.0, *, profile="coupled", guard=False, legacy_guard=False,
    lift_mm=None, scene_xml=None, compact=False, upright=False,
):
    if compact and upright:
        raise ValueError("Choose one wrist posture")
    if (compact or upright) and (profile != "endpoint" or not guard or legacy_guard):
        raise ValueError("Close index stances require --profile endpoint --guard")
    if not np.isfinite(height_offset) or abs(height_offset) > 0.003:
        raise ValueError("Initial height offset must be within ±3 mm")
    out.mkdir(parents=True, exist_ok=False)
    xml = scene() if scene_xml is None else scene_xml
    if guard and legacy_guard:
        raise ValueError("Choose a single shield model")
    collision_enabled = guard
    guard = guard or legacy_guard
    if guard:
        from .guard import IndexClearance, geometry, mounted

        xml = mounted(xml, legacy=legacy_guard)
    (out / "model.xml").write_text(xml)
    m = mj.MjModel.from_xml_string(xml)
    palm = axes(COMPACT_ROT_DEG) @ PALM if compact else PALM
    shift = UPRIGHT_SHIFT_MM if upright else COMPACT_SHIFT_MM
    origin = START + shift * 0.001 if compact or upright else START
    p, d = Planner(m, palm=palm), mj.MjData(m)
    a = Alternating(height_offset, profile=profile, lift_mm=lift_mm, origin=origin)
    if collision_enabled:
        a.points[:2, :2] = GUARD_LAND_XY
    if compact or upright:
        a.points[:2, :2] = UPRIGHT_XY if upright else COMPACT_XY
        a.points[:, 2] += COMPACT_APPROACH_M
        # Bias the redundant index IK solution, then solve all three fingertip targets.
        p.scratch.qpos[13:15] += np.deg2rad([-16, 16])
        if upright:
            # Preserve rearward motion as the middle pad takes load again.
            a.landing_reserve = 0.00072
            p.scratch.qpos[17:19] += np.deg2rad([5, -5])  # middle PIP and DIP seed only
        p.home[16] -= np.deg2rad(8 if upright else 14)  # keep the pinky above the foam
    initial_xy = a.points[:, :2].copy()
    guide = EndpointIK(p) if a.guided else None
    middle = d.body(BODY)
    vertices = geometry()[0] if collision_enabled else None
    marker = d.site("guard_A") if guard else None
    clearance = IndexClearance(m) if collision_enabled else None
    pads = {
        m.body(f"r_{f}_{part}").id: i
        for i, f in enumerate(FINGERS)
        for part in ("distal", "tip_sensor_frame")
    }
    d.qpos[:27] = p.solve(a.wrist, a.points)
    d.ctrl[:] = d.qpos[:27]
    mj.mj_forward(m, d)
    tet = m.flex_elem.reshape(-1, 4)
    x0 = d.flexvert_xpos.copy()
    v0 = determinants(x0, tet)
    loads = np.zeros(3)
    rows = []
    n = round(DT / m.opt.timestep)
    for _ in range(1800):
        wrist = d.body("r_mount")
        if a.phase != "hold":
            a.advance(loads, wrist.xpos[1])
        else:
            break
        # Convert planted world targets to the current measured palm frame.
        transformed = a.wrist + (a.points - wrist.xpos) @ wrist.xmat.reshape(3, 3) @ p.palm.T
        q = p.solve(a.wrist, transformed, a.follow)
        if guide is not None:
            q = guide.refine(transformed[1], a.retreat)
        d.ctrl[:] = q + d.qfrc_bias[:27] / m.actuator_gainprm[:, 0]
        if np.any((d.ctrl < m.actuator_ctrlrange[:, 0]) | (d.ctrl > m.actuator_ctrlrange[:, 1])):
            raise RuntimeError("Servo target outside limits")
        previous = d.qpos[:27].copy()
        forces = []
        a_y = []
        marker_xyz = []
        index_gap = []
        front_y = []
        tip_z = []
        for _ in range(n):
            mj.mj_step(m, d)
            # mj_step retains pre-integration world poses until the next forward pass.
            a_y.append(point(middle)[1])
            if guard:
                marker_xyz.append(marker.xpos.copy())
            if collision_enabled:
                index_gap.append(clearance.gap(d))
                front_y.append(middle.xpos[1] + np.max(vertices @ middle.xmat[3:6]))
                tip_z.append(d.xpos[p.tips, 2].copy())
            forces.append(contact_loads(m, d, pads))
        mj.mj_forward(m, d)
        loads += 0.25 * (estimate(m, d, p.tips, previous) - loads)
        x = d.flexvert_xpos
        rows.append(
            {
                "time": d.time,
                "step": a.step,
                "phase": a.phase,
                "qpos": d.qpos.copy(),
                "ctrl": d.ctrl.copy(),
                "wrist": wrist.xpos.copy(),
                "palm_rotation": wrist.xmat.reshape(3, 3).copy(),
                "tips": d.xpos[p.tips],
                "loads": loads.copy(),
                "forces": forces,
                "a_y": a_y,
                "a_end_y": point(middle)[1],
                "drift": (x - x0).mean(axis=0),
                "volume": (determinants(x, tet) / v0).min(),
            }
        )
        if guard:
            rows[-1].update(guard_xyz=marker_xyz, guard_end_xyz=marker.xpos.copy())
        if collision_enabled:
            rows[-1].update(
                index_gap=index_gap, tip_z=tip_z, front_y=front_y,
                front_end_y=middle.xpos[1] + np.max(vertices @ middle.xmat[3:6]),
            )
    if a.phase != "hold" or np.any(d.warning.number):
        raise RuntimeError("Incomplete motion or simulator warning")
    data = {key: np.array([r[key] for r in rows]) for key in rows[0]}
    np.savez_compressed(out / "trajectory.npz", **data)
    report = evaluate(data, profile)
    if guard:
        np.testing.assert_allclose(data["guard_xyz"][:, :, 1], data["a_y"], rtol=0, atol=1e-10)
        report.update(
            guard_mass_kg=float(m.body("guard").mass[0]),
            guard_finger_contact=collision_enabled,
            guard_geometry="Guard/g72",
            initial_target_xy_mm=(1000 * initial_xy).tolist(),
        )
    if compact or upright:
        actual = data["palm_rotation"]
        cos_angle = (np.einsum("tij,ij->t", actual, PALM) - 1) / 2
        report.update(
            compact=compact,
            upright=upright,
            palm_tilt_peak_deg=float(np.degrees(np.arcsin(np.abs(actual[:, 2, 0]).max()))),
            palm_deviation_peak_deg=float(np.degrees(np.arccos(np.clip(cos_angle.min(), -1, 1)))),
            approach_clearance_mm=COMPACT_APPROACH_M * 1000,
            wrist_shift_mm=shift.tolist(),
            wrist_rotation_xyz_deg=(0, 0, 0) if upright else COMPACT_ROT_DEG,
        )
    if collision_enabled:
        start = np.argmax(data["phase"] == "move") - 1
        delta = data["tips"][start:, 1] - data["tips"][start:, 0]
        abd = np.degrees(data["qpos"][start:, 12])
        report.update(
            initial_index_middle_x_mm=float(delta[0, 0] * 1000),
            initial_index_middle_3d_mm=float(np.linalg.norm(delta[0]) * 1000),
            index_abduction_abs_peak_deg=float(np.abs(abd).max()),
        )
        # Monitor the changing foremost vertex independently of the fixed marker.
        front = np.r_[data["front_y"][start + 1:].ravel(), data["front_end_y"][-1]]
        marker_y = np.r_[data["a_y"][start + 1:].ravel(), data["a_end_y"][-1]]
        report.update(
            front_reverse_mm=float(np.max(front - np.minimum.accumulate(front)) * 1000),
            front_to_A_max_mm=float(np.max(front - marker_y) * 1000),
        )
        gaps = data["index_gap"].ravel()
        report.update(
            guard_pieces=len(clearance.guard),
            index_min_gap_mm=float(gaps.min() * 1000),
            index_closest_s=float(gaps.argmin() * m.opt.timestep),
        )

    report["target_lift_mm"] = (a.lifts * 1000).tolist()
    report.update(initial_z_offset_mm=height_offset * 1000, mujoco=mj.__version__)
    (out / "report.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
    if not report["passed"]:
        raise RuntimeError(f"Offline evaluation failed, see {out}/report.json")


def evaluate(data, profile):
    """Independent contact and motion checks. Forces retain every physics substep."""
    steps = []
    stride = 1000 * PROFILES[profile][0]
    f, t = data["forces"], data["time"]
    tip = data["tips"] * 1000
    wrist = data["wrist"] * 1000
    drift = np.linalg.norm(data["drift"][:, :2], axis=1) * 1000
    starts = [np.flatnonzero((data["phase"] == "move") & (data["step"] == i))[0] - 1 for i in range(4)]
    for i, (first, last) in enumerate(zip(starts, starts[1:] + [len(t) - 1])):
        moving = GROUPS[i % 2]
        span = slice(first, last + 1)
        delta = tip[span] - tip[first]
        retreat = -delta[-1, moving, 1]
        lift = delta[:, moving, 2].max(axis=0)
        if "tip_z" in data:
            z = data["tip_z"][first + 1 : last + 1, :, moving].max(axis=(0, 1))
            lift = np.maximum(lift, z * 1000 - tip[first, moving, 2])
        slip = np.linalg.norm(delta[:, ~moving, :2], axis=2).max()
        air = f[first + 51 : first + 131, :, moving].max()
        support = f[span][:, :, ~moving].min()
        landed = f[last - 19 : last + 1].min()
        arm = wrist[first, 1] - wrist[last, 1]
        ok = (
            slip < 1
            and support > 0.08
            and air < 0.01
            and landed > 0.08
            and min(lift) > 5
            and max(abs(retreat - stride)) < 1
            and abs(arm - stride / 2) < 0.5
        )
        steps.append(
            {
                "start_s": round(t[first], 4),
                "end_s": round(t[last], 4),
                "moving": list(np.array(FINGERS)[moving]),
                "wrist_retreat_mm": arm,
                "wrist_lift_mm": wrist[span, 2].max() - wrist[first, 2],
                "tip_retreat_mm": retreat.tolist(),
                "tip_lift_mm": lift.tolist(),
                "support_xy_max_mm": slip,
                "support_min_N": support,
                "midair_max_N": air,
                "settled_min_N": landed,
                "passed": bool(ok),
            }
        )
    q = data["qpos"][starts[0] :, 11:23]
    finger_range = np.degrees(np.abs(q - q[0])).max()
    ok = (
        all(s["passed"] for s in steps)
        and data["phase"][-1] == "hold"
        and data["volume"].min() > 0
        and drift.max() < 2
        and f.max() < 1
    )
    endpoint = audit(data, starts) if "a_y" in data else None
    if "index_gap" in data:
        ok = ok and np.all(data["index_gap"] > 0)
    if profile == "endpoint":
        ok = ok and endpoint is not None and endpoint["negative_steps"] == 0
    return {
        "endpoint": endpoint,
        "profile": profile,
        "passed": bool(ok),
        "seconds": round(t[-1], 4),
        "wrist_total_mm": wrist[starts[0], 1] - wrist[-1, 1],
        "tip_total_mm": (tip[starts[0], :, 1] - tip[-1, :, 1]).tolist(),
        "max_finger_delta_deg": finger_range,
        "foam_xy_max_mm": drift.max(),
        "peak_normal_N": f.max(),
        "min_tet_ratio": data["volume"].min(),
        "steps": steps,
    }


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("out", type=Path)
    cli.add_argument("--offset-mm", type=float, default=0.0)
    cli.add_argument("--profile", choices=PROFILES, default="coupled")
    cli.add_argument(
        "--lift-mm",
        type=float,
        nargs=3,
        metavar=("INDEX", "MIDDLE", "RING"),
        help="Independent tip lifts. The original >5 mm acceptance rule stays active.",
    )
    posture = cli.add_mutually_exclusive_group()
    posture.add_argument("--upright", action="store_true", help="Level palm and close index for --guard --profile endpoint")
    posture.add_argument("--compact", action="store_true", help="Previous tilted palm for --guard --profile endpoint")
    modes = cli.add_mutually_exclusive_group()
    modes.add_argument(
        "--legacy-guard", action="store_true", help="Original shield, no shield-finger response"
    )
    modes.add_argument(
        "--guard",
        action="store_true",
        help="Fixed Guard/g72 with finger collisions and adjusted landing targets",
    )
    args = cli.parse_args()
    run(
        args.out,
        args.offset_mm * 0.001,
        profile=args.profile,
        guard=args.guard,
        legacy_guard=args.legacy_guard,
        compact=args.compact,
        upright=args.upright,
        lift_mm=args.lift_mm,
    )
