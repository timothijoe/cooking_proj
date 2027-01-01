"""Offline C+ alternating support and guard-guided potato slicing. SI in MuJoCo, mm in the planner."""

import argparse
import json
from pathlib import Path
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from cooking.cutting.geometry import MCut, Mesh, closed, cutter_quad, mass_properties
from cooking.real.cplus_gait import _stroke
from cooking.sponge import guard
from tools.real.orange_roll import R, b, vec

POTATO = Path("local/research/experiments/potato_mesh_165235_v2/potato_video_v2.glb")
STEP = 0.005
N = 10
HIGH = 114.0
WIDTH = 2.85
START = 10.0
PITCH = 5.0
COUNT = 5
YAW = Rotation.from_euler("z", 8, degrees=True).as_matrix()


def stock():
    import trimesh

    food = trimesh.load_mesh(POTATO, process=False)
    if not food.is_volume or len(food.vertices) != 60741:
        raise ValueError("Expected the closed Mesh V2 potato")
    return Mesh(food.vertices @ YAW.T, np.asarray(food.faces), np.zeros(len(food.faces), int))


def tool():
    """Fixed grip from the archived left-knife run, centred on the blade edge."""
    with np.load(guard.ARCHIVE) as a:
        t = 300
        for j, name in enumerate(a["names"]):
            if name.startswith("Cleaver/"):
                pose = a["poses"][t, j]
                v = a[name + "_v"] @ pose[:, :3].T + pose[:, 3] - a["edge"][t]
                yield v, a[name + "_f"].reshape(-1, 3)


def mesh(asset, name, v, f=None):
    node = ET.SubElement(asset, "mesh", name=name, vertex=vec(v), maxhullvert="900")
    if f is not None:
        node.set("face", vec(f))


def points(d, body, v):
    obj = d.body(body)
    return v @ obj.xmat.reshape(3, 3).T + obj.xpos


def mount(d, wrist=False):
    # Keep the G72 ring. Reorient and shorten the plate to clear the V5-B flexed fingers.
    v, f = guard.geometry()
    p = v[: guard.PLATE] * 1000
    p[:, 0] *= 0.91
    p[:, 1] = 0.56 * (p[:, 1] - 0.105 * p[:, 2] + 12.1)
    p[:, 2] = (p[:, 2] + 12.8) * 0.74
    tip = d.geom("middle_tip_sensor_frame").xpos * 1000
    p += [tip[0], tip[1] - 17.0, 82.0]
    if wrist:
        # Keep only the shield surface. The slide is an ideal wrist fixture.
        p -= [0, 4, 2]
        return p * 0.001 - d.body("stage").xpos, f[f.max(1) < guard.PLATE]
    mid = d.body(guard.BODY)
    v[: guard.PLATE] = (p * 0.001 - mid.xpos) @ mid.xmat.reshape(3, 3)
    return v, f


def build(food, *, wrist=False, fast=False, dynamics=None):
    xml = b.hand_xml()
    world = xml.find("worldbody")
    asset = xml.find("asset")
    hand = world.find("body")
    for node in hand.iter("body"):
        node.set("gravcomp", "1")
        for g in node.findall("geom"):
            g.set("name", node.get("name").replace("r_", "", 1).replace("_finger", ""))
    hand.set("quat", vec(np.roll(Rotation.from_matrix(R).as_quat(), 1)))
    world.remove(hand)
    stage = ET.SubElement(world, "body", name="stage", gravcomp="1")
    ET.SubElement(stage, "inertial", mass="100", pos="0 0 0", diaginertia="1 1 1")
    for axis in ["0 1 0", "0 0 1"]:
        ET.SubElement(stage, "joint", type="slide", axis=axis)
    stage.append(hand)
    mesh(asset, "potato", food.vertices, food.triangles)
    ET.SubElement(
        world,
        "geom",
        name="stock",
        type="mesh",
        mesh="potato",
        friction=".65 .001 .0001",
        priority="1",
        condim="4",
        solref=".009 1" if wrist or fast else ".005 1",
    )
    ET.SubElement(world, "geom", name="board", type="plane", size=".35 .28 .01")

    def compile_model():
        m = mj.MjModel.from_xml_string(ET.tostring(xml, encoding="unicode"))
        m.opt.timestep = STEP / N
        m.opt.integrator = mj.mjtIntegrator.mjINT_IMPLICITFAST
        m.opt.cone = mj.mjtCone.mjCONE_ELLIPTIC
        m.opt.impratio = 5
        if not np.array_equal(m.actuator_trnid[:, 0], np.arange(2, 22)):
            raise ValueError("Hand actuator order")
        return m

    m = compile_model()
    d = mj.MjData(m)
    d.qpos[2:] = b.Q
    mj.mj_forward(m, d)
    surface = np.vstack(
        [geom_vertices(m, d, i) for i in range(m.ngeom) if m.geom(i).name.startswith("middle_")]
    )
    low = surface[surface[:, 2].argmin()]
    origin = np.array([-0.0025, -0.030, food.vertices[:, 2].max()]) - low
    stage.set("pos", vec(origin))
    m.body("stage").pos[:] = origin
    d.qpos[:2] = [START * 0.001, -0.0068]
    d.qpos[2:] = b.Q + b.preset_delta()
    mj.mj_forward(m, d)
    v, f = mount(d, wrist)
    shield = ET.SubElement(
        stage if wrist else hand.find(f".//body[@name='{guard.BODY}']"),
        "body",
        name="shield",
        gravcomp="1",
    )
    if wrist:
        ET.SubElement(
            shield, "joint", name="spring", type="slide", axis="0 1 0", stiffness="3000", damping="8"
        )
    mesh(asset, "g72", v, f)
    ET.SubElement(
        shield,
        "geom",
        type="mesh",
        mesh="g72",
        name="guard",
        mass=".011",
        contype="0",
        conaffinity="0",
        rgba=".1 .63 .72 1",
    )
    # Split the curved sheet into strips; the mounting loop is visual only.
    plate = f[f.max(1) < guard.PLATE]
    groups = np.floor(v[plate].mean(1)[:, 0] / 0.007)
    for j, g in enumerate(np.unique(groups)):
        name = f"panel{j}"
        mesh(asset, name, v[np.unique(plate[groups == g])])
        ET.SubElement(
            shield,
            "geom",
            type="mesh",
            name=name,
            mesh=name,
            mass="0",
            rgba="0 0 0 0",
            friction=".08 .001 .0001",
            solref=".005 1",
            priority="2",
            contype="2",
            conaffinity="1",
        )
    blade = ET.SubElement(world, "body", name="knife", mocap="true", pos="0 -.06 .114")
    steel = np.vstack([p for p, _ in list(tool())[:2]])
    mesh(asset, "steel", steel)
    ET.SubElement(
        blade,
        "geom",
        name="blade",
        type="mesh",
        mesh="steel",
        contype="4",
        conaffinity="3",
    )
    if dynamics is not None:
        dynamics.prepare(xml)
    return compile_model(), v[: guard.PLATE]


def geom_vertices(m, d, i):
    idx = m.geom_dataid[i]
    a = m.mesh_vertadr[idx]
    return m.mesh_vert[a : a + m.mesh_vertnum[idx]] @ d.geom_xmat[i].reshape(3, 3).T + d.geom_xpos[i]


SUPPORT = {"outer": [1], "index": [1, 2], "middle": [0, 2], "ring": [0, 1], "pair": [0]}


def stagger(step, pitch):
    """Offsets from the wrist. One digit goes from one pitch behind to one ahead."""
    return pitch * ((np.arange(3) - step) % 3 - 1)


def quick_strokes(regulated=False):
    """Each 220 ms transfer has 45 ms lift, 65 ms traverse, 10 ms dwell,
    55 ms landing and 45 ms settling. With force control use 60/65/10/90/55 ms.
    """
    phases = [
        *np.linspace(0, 20, 10)[1:],
        *[20 + 60 * _stroke(k / 13) for k in range(1, 14)],
        80,
        80,
        *np.linspace(80, 100, 12)[1:],
        *([100] * 9),
    ]
    if regulated:
        phases = [
            *np.linspace(0, 20, 13)[1:],
            *[20 + 60 * _stroke(k / 13) for k in range(1, 14)],
            80,
            80,
            *np.linspace(80, 100, 19)[1:],
            *([100] * 11),
        ]
    for half in (1, 2):
        for k, phase in enumerate(phases, 1):
            u = k / len(phases)
            yield half, phase, PITCH / 2 * (half - 1 + u * u * (3 - 2 * u)), None


UP_TICKS = 72
MIN_LIFT_MM = 70.0
FAST_GROUPS = {"outer": ("outer", "middle"), "index": ("index", "pair")}


def lift_schedule(plan, overlap_ms):
    """Merge the tail of each inter-cut lift with the next first transfer."""
    if overlap_ms < 0 or overlap_ms > 145 or overlap_ms % 5:
        raise ValueError("Overlap must be 0..145 ms in 5 ms increments")
    count = overlap_ms // 5
    keep = UP_TICKS - count
    carry = 0
    for row in plan:
        r, phase, u, *_ = row
        if phase == "up" and r < COUNT - 1 and round(u * UP_TICKS) > keep:
            carry += 1
            continue
        if carry:
            if phase not in ("outer", "index") or r == 0:
                raise ValueError("Lift must overlap only the next first transfer")
            carry -= 1
            yield row, (UP_TICKS - carry) / UP_TICKS
        else:
            yield row, 0.0
    if carry:
        raise ValueError("Incomplete lift")


def targets(m, single=None, fast=False, first_group="outer", regulated=False):
    """Recompute the V3 landing heights on the corrected convex hull."""
    d = mj.MjData(m)
    tips = [m.geom(name + "_tip_sensor_frame").id for name in b.DIGITS]
    distal = [m.geom(name + "_distal").id for name in b.DIGITS]

    def place(y, z, q):
        d.qpos[:2] = np.array([y, z]) * 0.001
        d.qpos[2:22] = q
        mj.mj_fwdPosition(m, d)
        return d.geom_xpos[tips] * 1000

    def ik(y, z, goal):
        q = base.copy()
        jac = np.zeros((3, m.nv))
        for _ in range(12):
            diff = goal - place(y, z, q)
            if abs(diff).max() < 0.001:
                if ((q < m.jnt_range[2:22, 0]) | (q > m.jnt_range[2:22, 1])).any():
                    raise ValueError("Finger limit")
                return q
            for i, tip in enumerate(tips):
                mj.mj_jac(m, d, jac, None, d.geom_xpos[tip], m.geom_bodyid[tip])
                j = 6 + i * 4
                J = jac[:, j : j + 4] * 1000
                q[j - 2 : j + 2] += J.T @ np.linalg.solve(J @ J.T + 0.1 * np.eye(3), diff[i])
        raise ValueError("Fingertip IK failed")

    base = b.Q + b.preset_delta()
    origin = place(0, -6.8, base)
    origin[2, 0] += 6.5 if fast else 7.0
    anchors = []
    initial = -1 if single or fast else 0
    for r in range(initial, COUNT):
        y = START + ((r + 1) * single if single else r * PITCH)
        p = origin + [0, y, 0]
        if single:
            p[:, 1] += stagger(r, single)
        q = ik(y, -6.8, p)
        offsets = []
        for pair in zip(tips, distal):
            lo, hi = -20.0, 15.0
            for _ in range(17):
                h = (lo + hi) / 2
                place(y, h - 6.8, q)
                touch = any(
                    m.geom("stock").id in c.geom and any(k in c.geom for k in pair) for c in d.contact
                )
                if not touch:
                    hi = h
                else:
                    lo = h
            if abs(hi - 15) < 0.01 or abs(lo + 20) < 0.01:
                raise ValueError("Missing surface")
            offsets.append(hi)
        bias = offsets - np.array([1.25, 1.35, 1.3])
        p[:, 2] += bias
        anchors.append((y, -6.8 + bias.mean(), p))
    strokes = list(quick_strokes(regulated)) if fast else b.trajectory()
    for r, (y, z, p) in enumerate(anchors, initial):
        q = ik(y, z, p)
        if r == initial:
            for h in np.linspace(z + 5, z, 200):
                yield 0, "approach", 0, y, h, q
            if single or fast:
                for _ in range(40):
                    yield 0, "ready", 0, y, z, q
                continue
        elif single:
            prev_y, prev_z, prev = anchors[r]
            swing = (r - 1) % 3
            for half, phase, _, _ in strokes:
                if half != 1:
                    continue
                u = np.clip((phase - 20) / 60, 0, 1)
                goal = prev + u * (p - prev)
                goal[swing, 2] += 3.65 * (_stroke(phase / 20) - _stroke((phase - 80) / 20))
                h = prev_z + (z - prev_z) * u
                x = prev_y + single * u
                yield r, b.DIGITS[swing], phase, x, h, ik(x, h, goal)
        else:
            prev_y, prev_z, prev = anchors[r - 1 - initial]
            first, second = FAST_GROUPS[first_group] if fast else ("index", "pair")
            for frame, (half, phase, step, _) in enumerate(strokes, 1):
                u = np.clip((phase - 20) / 60, 0, 1)
                phase_name = first if half == 1 else second
                swing = [i not in SUPPORT[phase_name] for i in range(3)]
                frac = np.where(swing, u, float(half - 1))[:, None]
                goal = prev + frac * (p - prev)
                if fast:
                    # Smooth extra preload at the handover. Zero at both cut poses.
                    goal[:, 2] -= 0.4 * np.sin(frame / len(strokes) * np.pi) ** 2
                goal[swing, 2] += (4.25 if regulated else 3.65) * (
                    _stroke(phase / 20) - _stroke((phase - 80) / 20)
                )
                h = prev_z + (z - prev_z) * step / PITCH
                x = prev_y + step
                yield r, phase_name, phase, x, h, ik(x, h, goal)
        for phase, n in [("hold", 16 if fast else 40), ("align", 46), ("down", 82), ("up", UP_TICKS)]:
            for k in range(1, n + 1):
                yield r, phase, k / n, y, z, q


def compensate(m, d, phase, tips, anchor, loads):
    """Bound the PD target adjustment while the opposite digit(s) move."""
    delta = np.zeros(20)
    jac = np.zeros((3, m.nv))
    for i in SUPPORT[phase]:
        g = m.geom(b.DIGITS[i] + "_tip_sensor_frame").id
        mj.mj_jac(m, d, jac, None, d.geom_xpos[g], m.geom_bodyid[g])
        j = 6 + 4 * i
        J = jac[:, j : j + 4] * 1000
        gain = 0.35 * np.clip((loads[i] - 0.12) / 0.24, 0, 1)
        error = np.clip(gain * (anchor[i] - tips[i]), -0.3, 0.3)
        delta[j - 2 : j + 2] = J.T @ np.linalg.solve(J @ J.T + np.eye(3), error)
    return delta


def simulate(
    m,
    plate,
    *,
    feedback=False,
    single=None,
    fast=False,
    first_group="outer",
    overlap_ms=0,
    dynamics=None,
):
    if (overlap_ms or first_group != "outer") and not fast:
        raise ValueError("Overlap and alternate grouping require --fast-pair")
    regulated = dynamics is not None and (dynamics.regulator is not None or dynamics.retimed)
    plan = lift_schedule(targets(m, single, fast, first_group, regulated), overlap_ms)
    if fast:
        from scipy.interpolate import CubicSpline

        plan = list(plan)
        wrist_path = CubicSpline(np.arange(len(plan)), [row[3:5] for row, _ in plan])
    if dynamics is not None:
        m, d = dynamics.start()
    else:
        d = mj.MjData(m)
    stock_id = m.geom("stock").id
    blade = m.geom("blade").id
    groups = {
        m.geom(digit + "_" + s).id: j
        for j, digit in enumerate(b.DIGITS)
        for s in ("tip_sensor_frame", "distal")
    }
    panels = {i for i in range(m.ngeom) if m.geom(i).name.startswith("panel")}
    hand = set(range(m.ngeom)) - panels - {stock_id, blade, m.geom("board").id, m.geom("guard").id}

    if dynamics is not None:
        hand.discard(m.geom("wedge").id)

    def hull(i):
        k = m.geom_dataid[i]
        start = m.mesh_graphadr[k]
        n = m.mesh_graph[start]
        ids = m.mesh_graph[start + 2 + n : start + 2 + 2 * n]
        return m.mesh_vert[m.mesh_vertadr[k] + ids].astype(float)

    clouds = {i: hull(i) for i in hand}
    last = None
    ky = -49.0
    kz = HIGH
    rows = []
    f = np.empty(6)
    previous = None
    correction = np.zeros(20)
    for tick, ((r, phase, u, y, z, q), lift) in enumerate(plan):
        if last is None:
            d.qpos[2:22] = q
            last = np.array([y, z, ky, kz])
        if phase == "align":
            if u < 0.03:
                start = ky
                dest = points(d, "shield", plate)[:, 1].min() * 1000 - WIDTH + (0.10 if single else 0.07)
                if dest <= start:
                    raise ValueError("Reverse feed")
            ky = start + (dest - start) * _stroke(u)
        if phase == "down":
            kz = HIGH * (1 - _stroke(u))
        if lift:
            if previous == "up" and (
                kz < MIN_LIFT_MM or max(row[7][:, 3].max() for row in rows[-2:]) > 0.001
            ):
                raise ValueError(("Blade still loaded at handover", r, kz))
            if HIGH * _stroke(lift) <= kz:
                raise ValueError("Blade must be rising")
            kz = HIGH * _stroke(lift)
        elif phase == "up":
            kz = HIGH * _stroke(u)
        goal = np.array([y, z, ky, kz])
        if feedback:
            correction *= 0.8
            if phase in SUPPORT:
                if previous != phase:
                    anchor = tips.copy()
                correction += 0.2 * compensate(m, d, phase, tips, anchor, force.mean(0))
        if fast and (previous, phase) == FAST_GROUPS[first_group]:
            if min(row[7][:, :3].min() for row in rows[-3:]) < 0.08:
                if dynamics is None or not dynamics.audit:
                    raise ValueError("First group did not settle before second lift")
                dynamics.weak.append(tick)
        previous = phase
        if dynamics is not None and dynamics.regulator is not None:
            last_load = force[:, :3].mean(0) if tick else np.zeros(3)
            correction = dynamics.regulator.update(m, d, phase, u, last_load, tick * STEP)
        ctrl = np.clip(q + correction, *m.jnt_range[2:22].T)
        if fast:
            lastctrl = d.ctrl.copy() if tick else q
        else:
            d.ctrl[:] = ctrl
        delta = (goal - last) * 0.001 / N
        force = np.zeros((N, 4))
        if fast and phase in SUPPORT:
            wrist = wrist_path(tick - 1 + np.arange(N + 1) / N) * 0.001
        for sub in range(N):
            if fast:
                d.ctrl[:] = lastctrl + (ctrl - lastctrl) * ((sub + 1) / N)
            cmd = last * 0.001 + (sub + 1) * delta
            if fast and phase in SUPPORT:
                d.qpos[:2] = wrist[sub]
                d.qvel[:2] = (wrist[sub + 1] - wrist[sub]) / m.opt.timestep
            else:
                d.qpos[:2] = cmd[:2] - delta[:2]
                d.qvel[:2] = delta[:2] / m.opt.timestep
            d.mocap_pos[0, 1:] = cmd[2:]
            if dynamics is not None:
                dynamics.load(d, phase, cmd[2], cmd[3])
            mj.mj_step(m, d)
            for i, c in enumerate(d.contact):
                a, h = map(int, c.geom)
                if stock_id in (a, h) and a + h - stock_id in groups:
                    j = groups[a + h - stock_id]
                elif blade in (a, h) and a + h - blade in panels:
                    j = 3
                elif dynamics is not None and dynamics.food_contact(a, h):
                    continue
                else:
                    raise ValueError(
                        (
                            "unexpected contact",
                            r,
                            phase,
                            u,
                            m.geom(a).name,
                            m.geom(h).name,
                            c.dist,
                        )
                    )
                mj.mj_contactForce(m, d, i, f)
                force[sub, j] += max(0.0, f[0])
        if d.warning.number.any() or not np.isfinite(d.qpos).all():
            raise ValueError("unstable")
        last = goal
        mj.mj_fwdPosition(m, d)
        gap = 1000 * (
            min((v @ d.geom_xmat[i, 3:6]).min() + d.geom_xpos[i, 1] for i, v in clouds.items())
            - geom_vertices(m, d, blade)[:, 1].max()
        )
        front = points(d, "shield", plate)[:, 1].min() * 1000
        try:
            check_frame(phase, u, force, gap, kz, lifting=bool(lift))
        except SupportLost:
            if dynamics is None or not dynamics.audit:
                raise
            dynamics.weak.append(tick)
        tips = np.array([d.geom(name + "_tip_sensor_frame").xpos for name in b.DIGITS]) * 1000
        rows.append(
            (
                r,
                phase,
                u,
                (d.qpos[:22] if dynamics is not None else d.qpos).copy(),
                [ky, kz],
                front,
                gap,
                force,
                tips,
                lift,
            )
        )
        if dynamics is not None:
            m, d = dynamics.record(m, d, tick, phase, u, ky)
        if phase in ("hold", "down") and u == 1:
            print(
                r,
                phase,
                "front",
                front,
                "knife",
                ky,
                "gap",
                gap,
                "loads",
                force.mean(0),
                flush=True,
            )
    keys = "round phase u qpos knife front gap force tips lift".split()
    return {k: np.array(v) for k, v in zip(keys, zip(*rows))}


class SupportLost(ValueError):
    """Only the offline free-stock diagnostic can log this and continue."""


def check_frame(phase, u, force, gap, kz, *, lifting=False):
    if not np.isfinite(force).all() or not np.isfinite([gap, kz]).all():
        raise ValueError("Non-finite feedback")
    if phase == "approach":
        return
    if gap < 2:
        raise ValueError("Insufficient hand clearance")
    support = SUPPORT.get(phase, [0, 1, 2])
    if phase in SUPPORT:
        minimum = MIN_LIFT_MM if lifting and phase in ("outer", "index") else HIGH
        if kz < minimum or force[:, 3].max() > 0.001:
            raise ValueError("Blade not clear during handover")
        swing = [i for i in range(3) if i not in support]
        if 20 < u < 80 and force[:, swing].max() > 0.001:
            raise ValueError(("Swing finger dragged", phase, u, force.max(0)))
    if force[:, 3].max() > 3:
        raise ValueError("Excess guide load")
    if phase == "down" and kz < 58 and force[:, 3].mean() < 0.001:
        raise ValueError("Blade missed the guide")
    if force[:, support].min() < 0.08:
        raise SupportLost(("Support lost", phase, u, force.min(0)))


def split(food, planes):
    cutter = MCut()
    remainder = food
    pieces = []
    for i, y in enumerate(planes):
        quad = cutter_quad([0, 1, 0], y * 0.001)
        try:
            parts, info = cutter.cut(remainder, quad, i + 1)
        except RuntimeError as exc:
            if "MCUT dispatch returned -1" not in str(exc):
                raise
            # Some small end caps fail floating-polygon partitioning in metres.
            # Retry the same plane in millimetres without altering the blade path.
            mm = Mesh(remainder.vertices * 1000, remainder.triangles, remainder.materials)
            parts, info = cutter.cut(mm, quad * 1000, i + 1)
            for part in parts:
                part.vertices /= 1000

        if not info["intersected"] or len(parts) != 2 or not all(closed(p) for p in parts):
            raise ValueError("Incomplete cut")
        part, remainder = sorted(parts, key=lambda p: p.vertices[:, 1].max())
        pieces.append(part)
    pieces.append(remainder)
    total = sum(mass_properties(p)["volume"] for p in pieces)
    error = abs(total / mass_properties(food)["volume"] - 1)
    if error > 1e-6:
        raise ValueError("Volume mismatch")
    return pieces, error


def release(pieces, a, events):
    """One-way rigid slice replay. The remaining cut face is a stationary backstop."""
    from scipy.spatial import ConvexHull

    poses = np.zeros((len(a["phase"]), COUNT, 7))
    poses[:, :, 3] = 1
    tilt = []
    for j, start in enumerate(events):
        end = events[j + 1] if j + 1 < COUNT else len(poses)
        y = a["knife"][start, 0] * 0.001
        root = ET.fromstring(
            '<mujoco><option timestep=".0005" integrator="implicitfast" cone="elliptic"/><asset/><worldbody/></mujoco>'
        )
        world = root.find("worldbody")
        ET.SubElement(
            world,
            "geom",
            type="plane",
            size=".4 .3 .01",
            friction=".36 .001 .0001",
            solref=".005 1",
        )
        ET.SubElement(
            world,
            "geom",
            type="box",
            size=".036 .04 .03",
            pos=vec([0, y + 0.04, 0.03]),
            solref=".005 1",
        )
        blade = ET.SubElement(world, "body", name="wedge", mocap="true")
        ET.SubElement(
            blade,
            "geom",
            type="box",
            size=".09 .001425 .042",
            friction=".09 .001 .0001",
            solref=".006 1",
        )
        for i, p in enumerate(pieces[: j + 1]):
            name = f"slice{i}"
            body = ET.SubElement(world, "body", name=name)
            ET.SubElement(body, "freejoint")
            mesh(root.find("asset"), name, p.vertices[ConvexHull(p.vertices).vertices])
            ET.SubElement(
                body,
                "geom",
                type="mesh",
                mesh=name,
                density="1070",
                friction=".16 .001 .0001",
                solref=".005 1",
            )
        m = mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
        d = mj.MjData(m)
        d.qpos[:] = poses[start, : j + 1].ravel()
        if j:
            d.qvel[: 6 * j] = vel
        for k in range(start + 1, end + 1 if end < len(poses) else end):
            for sub in range(1, N + 1):
                t = sub / N
                ky, z = (a["knife"][k - 1] * (1 - t) + a["knife"][k] * t) * 0.001
                # Ramp in the slice-side half thickness over the first 40 ms after release.
                ramp = _stroke((k - start - 1 + t) / 8)
                d.mocap_pos[0] = [0, ky + 0.001425 - 0.00285 * ramp, z + 0.042]
                mj.mj_step(m, d)
            poses[k, : j + 1] = d.qpos.reshape(-1, 7)
            if d.warning.number.any() or not np.isfinite(d.qpos).all():
                raise ValueError("Unstable slices")
        vel = d.qvel.copy()
    for i, p in enumerate(pieces[:-1]):
        t = poses[-1, i]
        rot = Rotation.from_quat(np.roll(t[3:], -1)).as_matrix()
        verts = p.vertices @ rot.T + t[:3]
        if verts[:, 2].min() < -0.002 or abs(verts[:, :2]).max() > 0.25:
            raise ValueError("Slice off board")
        tilt.append(float(np.degrees(np.arcsin(abs(rot[2, 1])))))
    return poses, tilt


def finish(food, a, out, single=None, fast=False, first_group="outer"):
    phase = a["phase"]
    events = np.flatnonzero((phase == "down") & (a["u"] == 1))
    planes = a["knife"][events, 0]
    if (
        len(events) != COUNT
        or np.any(a["knife"][events, 1] != 0)
        or np.any(np.diff(a["knife"][:, 0]) < 0)
    ):
        raise ValueError("Incomplete or reversing stroke")
    pieces, error = split(food, planes)
    poses, tilt = release(pieces, a, events)
    np.savez_compressed(
        out / "slices.npz",
        poses=poses,
        events=events,
        **{
            f"{key}{i}": getattr(p, key)
            for i, p in enumerate(pieces)
            for key in ("vertices", "triangles", "materials")
        },
    )
    f = a["force"]
    down = (phase == "down") & (a["knife"][:, 1] < 58)
    walk = np.isin(phase, list(SUPPORT))
    moves = []
    for r in range(COUNT):
        for name, ids in SUPPORT.items():
            mask = (phase == name) & (a["round"] == r)
            if not mask.any():
                continue
            tips = a["tips"][mask]
            diff = tips[:, ids] - tips[0, ids]
            moves.append(
                dict(
                    cut=r + 1,
                    swing=name,
                    duration_ms=int(round(mask.sum() * STEP * 1000)),
                    travel_mm=(tips[-1, :, 1] - tips[0, :, 1]).tolist(),
                    drift_mm=float(np.linalg.norm(diff, axis=2).max()),
                    xy_drift_mm=float(np.linalg.norm(diff[:, :, :2], axis=2).max()),
                    support_n=float(f[mask][:, :, ids].min()),
                )
            )
    if single and [t["swing"] for t in moves] != [b.DIGITS[(r - 1) % 3] for r in range(COUNT)]:
        raise ValueError("Expected exactly one finger transfer before every cut")
    if fast and [t["swing"] for t in moves] != list(FAST_GROUPS[first_group]) * COUNT:
        raise ValueError("Unexpected finger grouping")
    report = dict(
        fast_pair=fast,
        groups=FAST_GROUPS[first_group] if fast else None,
        overlap_ms=[int(np.sum((a["round"] == r) & (a["lift"] > 0)) * 5) for r in range(1, COUNT)],
        interval_s=(np.diff(events) * STEP).tolist(),
        guide="wrist" if single else "middle",
        target_pitch_mm=single or PITCH,
        moves=moves,
        max_support_marker_drift_mm=max(t["drift_mm"] for t in moves),
        seconds=len(phase) * STEP,
        cuts=len(events),
        handoffs=COUNT if single or fast else COUNT - 1,
        planes_mm=planes.tolist(),
        pitch_mm=np.diff(planes).tolist(),
        max_error_mm=float(abs(np.diff(planes) - (single or PITCH)).max()),
        cut_seconds=((events + 1) * STEP).tolist(),
        pieces=len(pieces),
        volume_relative_error=error,
        min_support_n=min(t["support_n"] for t in moves),
        min_three_down_n=float(f[down, :, :3].min()),
        peak_finger_n=float(f[:, :, :3].max()),
        peak_guide_n=float(f[:, :, 3].max()),
        guide_fraction_below_58mm=float(np.mean(f[down, :, 3] > 0.001)),
        min_projected_hand_clearance_mm=float(a["gap"].min()),
        min_swap_edge_mm=float(a["knife"][walk, 1].min()),
        slice_tilt_deg=tilt,
        scope="Fixed stock support model. Geometric plane cuts. Separate rigid slice replay.",
    )
    (out / "report.json").write_text(json.dumps(report, indent=2) + "\n")
    print(report)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out", type=Path)
    parser.add_argument(
        "--feedback", action="store_true", help="Test optional load-dependent support correction"
    )
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument(
        "--fast-pair", action="store_true", help="Quick index and ring transfer, then middle guide."
    )
    mode.add_argument(
        "--single",
        type=float,
        choices=(2.5, 5.0),
        help="One finger before each cut, with wrist guide. Specify pitch in mm.",
    )
    parser.add_argument(
        "--first-group", choices=FAST_GROUPS, default="outer", help="First transfer in --fast-pair mode"
    )
    parser.add_argument(
        "--overlap-ms",
        type=int,
        default=0,
        help="Merge 0..145 ms of lift with the next transfer in --fast-pair mode",
    )
    args = parser.parse_args()
    if not args.fast_pair and (args.overlap_ms or args.first_group != "outer"):
        parser.error("--first-group and --overlap-ms require --fast-pair")
    out = args.out
    out.mkdir(parents=True, exist_ok=False)
    food = stock()
    a = simulate(
        *build(food, wrist=bool(args.single), fast=args.fast_pair),
        feedback=args.feedback,
        single=args.single,
        fast=args.fast_pair,
        first_group=args.first_group,
        overlap_ms=args.overlap_ms,
    )
    np.savez_compressed(out / "trace.npz", **a)
    finish(food, a, out, args.single, args.fast_pair, args.first_group)


if __name__ == "__main__":
    main()
