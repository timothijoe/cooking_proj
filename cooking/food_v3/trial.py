import json

import numpy as np

from ..assets import PROJECT
from ..food.catalog import load_catalog, load_mesh
from ..regrasp import CURL, smooth
from ..scene import TABLE
from .contact import Contact
from .hand import Coupled

CONFIG = PROJECT / "manifests/food_physics_v3.json"


def config():
    return json.loads(CONFIG.read_text())


def run(cfg, verbose=False):
    v = load_mesh("tofu_block").vertices
    size = np.ptp(v, axis=0)[[1, 0, 2]]
    mat = load_catalog()["tofu_block"]
    b = Contact(size, mat, cfg)
    origin = np.array(cfg["origin_m"])
    r = Coupled(b, origin)
    z = TABLE + size[2]
    start = origin + np.array(cfg["anchors_mm"]) * 0.001
    retreat = cfg["retreat_mm"] * 0.001
    stride = cfg["step_mm"] * 0.001
    target = cfg["target_n"]
    tips = np.column_stack([start, np.full(3, z + 0.006)])
    curl = np.full(3, CURL)
    shift = np.array([-0.001, 0, z + 0.006 - 0.315])
    r.place(shift, tips, curl)
    r.reset(r.arm, r.q)
    frames = []
    phases = []
    loads = np.zeros(3)

    def tick(phase, regulate=(0, 1, 2), push=0):
        nonlocal loads
        for j in regulate:
            tips[j, 2] += np.clip((loads[j] - target) * 0.00075, -0.00006, 0.00008)
            tips[j, :2] += np.clip(
                0.17 * (anchor[j] - r.d.site_xpos[r.tips[j], :2]), -0.00008, 0.00008
            )
        r.push = push
        r.place(shift, tips, curl)
        r.command(left=r.arm, hand=r.q)
        loads = r.step()
        frames.append(r.d.qpos.copy())
        phases.append(phase)
        if verbose and len(phases) % 25 == 0:
            print(
                len(phases),
                phase,
                loads.round(3),
                np.round((b.C @ b.prev).max() * 1e3, 3),
                (b.q * 1000).round(3),
                (tips[:, 2] * 1000).round(2),
                flush=True,
            )

    anchor = start.copy()
    for k in range(120):
        s = smooth((k + 1) / 120)
        shift[2] = z + 0.006 * (1 - s) - 0.315
        tips[:, 2] = z + 0.006 * (1 - s)
        tick("approach", ())
    for k in range(140):
        tick("press")
    for k in range(240):
        u = (k + 1) / 240
        seg = int(min(2, u * 3))
        s = (seg + smooth(u * 3 - seg)) / 3
        shift[1:] = [s * retreat, z - 0.315 + 0.004 * s]
        curl[:] = CURL * (1 - s) + 0.09 * s
        tick("retreat" + str(seg + 1), push=cfg["push_n"] if 80 <= k < 120 else 0)
    for move, j in enumerate([0, 2, 1]):
        base = tips[j].copy()
        for k in range(100):
            u = (k + 1) / 100
            s = smooth(np.clip((u - 0.26) / 0.48, 0, 1))
            lift = np.sin(np.pi * u) ** 2 * 0.005
            shift[1:] = [
                retreat + (stride - retreat) * (move + s) / 3,
                z - 0.315 + 0.004 * (1 - (move + s) / 3),
            ]
            tips[j] = base + [0, s * stride, lift]
            curl[j] = 0.09 + (CURL - 0.09) * s
            tick(
                "lift" + str(j),
                [i for i in range(3) if i != j],
                cfg["push_n"] if 35 <= k < 65 else 0,
            )
        anchor[j, 1] += stride
        for k in range(65):
            tick("seat" + str(j))
    for k in range(80):
        tick("hold")
    end = tips.copy()
    for k in range(120):
        s = smooth((k + 1) / 120)
        tips[:, 2] = end[:, 2] + s * 0.013
        shift[2] = z - 0.315 + s * 0.013
        tick("release", ())
    return r, np.asarray(frames), np.asarray(phases)
