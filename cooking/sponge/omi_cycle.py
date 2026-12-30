"""Replay the OMI air cycle on the free V1 sponge. No hardware entry points."""
import argparse
import json
from pathlib import Path
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np

from cooking.assets import BASELINE
from cooking.cutting.setup750 import quat, numbers
from cooking.real.wuji_mount import FLANGE_FROM_HAND
from cooking.real.wuji_cycle import ease
from cooking.sim2real.omi_v3 import (
    DIP, HZ, MAIN, ROTATION, TICKS, WORLD, fixture, references,
)
from .dynamics import determinants
from .right_hand import Planner, scene

APPROACH = 120
PRELOAD = 80
NAMES = ('index_finger', 'middle_finger', 'ring_finger', 'pinky', 'thumb')


def setup(prepared):
    """Place the bench relative to the nominal TCP, preserving the sampled arm reach."""
    xml = ET.fromstring(scene(flange_from_hand=FLANGE_FROM_HAND))
    base = xml.find(".//body[@name='Base_R']")
    base.attrib.update(pos="0 0 0", quat=quat(WORLD))
    m = mj.MjModel.from_xml_string(ET.tostring(xml, encoding='unicode'))
    d = mj.MjData(m)
    snap = json.loads((BASELINE / 'omi_v2/workspace_snapshot.json').read_text())
    seed = np.deg2rad(snap['q_deg'])
    d.qpos[:7] = seed
    mj.mj_kinematics(m, d)
    # The index collision mesh is 51.415 / 48.787 mm below the flange.
    # Use the same nominal 1.3 mm overlap in both setups. No 16.5 mm offset.
    height = (48.787 if prepared else 51.415) + 30.49973 - 1.3
    origin = .001 * np.array([-36., -168., height])
    base.set('pos', numbers(origin - d.body('right_link7').xpos))
    return ET.tostring(xml, encoding='unicode'), origin, seed


def measure(m, d, pad, unexpected):
    load = np.zeros(5)
    w = np.empty(6)
    for i in np.flatnonzero(d.contact.geom.max(axis=1) > 0):
        a, b = sorted(d.contact.geom[i])
        body = m.geom_bodyid[b]
        if a < 0 and body in pad:
            mj.mj_contactForce(m, d, i, w)
            load[pad[body]] += w[0]
        else:
            unexpected.add((m.body(m.geom_bodyid[a]).name if a >= 0 else 'foam', m.body(body).name))
    return load


def summarize(a):
    steps = []
    for j in range(0, len(a['time'])-1, TICKS):
        idx = (j // TICKS) % 2
        moving = [0] if not idx else [1, 2]
        support = [1, 2] if not idx else [0]
        delta = 1000 * (a['tips'][j:j+TICKS+1] - a['tips'][j])
        f = a['loads'][j+1:j+TICKS+1]
        traverse = f[round(.3*MAIN):round(.7*MAIN)]
        steps.append(dict(
            key='XY'[idx], lift_mm=delta[:, moving, 2].max(axis=0).tolist(),
            travel_mm=(-delta[-1, moving, 1]).tolist(),
            dip_mm=delta[MAIN+DIP, moving, 2].tolist(),
            support_xy_mm=float(np.linalg.norm(delta[:, support, :2], axis=2).max()),
            support_min_N=float(f[:, support].min()),
            moving_clear_max_N=float(traverse[:, moving].max()),
            support_fraction=float((f[:, support].min(axis=1) > .08).mean()),
            end_load_N=f[-20:].mean(axis=0).tolist(),
            peak_N=float(f.max())))
    return steps


def run(out, prepared=False, rounds=2, air=False):
    q = fixture(prepared)
    wrist, fingers = references(q, rounds=rounds)
    xml, origin, seed = setup(prepared)
    if air:
        origin[2] += .025
    m = mj.MjModel.from_xml_string(xml)
    d = mj.MjData(m)
    p = Planner(m)
    pad = {m.body(f'r_{name}_{part}').id: i for i, name in enumerate(NAMES)
           for part in ('distal', 'tip_sensor_frame')}
    tet = m.flex_elem.reshape(-1, 4)
    n = round(1 / (HZ*m.opt.timestep))
    unexpected = set()
    rows = []
    for i in range(-APPROACH-PRELOAD, len(wrist)):
        k = max(i, 0)
        pos = origin + wrist[k]
        pos[2] += .007 * ease((-i-PRELOAD)/APPROACH)
        seed = p.ik(pos, WORLD @ ROTATION, seed, 'right')
        goal = np.r_[seed, fingers[k]]
        if i == -APPROACH-PRELOAD:
            d.qpos[:27] = goal
            mj.mj_forward(m, d)
            x0 = d.flexvert_xpos.copy()
            v0 = determinants(x0, tet)
        d.ctrl[:] = goal + d.qfrc_bias[:27] / m.actuator_gainprm[:, 0]
        if np.any((d.ctrl < m.actuator_ctrlrange[:, 0]) | (d.ctrl > m.actuator_ctrlrange[:, 1])):
            raise RuntimeError('Servo target outside limits')
        loads = []
        for _ in range(n):
            mj.mj_step(m, d)
            loads.append(measure(m, d, pad, unexpected))
        mj.mj_forward(m, d)
        if i < 0:
            continue
        x = d.flexvert_xpos
        rows.append(dict(time=i/HZ, qpos=d.qpos.copy(), reference=goal, loads=np.mean(loads, axis=0),
                         forces=loads, wrist=d.body('r_mount').xpos.copy(), tips=d.xpos[p.tips],
                         drift=(x-x0).mean(axis=0), volume=(determinants(x, tet)/v0).min()))
        if i % TICKS == 0:
            print(i, 'loads', np.round(rows[-1]['loads'], 3), 'other', unexpected, flush=True)
    a = {key: np.array([row[key] for row in rows]) for key in rows[0]}
    if np.any(d.warning.number) or not np.isfinite(a['qpos']).all() or a['volume'].min() <= 0:
        raise RuntimeError('Invalid dynamics')
    report = dict(mujoco=mj.__version__, prepared=prepared, air=air, rounds=rounds,
                  start_load_N=a['loads'][0].tolist(), steps=summarize(a),
                  nominal_origin_m=origin.tolist(), unexpected=sorted(unexpected),
                  min_volume_ratio=float(a['volume'].min()),
                  max_drift_mm=float(1000*np.linalg.norm(a['drift'][:, :2], axis=1).max()),
                  peak_N=float(a['forces'].max()),
                  tracking_max_rad=float(np.abs(a['qpos'][:-1, 11:23]-a['reference'][:-1, 11:23]).max()))
    out.mkdir(parents=True, exist_ok=False)
    (out/'model.xml').write_text(xml)
    np.savez_compressed(out/'trajectory.npz', **a)
    (out/'report.json').write_text(json.dumps(report, allow_nan=False, indent=2)+'\n')
    return report


if __name__ == '__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('out', type=Path)
    cli.add_argument('--prepared', action='store_true')
    cli.add_argument('--air', action='store_true')
    cli.add_argument('--rounds', type=int, default=2)
    run(**vars(cli.parse_args()))
