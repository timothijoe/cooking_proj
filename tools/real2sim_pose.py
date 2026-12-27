"""Fit a display pose to approximate landmarks. No hardware or runtime control."""
import json
import sys
from pathlib import Path

import mujoco as mj
import numpy as np
from scipy.optimize import least_squares

root = Path(__file__).resolve().parents[1]
out = Path(sys.argv[1])
out.mkdir(parents=True, exist_ok=False)
height = 1.21
pose = {'shoulder_z': height, 'units': 'm', 'source': 'visual estimate, not telemetry'}
for side, s in [('right', -1), ('left', 1)]:
    path = root/'local/essential/core/robots/m6lite750/arms'/side/'mjcf/arm.xml'
    m = mj.MjModel.from_xml_path(str(path))
    d = mj.MjData(m)
    rot = np.array([[1, 0, 0], [0, 0, s], [0, -s, 0]])
    origin = np.array([0, .04*s, height])
    elbow = np.array([.244, s*.445, height-.2])
    wrist = np.array([.50, s*(.21 if s < 0 else .26), .94])
    forward = np.array([.67, -.67*s, -.32])
    forward /= np.linalg.norm(forward)
    def pos(i):
        return origin + rot @ d.xpos[i]

    def error(q):
        d.qpos[:] = q
        mj.mj_forward(m, d)
        return np.r_[pos(4)-elbow, (pos(9)-wrist)*2,
                     (rot @ d.xmat[9].reshape(3,3)[:,2]-forward)*.12, .004*q]

    rng = np.random.default_rng(34)
    lo, hi = m.jnt_range.T
    fit = min((least_squares(error, rng.uniform(lo, hi), bounds=(lo,hi), max_nfev=90)
               for _ in range(20)), key=lambda r:r.cost)
    error(fit.x)
    print(side, pos(4), pos(9), rot @ d.xmat[9].reshape(3,3)[:,2])
    pose[side] = {m.body(i).name: [pos(i).tolist(), (rot @ d.xmat[i].reshape(3,3)).tolist()]
                  for i in range(1,10)}
(out/'pose.json').write_text(json.dumps(pose, indent=2))
