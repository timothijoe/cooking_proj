"""Postprocess simulated data only. Track the original sponge material below each pad."""

import argparse
import json
from pathlib import Path

import numpy as np

from .wrist_sync_sim import setup


def surface_path(nodes, triangles, xy):
    # Barycentric coordinates fixed at the first sample of a support interval.
    corners = nodes[0, triangles, :2]
    columns = np.concatenate([corners, np.ones((*corners.shape[:2], 1))], axis=-1)
    w = np.linalg.solve(
        columns.transpose(0, 2, 1), np.broadcast_to(np.r_[xy, 1.0], (len(columns), 3))[..., None]
    )[..., 0]
    k = np.argmax(w.min(axis=1))
    if w[k].min() < -1e-6:
        raise ValueError("Contact marker outside the top of the sponge")
    return np.einsum("nfc,f->nc", nodes[:, triangles[k]], w[k])


def surface_slip(m, a):
    xyz = a["tip"]
    assert np.allclose(np.linalg.norm(xyz - a["anchor"], axis=2), a["err"])
    nodes = 1000 * (m.body_pos[m.flex_vertbodyid] + a["qpos"][:, 54:].reshape(len(xyz), -1, 3))
    faces = m.flex_shell.reshape(-1, 3)
    top = faces[np.all(faces % 4 == 3, axis=1)]  # v6 5 x 9 x 4 grid
    assert len(top) == 64
    slips = np.zeros_like(a["err"])
    for i in range(3):
        indices = np.flatnonzero(a["support"][:, i])
        if not len(indices):
            continue
        region = surface_path(nodes[indices], top, xyz[indices[0], i, :2])
        rel = xyz[indices, i, :2] - region[:, :2]
        slip = np.linalg.norm(rel - rel[0], axis=1)
        slips[indices, i] = slip
    return slips


def check(m, path):
    a = dict(np.load(path))
    report = json.loads(path.with_suffix(".json").read_text())
    assert np.isclose(a["err"][a["support"]].max(), report["max_mm"])
    assert not report["unexpected"] and report["min_volume"] > 0.0
    slips = surface_slip(m, a)
    items = []
    for i in range(3):
        indices = np.flatnonzero(a["support"][:, i])
        if not len(indices):
            continue
        slip = slips[indices, i]
        items.append(
            dict(
                finger=["index", "middle", "ring"][i],
                start_s=float(indices[0] * 0.01),
                world_mm=a["err"][indices, i].max(),
                relative_xy_mm=slip.max(),
                min_N=a["load"][indices, i].min(),
            )
        )
    print(path.stem, items)
    return items


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("folder", type=Path)
    root = p.parse_args().folder
    m = setup()[0]
    report = {f.stem: check(m, f) for f in sorted(root.glob("*.npz"))}
    (root / "surface.json").write_text(json.dumps(report, indent=2) + "\n")
