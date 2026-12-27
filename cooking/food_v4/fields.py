"""Recover real-scale FEM displacements for movie samples, in mm."""

import json
from pathlib import Path

import numpy as np

from .stock import Stock
from .trial import tofu


def cache(folder: Path):
    with np.load(folder / "trial.npz") as a:
        cfg = json.loads(str(a["config"]))
        mesh, mat = tofu(cfg)
        events = json.loads(str(a["events"]))
        records = a["records"]
        grids = a["grids"]
        n = len(a["phase"])
    ends = [event["tick"] for event in events]
    bounds = [0] + ends + [n]
    front = [mesh.vertices[:, 1].min()] + [e["offset_mm"] * 0.001 for e in events]
    for j, g in enumerate(grids):
        dst = folder / f"field_{j}.npy"
        if dst.exists():
            continue
        size = np.ptp(mesh.vertices, axis=0)
        size[1] = mesh.vertices[:, 1].max() - front[j]
        block = Stock(size, mat, {**cfg, "grid": g.tolist()})
        indices = np.arange(bounds[j], bounds[j + 1], 4)
        h = records[5 * indices + 4, 22 : 22 + len(block.prev)]
        data = (h @ block.G.T).reshape(len(h), *(g + 1), 3)
        np.save(dst, (data * 1000).astype("f"))
        print(dst, flush=True)


if __name__ == "__main__":
    from ..assets import OUTPUTS

    cache(OUTPUTS / "food_physics_v4" / "tapered" / "nominal")
