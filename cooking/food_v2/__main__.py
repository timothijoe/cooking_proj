"""Build an isolated set of three hollow peppers and one deforming tofu block."""

import argparse
import json
from dataclasses import asdict
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

from ..assets import OUTPUTS, PROJECT
from ..cutting.geometry import mass_properties
from ..food.bench import stroke
from ..food.catalog import MESH_ROOT, load_catalog, load_mesh
from ..food.response import BladeResponse
from .pepper import ShellCutter, hollow
from .tofu import experiment

CONFIG = PROJECT / "manifests/food_physics_v2.json"
OUT = OUTPUTS / "food_physics_v2"
PALETTE = {
    "red_bell_pepper": [[255, 146, 100], [173, 41, 25]],
    "yellow_bell_pepper": [[255, 235, 144], [204, 124, 14]],
    "green_bell_pepper": [[201, 228, 127], [65, 107, 38]],
}


def colors(name, count):
    raw = (MESH_ROOT / name / f"{name}_m.ply").read_bytes().partition(b"end_header\n")[2]
    return np.frombuffer(raw, np.uint8, count=count * 16).reshape(-1, 16)[:, 12:15].copy()


def ply(path, v, f, rgb):
    header = f"""ply
format binary_little_endian 1.0
element vertex {len(v)}
property float x
property float y
property float z
property uchar red
property uchar green
property uchar blue
element face {len(f)}
property list uchar int vertex_indices
end_header
"""
    vertices = np.empty(len(v), dtype=[("v", "<f4", 3), ("c", "u1", 3)])
    vertices["v"] = v
    vertices["c"] = rgb
    faces = np.empty(len(f), dtype=[("n", "u1"), ("t", "<i4", 3)])
    faces["n"] = 3
    faces["t"] = f
    path.write_bytes(header.encode("ascii") + vertices.tobytes() + faces.tobytes())


def pepper_run(folder, name, mat, wall, ribs):
    mesh = load_mesh(name)
    shell = hollow(mesh, wall, ribs)
    solid = mass_properties(mesh)["volume"]
    volume = mass_properties(shell)["volume"]
    rgb = colors(name, len(mesh.vertices))
    inner = shell.vertices[len(rgb) :]
    tone = np.tile(PALETTE[name][1], (len(inner), 1)).astype(float)
    # Emphasize the three ribs on the cavity boundary.
    theta = np.arctan2(inner[:, 1], inner[:, 0])
    rib = (0.5 + 0.5 * np.cos(3 * theta + 0.7)) ** 10
    tone += (np.array([254, 214, 129]) - tone) * rib[:, None] * 0.64
    rgb = np.vstack([rgb, tone]).astype(np.uint8)
    ply(folder / f"{name}.ply", shell.vertices, shell.triangles, rgb)
    arrays = {"v": shell.vertices * 1000, "f": shell.triangles, "tags": shell.materials, "rgb": rgb}
    results = []
    for fraction in [0.25, 0.5, 0.75]:
        cutter = ShellCutter()
        new = stroke(shell, mat, 1, fraction, 0.05, 30, cutter)
        if not new.get("two_parts"):
            raise RuntimeError(f"{name} split failed: {new.get('error', new['state'])}")
        # Evaluate the original geometry under identical material and drive settings.
        old = stroke(mesh, mat, 1, fraction, 0.05, 30, ShellCutter())
        if not old.get("two_parts"):
            raise RuntimeError("Solid control failed")
        results.append({"solid": old, "hollow": new})
        if fraction == 0.5:
            tree = cKDTree(arrays["v"])
            for i, part in enumerate(cutter.parts):
                rgb_part = rgb[tree.query(part.vertices)[1]]
                rgb_part[np.unique(part.triangles[part.materials == 1])] = PALETTE[name][0]
                ply(folder / f"{name}_half_{i}.ply", part.vertices / 1000, part.triangles, rgb_part)
                for key, arr in zip(
                    ["v", "f", "tags", "rgb"],
                    [part.vertices, part.triangles, part.materials, rgb_part],
                ):
                    arrays[key + str(i)] = arr
            for key, shape in [("solid", mesh), ("hollow", shell)]:
                arrays[key] = (
                    BladeResponse(mat, shape, 1, new["offset_mm"] / 1000, samples=400).spans * 1000
                )
    np.savez_compressed(folder / f"{name}.npz", **arrays)
    return {
        "name": name,
        "material": asdict(mat),
        "wall_mm": wall,
        "solid_cm3": solid * 1e6,
        "shell_cm3": volume * 1e6,
        "void_fraction": 1 - volume / solid,
        "sections": results,
    }


def tofu_run(folder, mat, config):
    mesh = load_mesh("tofu_block")
    body, trace, disp = experiment(mesh, mat, config)
    rgb = colors("tofu_block", len(mesh.vertices))
    positions = np.array([body.deform(mesh.vertices, u) for u in disp])
    # Check the forward-difference Jacobian at the lower corner of each cell throughout the press, including recovery.
    min_j = 1.0
    for u in disp:
        field = (body.points + u).reshape(*body.shape, 3)
        corners = np.array(
            [
                np.diff(field, axis=i)[: body.grid[0], : body.grid[1], : body.grid[2]]
                / body.step[i]
                for i in range(3)
            ]
        )
        min_j = min(min_j, float(np.linalg.det(np.moveaxis(corners, 0, -1)).min()))
    if min_j <= 0:
        raise RuntimeError("Inverted tofu element")
    peak = int(trace[:, 3].argmax())
    ply(folder / "tofu_pressed.ply", positions[peak], mesh.triangles, rgb)
    ply(folder / "tofu_rest.ply", mesh.vertices, mesh.triangles, rgb)
    np.savez_compressed(
        folder / "tofu.npz",
        trace=trace,
        positions_mm=(positions * 1000).astype("f"),
        faces=mesh.triangles,
        rgb=rgb,
        nodes_mm=body.points * 1000,
        disp_mm=(disp * 1000).astype("f"),
        shape=body.shape,
    )
    np.savetxt(
        folder / "tofu.csv",
        trace,
        delimiter=",",
        header="time_s,tool_travel_mm,reaction_n,indentation_mm",
        comments="",
    )
    return {
        "name": "tofu_block",
        "material": asdict(mat),
        "config": config,
        "min_corner_jacobian": min_j,
        "peak_force_n": float(trace[:, 2].max()),
        "depth_mm": float(trace[:, 3].max()),
        "after_recovery_mm": float(trace[-1, 3]),
        "light_peak_n": float(trace[:100, 2].max()),
        "max_lateral_mm": float(np.linalg.norm(disp[:, :, :2], axis=2).max() * 1000),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=OUT)
    parser.add_argument("--config", type=Path, default=CONFIG)
    args = parser.parse_args()
    cfg = json.loads(args.config.read_text())
    catalog = load_catalog()
    folder = args.output
    folder.mkdir(parents=True, exist_ok=False)
    results = {"schema": 2, "calibrated": False, "config": cfg, "peppers": []}
    for name, wall in cfg["pepper_wall_mm"].items():
        result = pepper_run(folder, name, catalog[name], wall, cfg["rib_depth_mm"])
        results["peppers"].append(result)
        print(name, round(result["void_fraction"], 3), flush=True)
    results["tofu"] = tofu_run(folder, catalog["tofu_block"], cfg["tofu"])
    (folder / "report.json").write_text(
        json.dumps(results, ensure_ascii=False, allow_nan=False, indent=2)
    )
    print(results["tofu"], flush=True)


if __name__ == "__main__":
    main()
