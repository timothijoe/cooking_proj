"""SI-unit material records. Geometry and physical hypotheses are kept separate."""

import json
import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass, replace
from pathlib import Path

import numpy as np

from ..assets import ESSENTIAL, PROJECT
from ..cutting.geometry import Mesh, closed, mass_properties
from ..cutting.stock import stock_mesh
from ..scene import add_potato, compile_scene

CATALOG = PROJECT / "manifests/food_physics_v1.json"
MESH_ROOT = ESSENTIAL / "core/meshes/mesh_assets_v5"
FOODS = (
    "potato",
    "cucumber",
    "dried_tofu",
    "tofu_block",
    "red_bell_pepper",
    "yellow_bell_pepper",
    "green_bell_pepper",
    "scallion",
    "scallion_bunch",
)


@dataclass(frozen=True)
class Material:
    label: str
    mass_kg: float
    board_mu: float
    knife_mu: float
    young_pa: float
    poisson: float
    fracture_j_m2: float
    skin_mm: float
    skin_factor: float
    damping_ns_m2: float
    crush_strain: float

    def __post_init__(self):
        if not isinstance(self.label, str) or not self.label.strip():
            raise ValueError("Missing food name")
        for k, v in vars(self).items():
            if k != "label" and (type(v) not in (float, int) or not math.isfinite(v)):
                raise ValueError(f"Invalid value for {k}")
        if not (0 < self.mass_kg <= 10 and 0 < self.young_pa <= 1e9 and 0 <= self.poisson < 0.5):
            raise ValueError("Invalid mass or elastic parameters")
        if not (
            0 < self.fracture_j_m2 <= 1e6
            and 0 <= self.skin_mm <= 100
            and 1 <= self.skin_factor <= 100
            and 0 < self.crush_strain < 1
        ):
            raise ValueError("Invalid fracture or skin parameters")
        if not (
            0 <= self.board_mu <= 5 and 0 <= self.knife_mu <= 5 and 0 <= self.damping_ns_m2 <= 1e5
        ):
            raise ValueError("Invalid friction or damping")

    @property
    def modulus(self):
        return self.young_pa / (1 - self.poisson**2)


def load_catalog(path=CATALOG):
    data = json.loads(Path(path).read_text(encoding="utf-8"))
    if (
        not isinstance(data, dict)
        or not isinstance(data.get("foods"), dict)
        or data.get("schema") != 1
        or data.get("status") != "uncalibrated"
        or set(data["foods"]) != set(FOODS)
    ):
        raise ValueError("Expected the nine food profiles in schema 1 (uncalibrated)")
    return {k: Material(**data["foods"][k]) for k in FOODS}


def instance(name, material, scale=(1, 1, 1), seed=None):
    """Per-food streams make a single-food run reproduce its row in a batch."""
    scale = np.asarray(scale, float)
    if scale.shape != (3,) or not np.isfinite(scale).all() or np.any((scale < 0.5) | (scale > 1.5)):
        raise ValueError("Expected three axis scale factors in [0.5, 1.5]")
    if seed is not None:
        rng = np.random.default_rng([seed, FOODS.index(name)])
        scale = scale * rng.uniform(0.96, 1.04, 3)
        # Local variation around each category's nominal record, not estimated distributions.
        material = replace(
            material,
            board_mu=material.board_mu * rng.uniform(0.9, 1.1),
            knife_mu=material.knife_mu * rng.uniform(0.9, 1.1),
            young_pa=material.young_pa * rng.uniform(0.8, 1.2),
            poisson=float(np.clip(material.poisson + rng.uniform(-0.01, 0.01), 0, 0.49)),
            fracture_j_m2=material.fracture_j_m2 * rng.uniform(0.85, 1.15),
        )
    # Preserve effective bulk density when the shape changes.
    return replace(material, mass_kg=float(material.mass_kg * scale.prod())), scale


def _v5_mesh(path):
    """Read the specific V5 little-endian XYZ + RGBA triangle files without new dependencies."""
    raw = path.read_bytes()
    header, sep, body = raw.partition(b"end_header\n")
    lines = [
        line for line in header.decode("ascii").splitlines() if not line.startswith("comment ")
    ]
    if not sep or len(lines) != 12 or lines[:2] != ["ply", "format binary_little_endian 1.0"]:
        raise ValueError(f"Unsupported V5 PLY header: {path}")
    nv, nf = int(lines[2].split()[-1]), int(lines[10].split()[-1])
    if (
        lines[2] != f"element vertex {nv}"
        or lines[10] != f"element face {nf}"
        or lines[3:6] != [f"property float {k}" for k in "xyz"]
        or lines[6:10] != [f"property uchar {k}" for k in ("red", "green", "blue", "alpha")]
        or lines[11] != "property list uchar int vertex_indices"
        or min(nv, nf) < 4
        or len(body) != 16 * nv + 13 * nf
    ):
        raise ValueError(f"Unexpected V5 mesh layout: {path}")
    vertices = np.frombuffer(body, dtype=[("v", "<f4", 3), ("color", "u1", 4)], count=nv)["v"]
    faces = np.frombuffer(body, dtype=[("n", "u1"), ("f", "<i4", 3)], offset=16 * nv)
    if not np.all(faces["n"] == 3) or faces["f"].min() < 0 or faces["f"].max() >= nv:
        raise ValueError("Invalid face indices or non-triangular V5 input")
    return Mesh(vertices.astype(float), faces["f"].astype(np.uint32), np.zeros(nf, np.int32))


def load_mesh(name, root=MESH_ROOT):
    if name not in FOODS:
        raise ValueError(f"Unknown food: {name}")
    if name == "potato":
        # Compile only the original procedural food, no robot/renderer needed.
        xml = ET.fromstring("<mujoco><asset/><worldbody/></mujoco>")
        add_potato(xml, 0.052)
        mesh = stock_mesh(compile_scene(xml))
    else:
        mesh = _v5_mesh(Path(root) / name / f"{name}_m.ply")
    if (
        not np.isfinite(mesh.vertices).all()
        or not closed(mesh)
        or mass_properties(mesh)["volume"] <= 0
    ):
        raise ValueError(f"Invalid stock mesh: {name}")
    return mesh
