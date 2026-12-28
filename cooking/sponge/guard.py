"""Fixed archival geometry and collision pieces for a rigid Wuji 2 middle-finger shield."""

import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np

from ..cutting.stock import numbers
from . import LOCAL
from .endpoint import BODY, LOCAL_A

ARCHIVE = LOCAL / "research/experiments/wuji21-symmetric/archive-20261227-212426/motion.npz"


def geometry():
    """Transform archive triangles once into the right middle phalanx frame."""
    with np.load(ARCHIVE) as a:
        hand = a["Wuji22_Right_poses"][0, list(a["Wuji22_Right_bones"]).index(BODY)]
        guard = a["poses"][0, list(a["names"]).index("Guard/g72")]
        v = (a["Guard/g72_v"] @ guard[:, :3].T + guard[:, 3] - hand[:, 3]) @ hand[:, :3]
        if not np.allclose(v[205], LOCAL_A, rtol=0, atol=1e-10):
            raise ValueError("Unexpected A vertex or mount")
        return v, a["Guard/g72_f"]


# Vertex layout of the archived V1 mesh. The finger loop starts after the plate.
PLATE = 1056


def pieces(v, faces):
    """Every triangle belongs fully to one hull. Do not bridge the finger loop."""
    center = v[faces].mean(axis=1)
    plate = faces.max(axis=1) < PLATE
    angle = np.arctan2(center[:, 1] + 0.001, center[:, 0]) + np.pi
    group = np.where(plate, np.floor(center[:, 0] / 0.007), 10 + np.floor(angle * 16 / (2 * np.pi)))
    for k in np.unique(group):
        yield v[np.unique(faces[group == k])]


def mounted(xml, *, legacy=False):
    v, faces = geometry()
    root = ET.fromstring(xml)
    asset = root.find("asset")
    ET.SubElement(asset, "mesh", name="guard", vertex=numbers(v), face=numbers(faces))
    body = ET.SubElement(root.find(f".//body[@name='{BODY}']"), "body", name="guard")
    # Count mass on the visible mesh only. Legacy is the historical reference
    # run, with the old shield-finger collision filtering.
    ET.SubElement(
        body,
        "geom",
        name="shield",
        mesh="guard",
        type="mesh",
        contype="1" if legacy else "0",
        conaffinity="10" if legacy else "0",
        mass=".011",
        rgba=".26 .70 .89 1",
    )
    if not legacy:
        add_pieces(asset, body, v, faces)
    ET.SubElement(body, "site", name="guard_A", pos=numbers(v[205]), size=".00025", rgba="0 0 0 0")
    return ET.tostring(root, encoding="unicode")


def add_pieces(asset, body, v, faces):
    for i, vertices in enumerate(pieces(v, faces)):
        name = f"guard_piece_{i}"
        ET.SubElement(asset, "mesh", name=name, vertex=numbers(vertices))
        # Bit 1 includes every finger and the sponge. 2 and 8 cover table and arm.
        ET.SubElement(
            body,
            "geom",
            name=name,
            type="mesh",
            mesh=name,
            mass="0",
            contype="512",
            conaffinity="11",
            rgba="0 0 0 0",
        )


class IndexClearance:
    """Nearest shield to index distance across all link and tile pairs."""

    def __init__(self, m):
        self.m = m
        self.guard = [i for i in range(m.ngeom) if m.geom(i).name.startswith("guard_piece_")]
        self.index = [
            int(i)
            for i in np.flatnonzero(m.geom_contype)
            if m.body(m.geom_bodyid[i]).name.startswith("r_index_finger_")
        ]
        if (
            not self.guard
            or not self.index
            or any(not m.geom_conaffinity[i] & m.geom_contype[j] for i in self.guard for j in self.index)
        ):
            raise ValueError("Missing shield-index collision pairs")
        self.ids = np.array(self.guard + self.index)
        self.center, self.extent = np.split(m.geom_aabb[self.ids], 2, axis=1)

    def gap(self, d):
        # Lower bounds from world AABBs cull distant pairs before convex queries.
        rot = d.geom_xmat[self.ids].reshape(-1, 3, 3)
        centers = d.geom_xpos[self.ids] + np.einsum("ijk,ik->ij", rot, self.center)
        half = np.einsum("ijk,ik->ij", abs(rot), self.extent)
        n = len(self.guard)
        sep = abs(centers[:n, None] - centers[n:]) - half[:n, None] - half[n:]
        lower = np.linalg.norm(np.maximum(sep, 0), axis=2).ravel()
        best = 0.2
        for i in np.argsort(lower):
            if lower[i] > max(0, best):
                break
            g, j = divmod(int(i), len(self.index))
            best = min(best, mj.mj_geomDistance(self.m, d, self.guard[g], self.index[j], 0.2, None))
        return best
