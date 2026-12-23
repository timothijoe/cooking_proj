"""MCUT topology transfer adapted from the November hand_first_cutting plant."""

import xml.etree.ElementTree as ET
from copy import deepcopy

import mujoco as mj
import numpy as np

from ..scene import compile_scene
from .geometry import Mesh, closed, mass_properties


def numbers(array):
    return " ".join(map(str, np.ravel(array)))


def stock_mesh(m):
    """Extract the same convex surface used by MuJoCo, in body coordinates."""
    i = m.mesh("potato").id
    vertices = m.mesh_vert[m.mesh_vertadr[i] : m.mesh_vertadr[i] + m.mesh_vertnum[i]].astype(float)
    faces = m.mesh_face[m.mesh_faceadr[i] : m.mesh_faceadr[i] + m.mesh_facenum[i]].copy()
    g = m.geom("food")
    rot = np.empty(9)
    mj.mju_quat2Mat(rot, g.quat)
    used, indices = np.unique(faces, return_inverse=True)
    return Mesh(
        vertices[used] @ rot.reshape(3, 3).T + g.pos,
        indices.reshape(-1, 3),
        np.zeros(len(faces), np.int32),
    )


def split(cutter, mesh, patch, cut):
    """Return two sealed solids, positive Y side first. Never accept a partial cut."""
    parts, _ = cutter.cut(mesh, patch, cut)
    if len(parts) != 2 or not all(closed(p) for p in parts):
        raise RuntimeError("Blade sweep failed to produce two closed fragments")
    props = [mass_properties(p) for p in parts]
    error = abs(sum(p["volume"] for p in props) / mass_properties(mesh)["volume"] - 1)
    if error > 1e-6:
        raise RuntimeError("Non-conservative split")
    if props[0]["centre"][1] < props[1]["centre"][1]:
        parts.reverse()
    return parts, error


def add_mesh(scene, body, mesh, name, mass, color):
    ET.SubElement(
        scene.find("asset"),
        "mesh",
        name=name,
        vertex=numbers(mesh.vertices),
        face=numbers(mesh.triangles),
    )
    return ET.SubElement(
        body,
        "geom",
        name=name,
        type="mesh",
        mesh=name,
        mass=str(mass),
        rgba=color,
        friction="1 .005 .0001",
        solref=".01 1",
    )


def material_scene(root, stock, slices, density):
    scene = deepcopy(root)
    food = scene.find(".//body[@name='potato']")
    food.remove(food.find("geom"))
    scene.find("asset").remove(scene.find(".//mesh[@name='potato']"))
    add_mesh(scene, food, stock, "food", density * mass_properties(stock)["volume"], ".94 .69 .31 1")
    for i, piece in enumerate(slices, 1):
        name = f"slice_{i}"
        body = ET.SubElement(scene.find("worldbody"), "body", name=name)
        ET.SubElement(body, "freejoint", name=name)
        add_mesh(scene, body, piece, name, density * mass_properties(piece)["volume"], "1 .82 .46 1")
    for geom in scene.findall("worldbody/body/geom"):
        if geom.get("name", "").startswith("slice_") or geom.get("name") == "food":
            geom.attrib.update(contype="2", conaffinity="7")
    return scene


def transfer(scene, old_model, old):
    """Appended free joint inherits parent origin pose and twist at separation."""
    m = compile_scene(scene)
    d = mj.MjData(m)
    assert m.nq == old_model.nq + 7 and m.nv == old_model.nv + 6
    d.qpos[:-7] = old.qpos
    d.qvel[:-6] = old.qvel
    d.qpos[-7:] = old.joint("stock").qpos
    d.qvel[-6:] = old.joint("stock").qvel
    d.ctrl[:] = old.ctrl
    d.time = old.time
    mj.mj_forward(m, d)
    return m, d
