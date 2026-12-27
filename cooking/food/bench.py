"""Three independent probes: compression, constrained sliding, and a single planar cut."""

import hashlib
import xml.etree.ElementTree as ET
from dataclasses import asdict

import mujoco as mj
import numpy as np

from ..cutting.geometry import Mesh, closed, cutter_quad, mass_properties
from ..cutting.stock import numbers
from ..scene import compile_scene
from .response import BladeResponse, indentation


def slide(mesh, food, push_n):
    """Apply a known horizontal load after settling. Lock rotation to separate slip from roll."""
    root = ET.fromstring("""<mujoco>
      <option timestep=".0001" cone="elliptic" impratio="50"/>
      <asset><mesh name="shape"/></asset>
      <worldbody>
        <geom type="plane" size="0 0 .01" priority="1" solref=".004 1"/>
        <body name="sample">
          <joint type="slide" axis="1 0 0"/><joint type="slide" axis="0 0 1"/>
          <geom type="mesh" mesh="shape"/>
        </body>
      </worldbody>
    </mujoco>""")
    root.find("asset/mesh").attrib.update(
        vertex=numbers(mesh.vertices), face=numbers(mesh.triangles)
    )
    root.find("worldbody/geom").set("friction", f"{food.board_mu} .005 .0001")
    root.find("worldbody/body").set("pos", f"0 0 {0.0001 - mesh.vertices[:, 2].min()}")
    root.find("worldbody/body/geom").set("mass", str(food.mass_kg))
    model = compile_scene(root)
    data = mj.MjData(model)
    mj.mj_step(model, data, nstep=2000)
    if data.ncon == 0 or abs(data.qvel[1]) > 0.001:
        raise RuntimeError("Sample did not settle")
    contact_mu = float(data.contact[0].friction[0])
    start = data.qpos[0]
    data.qfrc_applied[0] = push_n
    # Coulomb sliding can alternate between contact and tiny vertical excursions.
    # Check the entire trajectory rather than relying on the final substep.
    z = np.empty(600)
    contacts = 0
    for i in range(len(z)):
        mj.mj_step(model, data)
        z[i] = data.qpos[1]
        contacts += int(data.ncon > 0)
    travel = float((data.qpos[0] - start) * 1000)
    ideal = max(0.0, push_n / food.mass_kg - 9.81 * food.board_mu) * 0.06**2 * 500
    if (
        data.warning.number.any()
        or not np.isfinite(z).all()
        or not np.isfinite(travel)
        or not contacts
        or np.ptp(z) > 0.0005
        or abs(travel - ideal) > 0.1 + 0.03 * ideal
    ):
        raise RuntimeError("Invalid sliding trial")
    return {
        "push_n": push_n,
        "duration_s": 0.06,
        "contact_mu": contact_mu,
        "travel_mm": travel,
        "ideal_mm": ideal,
        "contact_fraction": contacts / len(z),
        "vertical_range_mm": float(np.ptp(z) * 1000),
        "end_speed_m_s": float(data.qvel[0]),
    }


def divide(cutter, mesh, axis, offset, mass):
    """Check every component; multiple components are diagnostic, not a dual-arm pass."""
    # Span even the large scallion bunch. This fixture is independent of the real cleaver.
    span = max(0.4, float(np.abs(mesh.vertices).max()) + 0.01)
    patch = cutter_quad(np.eye(3)[axis], offset, -0.1, max(0.2, span), span)
    # Thin leaf intersections are ill-conditioned at metre scale in MCUT 1.3.
    # Convert both operands to mm, with no change of the requested plane.
    mm_mesh = Mesh(mesh.vertices * 1000, mesh.triangles, mesh.materials)
    parts_mm, info = cutter.cut(mm_mesh, patch * 1000)
    parts = [Mesh(p.vertices / 1000, p.triangles, p.materials) for p in parts_mm]
    if not info["intersected"] or len(parts) < 2 or not all(closed(p) for p in parts):
        raise RuntimeError("No closed split")
    total = mass_properties(mesh)["volume"]
    volumes = [mass_properties(part)["volume"] for part in parts]
    error = abs(sum(volumes) / total - 1)
    if not np.isfinite(error) or error > 1e-6:
        raise RuntimeError("Volume not conserved")
    perturb = max(float(np.linalg.norm(f["perturbation"])) for f in info["fragments"])
    if perturb > 0.001:
        raise RuntimeError("MCUT shifted the plane by more than 1 micrometre")
    return {
        "pieces": len(parts),
        "volume_error": error,
        "perturbation_mm": perturb,
        "masses_kg": [mass * v / total for v in volumes],
        "two_parts": len(parts) == 2,
    }


def stroke(mesh, food, axis, fraction, speed, limit_n, cutter):
    coord = mesh.vertices[:, axis]
    offset = float(coord.min() + fraction * np.ptp(coord))
    try:
        local = BladeResponse(food, mesh, axis, offset)
    except ValueError as exc:
        return {
            "axis": "XY"[axis],
            "fraction": fraction,
            "offset_mm": offset * 1000,
            "speed_m_s": speed,
            "limit_n": limit_n,
            "state": "geometry_error",
            "error": str(exc),
        }
    upper = local.top.max()
    height = upper - local.bottom.min()
    # Sample at most every 0.1 mm, including the final intersection.
    depths = np.linspace(0, height, max(201, int(np.ceil(height / 0.0001)) + 1))
    state = "complete"
    trace = []
    for depth in depths:
        force = local.advance(upper - depth, speed)
        trace.append([float(depth * 1000), force, local.cut_fraction])
        if local.crushed:
            state = "compression_limit"
            break
        if force > limit_n:
            state = "force_limit"
            break
    curve = np.array(trace)
    result = {
        "axis": "XY"[axis],
        "fraction": fraction,
        "offset_mm": offset * 1000,
        "speed_m_s": speed,
        "limit_n": limit_n,
        "area_mm2": local.area * 1e6,
        "peak_n": float(curve[:, 1].max()),
        "work_mj": float(np.trapezoid(curve[:, 1], curve[:, 0])),
        "duration_s": float(curve[-1, 0] / 1000 / speed),
        "cut_fraction": local.cut_fraction,
        "max_ligament_mm": local.remaining * 1000,
        "trace": trace,
    }
    if state == "complete" and local.remaining > 1e-8:
        state = "incomplete"
    if state == "complete":
        try:
            result.update(divide(cutter, mesh, axis, offset, food.mass_kg))
        except (RuntimeError, ValueError) as e:
            state = "geometry_error"
            result["error"] = str(e)
    result["state"] = state
    return result


def trial(name, food, scale, original, cutter, fractions, speed, limit_n, push_n):
    mesh = Mesh(original.vertices * scale, original.triangles, original.materials)
    size = np.ptp(mesh.vertices, axis=0)
    volume = mass_properties(mesh)["volume"]
    axis = 0 if name == "cucumber" else 1
    return {
        "name": name,
        "material": asdict(food),
        "scale_xyz": scale.tolist(),
        "mesh_sha256": hashlib.sha256(
            mesh.vertices.tobytes() + mesh.triangles.tobytes()
        ).hexdigest(),
        "size_mm": (size * 1000).tolist(),
        "volume_cm3": volume * 1e6,
        "effective_density_kg_m3": food.mass_kg / volume,
        "press": indentation(food, float(size[2])),
        "slide": slide(mesh, food, push_n),
        "cuts": [stroke(mesh, food, axis, f, speed, limit_n, cutter) for f in fractions],
    }
