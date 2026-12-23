"""Live MCUT-to-PhysX multi-target latency benchmark, with raw wall timings.

Geometry and asset readiness only: ideal fixtures, no robot or force-driven
knife. Each pass cuts a row of targets; all other bodies must retain identity.
"""

import argparse
import hashlib
import json
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--output", type=Path, required=True)
parser.add_argument("--shape", choices=("potato", "elongated", "block"), default="potato")
parser.add_argument("--count", type=int, default=50)
parser.add_argument("--targets", type=int, default=5)
parser.add_argument("--cuts", type=int, default=5)
parser.add_argument("--batched-authoring", action="store_true")
parser.add_argument("--workers", type=int, default=1)
parser.add_argument("--template-authoring", action="store_true")
args = parser.parse_args()
if not 1 <= args.targets <= args.count or not 2 <= args.cuts <= 10:
    parser.error("Invalid count/targets/cuts")
if not 1 <= args.workers <= 16:
    parser.error("--workers must be 1–16")
if args.template_authoring and not args.batched_authoring:
    parser.error("--template-authoring requires --batched-authoring")
args.output.mkdir(parents=True, exist_ok=False)
from isaacsim import SimulationApp

app = SimulationApp({"headless": True, "fast_shutdown": True})
import numpy as np
from omni.physics import tensors
from pxr import Gf, UsdGeom
from scipy.spatial import ConvexHull

from cooking.cutting.geometry import Mesh, ellipsoid
from cooking.fastcut.batch_state import BatchBodyState
from cooking.fastcut.registry import Piece
from cooking.fastcut.scene import Scene


def stats(values):
    return {
        "samples": len(values),
        "median_ms": float(np.median(values)),
        "p95_ms": float(np.percentile(values, 95)),
        "max_ms": float(max(values)),
    }


code = 1
try:
    scene = Scene(args.output, render=False, physics_threads=0, fabric=True)
    scene.stage.RemovePrim("/World/Food0")
    scene.parts.clear()
    scene.registry.pieces.clear()
    scene.centres.clear()
    scene.batch = None
    if args.shape == "block":
        from itertools import product

        vertices = np.array(list(product((-0.04, 0.04), (-0.025, 0.025), (0.0, 0.05))))
        hull = ConvexHull(vertices)
        faces = hull.simplices.copy()
        p = vertices[faces]
        reverse = (
            np.einsum("ij,ij->i", np.cross(p[:, 1] - p[:, 0], p[:, 2] - p[:, 0]), hull.equations[:, :3])
            < 0
        )
        faces[reverse] = faces[reverse, ::-1]
        source = Mesh(vertices, faces.astype(np.uint32), np.zeros(len(faces), dtype=np.int32))
    else:
        source = ellipsoid(
            radii=(0.06, 0.032, 0.026) if args.shape == "potato" else (0.09, 0.023, 0.025),
            centre=(0, 0, 0.026),
            rings=16,
            segments=32,
        )
    columns = max(args.targets, 10)
    for i in range(args.count):
        shift = np.array(
            [(i % columns) * 0.22, 0 if i < args.targets else 0.2 + (i // columns) * 0.12, 0.002]
        )
        mesh = Mesh(source.vertices + shift, source.triangles.copy(), source.materials.copy())
        name = f"/World/Food{i}"
        piece = Piece(name, mesh)
        scene.registry.pieces[name] = piece
        scene.parts[name] = mesh
        scene.author(name, mesh)
    scene.registry.counter = args.count
    scene.registry.initial_volume = sum(p.properties["volume"] for p in scene.registry.pieces.values())
    for op in UsdGeom.Xformable(scene.stage.GetPrimAtPath("/World/Board")).GetOrderedXformOps():
        if op.GetOpType() == UsdGeom.XformOp.TypeScale:
            op.Set(Gf.Vec3f(200, 200, 0.024))
    scene.reset()
    scene.stage.RemovePrim("/World/Knife")
    scene.active = {f"/World/Food{i}" for i in range(args.targets)}

    def simulation_factory():
        sim = tensors.create_simulation_view("numpy")
        sim.set_subspace_roots("/")
        return sim

    reader = BatchBodyState(simulation_factory, "/World/Food*")
    for name in list(scene.registry.pieces):
        if name not in scene.active:
            scene.release(name, 0.0)
    for _ in range(20):
        scene.world.step(render=False)
    # Mesh archival is intentionally outside the measured hot path.
    pending = {}
    scene.mesh_writer.save = lambda piece: pending.setdefault(piece.name, piece)
    rows = []
    body_times = []
    scalar_times = []
    physics_times = []
    checks = []
    from concurrent.futures import ThreadPoolExecutor

    executor = ThreadPoolExecutor(max_workers=args.workers)
    list(executor.map(lambda _: None, range(args.workers)))
    for cut, offset in enumerate(np.linspace(-0.016, 0.016, args.cuts), 1):
        batch = reader.read(scene.registry.pieces)
        for name, (pose, velocity) in batch.items():
            p = scene.registry.pieces[name]
            p.position = pose[:3].copy()
            from cooking.fastcut.scene import rotation

            p.rotation = rotation(pose[3:])
        begin = time.perf_counter()
        candidates = [
            name
            for name in scene.registry.query([0, 1, 0], offset, bottom=-0.01, top=0.15, half_width=100.0)
            if name in scene.active
        ]
        selected_at = time.perf_counter()
        if len(candidates) != args.targets:
            raise RuntimeError(f"Unexpected candidate count {len(candidates)}")
        untouched = set(scene.registry.pieces) - set(candidates)
        handles = {name: scene.body(name)["handle"] for name in untouched}
        original_prims = {name: scene.stage.GetPrimAtPath(name) for name in untouched}
        author_before = scene.metrics["author_s"]
        kernel_before = scene.registry.stats["kernel_s"]
        geometry_before = scene.metrics["geometry_s"]
        build_before = scene.metrics["collider_builds"]
        # Each target has its own finite cutter centre along the wide row.
        created = []
        new_meshes = {}
        new_released = []
        cut_begin = time.perf_counter()
        batch_results = None
        if args.workers > 1:
            start = time.perf_counter()
            batch_results = scene.registry.cut_many(
                [
                    {
                        "name": name,
                        "normal": [0, 1, 0],
                        "offset": offset,
                        "bottom": -0.01,
                        "top": 0.15,
                        "half_width": 0.11,
                        "tangent_centre": float(
                            scene.registry.pieces[name].position @ np.array([-1.0, 0.0, 0.0])
                        ),
                    }
                    for name in candidates
                ],
                executor,
                cut_id=cut,
            )
            scene.metrics["geometry_s"] += time.perf_counter() - start
        for target_index, name in enumerate(candidates):
            start = time.perf_counter()
            if batch_results is None:
                piece = scene.registry.pieces[name]
                result = scene.registry.cut(
                    name,
                    [0, 1, 0],
                    offset,
                    bottom=-0.01,
                    top=0.15,
                    half_width=0.11,
                    tangent_centre=float(piece.position @ np.array([-1.0, 0.0, 0.0])),
                    cut_id=cut,
                )
                scene.metrics["geometry_s"] += time.perf_counter() - start
            else:
                result = batch_results[target_index]
            if not result["complete"]:
                raise RuntimeError("Expected a full split")
            if not args.batched_authoring:
                scene.stage.RemovePrim(name)
            scene.parts.pop(name)
            scene.centres.pop(name)
            scene.handles.pop(name, None)
            scene.released.discard(name)
            scene.active.discard(name)
            for child in result["children"]:
                p = scene.registry.pieces[child]
                scene.parts[child] = p.mesh
                if not args.batched_authoring:
                    scene.author(child, p.mesh)
                new_meshes[child] = p.mesh
                pending[child] = p
                created.append(child)
            kept = max(result["children"], key=lambda child: scene.registry.pieces[child].position[1])
            scene.active.add(kept)
            for child in result["children"]:
                if child != kept:
                    new_released.append(child)
                    if not args.batched_authoring:
                        scene.release(child, cut * scene.dt)
        if args.batched_authoring:
            scene.install_fragment_batch(
                candidates, new_meshes, new_released, template=args.template_authoring
            )
        submitted = time.perf_counter()
        reader.invalidate()
        scene.world.step(render=False)
        all_states = reader.read(scene.registry.pieces)
        ready = time.perf_counter()
        native_masses = np.asarray(reader.view.get_masses()).reshape(-1)
        mass_error = max(
            abs(native_masses[i] - scene.registry.pieces[name].properties["mass"])
            for i, name in enumerate(reader.view.prim_paths)
        )
        assert mass_error < 1e-6
        unchanged = all(
            scene.body(name)["handle"] == handle
            and scene.stage.GetPrimAtPath(name) == original_prims[name]
            for name, handle in handles.items()
        )
        checks.append(
            unchanged
            and len(all_states) == args.count + args.targets * cut
            and all(name in all_states for name in created)
        )
        delta_builds = scene.metrics["collider_builds"] - build_before
        assert delta_builds == args.targets * 2
        read_error = velocity_error = 0.0
        for name in list(all_states)[:: max(1, len(all_states) // 12)]:
            direct = scene.body(name)
            pose, velocity = all_states[name]
            read_error = max(read_error, float(np.max(abs(direct["position"] - pose[:3]))))
            velocity_error = max(
                velocity_error,
                float(np.max(abs(np.r_[direct["velocity"], direct["angular_velocity"]] - velocity))),
            )
        assert read_error < 1e-6 and velocity_error < 1e-5
        rows.append(
            {
                "cut": cut,
                "before": len(all_states) - args.targets,
                "after": len(all_states),
                "targets": len(candidates),
                "selection_ms": (selected_at - begin) * 1000,
                "kernel_ms": (scene.registry.stats["kernel_s"] - kernel_before) * 1000,
                "geometry_checks_ms": (scene.metrics["geometry_s"] - geometry_before) * 1000,
                "author_ms": (scene.metrics["author_s"] - author_before) * 1000,
                "next_physics_step_and_batch_ms": (ready - submitted) * 1000,
                "cut_to_native_ready_ms": (ready - cut_begin) * 1000,
                "new_colliders": delta_builds,
                "untouched_bodies": len(untouched),
                "untouched_identity_preserved": unchanged,
                "max_batch_position_error_m": read_error,
                "max_batch_velocity_error": velocity_error,
            }
        )
        rows[-1]["max_native_mass_error_kg"] = float(mass_error)
        for _ in range(30):
            start = time.perf_counter()
            scene.world.step(render=False)
            physics_times.append((time.perf_counter() - start) * 1000)
            start = time.perf_counter()
            reader.read(scene.registry.pieces)
            body_times.append((time.perf_counter() - start) * 1000)
        for _ in range(5):
            start = time.perf_counter()
            for name in scene.registry.pieces:
                scene.body(name)
            scalar_times.append((time.perf_counter() - start) * 1000)
        print(
            "UPDATE_BENCHMARK",
            args.shape,
            args.count,
            args.targets,
            cut,
            rows[-1]["cut_to_native_ready_ms"],
            flush=True,
        )
    geometry = scene.registry.validate()
    summary = {
        "success": all(checks)
        and geometry["closed"]
        and geometry["positive_inertia"]
        and geometry["volume_error"] < 1e-6,
        "batched_authoring": args.batched_authoring,
        "workers": args.workers,
        "template_authoring": args.template_authoring,
        "shape": args.shape,
        "initial_bodies": args.count,
        "targets_per_cut": args.targets,
        "final_bodies": len(scene.registry.pieces),
        "split_latency": stats([r["cut_to_native_ready_ms"] for r in rows]),
        "batch_state_read": stats(body_times),
        "scalar_state_read": stats(scalar_times),
        "physics_step": stats(physics_times),
        "geometry": geometry,
        "rows": rows,
        "scope": "Native CPU PhysX / MCUT asset update stress test; ideal held targets, released dynamic fragments; no robot, no knife force, no rendering",
        "note": "P95 is descriptive only, not a production tail-latency guarantee. With workers>1 kernel_ms includes parallel closedness and inertia preparation.",
        "batch_rebuilds": reader.rebuilds,
        "source_sha256": hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
    }
    (args.output / "report.json").write_text(json.dumps(summary, indent=2) + "\n")
    (args.output / "raw_times.json").write_text(
        json.dumps({"batch_ms": body_times, "scalar_ms": scalar_times, "physics_ms": physics_times})
        + "\n"
    )
    print("UPDATE_RESULT", json.dumps(summary), flush=True)
    code = 0 if summary["success"] else 1
except Exception as error:  # noqa: BLE001 - record SDK errors before shutdown
    import traceback

    traceback.print_exc()
    (args.output / "error.json").write_text(
        json.dumps({"error": str(error), "traceback": traceback.format_exc()}, indent=2) + "\n"
    )
finally:
    app.close()
raise SystemExit(code)
