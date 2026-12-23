"""Native scene with separate visual/collision meshes and batched state reads."""

import time
from pathlib import Path

import numpy as np
from pxr import Gf, PhysxSchema, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade, Vt

from cooking.cutting.geometry import mass_properties
from cooking.fastcut.base import Scene as BaseScene
from cooking.fastcut.base import quaternion, rotation
from cooking.fastcut.registry import IncrementalMeshes, Registry


class Scene(BaseScene):
    def __init__(
        self, output, knife_mass=0.2, render=True, collider="convex", physics_threads=0, fabric=True
    ):
        if physics_threads is not None:
            import carb
            import omni.physx.bindings._physx as pxb

            carb.settings.get_settings().set(pxb.SETTING_NUM_THREADS, physics_threads)
        self.collider = collider
        self.handles = {}
        self.batch = None
        self.batch_owner = None
        self.metrics = {
            "collider_builds": 0,
            "visual_updates": 0,
            "geometry_s": 0.0,
            "author_s": 0.0,
            "batch_reads": 0,
            "scalar_reads": 0,
            "physics_s": 0.0,
            "render_s": 0.0,
            "image_write_s": 0.0,
        }
        self.mesh_writer = IncrementalMeshes(Path(output) / "meshes")
        super().__init__(output, knife_mass, render)
        if fabric:
            self.world.get_physics_context().enable_fabric(True)
        if self.camera:
            position = np.array([0.24, -0.30, 0.27])
            target = np.array([0, 0, 0.035])
            q = (
                Gf.Matrix4d()
                .SetLookAt(Gf.Vec3d(*position), Gf.Vec3d(*target), Gf.Vec3d(0, 0, 1))
                .GetInverse()
                .ExtractRotationQuat()
            )
            self.camera.set_world_pose(
                position, np.r_[q.GetReal(), np.array(q.GetImaginary())], camera_axes="usd"
            )
        self.registry = Registry(self.initial)
        self.active = set(self.registry.pieces)
        self.mesh_writer.save(self.registry.pieces["/World/Food0"])

    def reset(self):
        super().reset()
        if self.camera:
            self.camera.set_resolution((960, 600))
            for _ in range(3):
                self.world.render()

    def box(self, path, p, size, material):
        super().box(path, p, size, material)
        api = PhysxSchema.PhysxCollisionAPI.Apply(self.stage.GetPrimAtPath(path))
        api.CreateContactOffsetAttr(0.0001)
        api.CreateRestOffsetAttr(0.0)

    def _visual(self, path, mesh, local):
        shape = UsdGeom.Mesh.Define(self.stage, path + "/Surface")
        faces = mesh.triangles.astype(np.int32)
        shape.CreatePointsAttr(Vt.Vec3fArray(local.tolist()))
        shape.CreateFaceVertexCountsAttr(Vt.IntArray([3] * len(faces)))
        shape.CreateFaceVertexIndicesAttr(Vt.IntArray(faces.ravel().tolist()))
        shape.CreateSubdivisionSchemeAttr("none")
        normals = np.cross(
            local[faces[:, 1]] - local[faces[:, 0]], local[faces[:, 2]] - local[faces[:, 0]]
        )
        face_normals = normals / np.maximum(np.linalg.norm(normals, axis=1, keepdims=True), 1e-15)
        smooth = np.zeros_like(local)
        for j in range(3):
            np.add.at(smooth, faces[:, j], normals * (mesh.materials == 0)[:, None])
        smooth /= np.maximum(np.linalg.norm(smooth, axis=1, keepdims=True), 1e-15)
        corners = smooth[faces]
        corners[mesh.materials > 0] = face_normals[mesh.materials > 0, None, :]
        shape.CreateNormalsAttr(Vt.Vec3fArray(corners.reshape(-1, 3).tolist()))
        shape.SetNormalsInterpolation("faceVarying")
        for i, selected in enumerate((mesh.materials == 0, mesh.materials > 0)):
            subset = UsdGeom.Subset.CreateGeomSubset(
                shape,
                "material" + str(i),
                "face",
                Vt.IntArray(np.flatnonzero(selected).tolist()),
                "materialBind",
            )
            UsdShade.MaterialBindingAPI.Apply(subset.GetPrim()).Bind(self.materials[i])
        self.metrics["visual_updates"] += 1

    def author(self, path, mesh, update=False):
        """An incision updates only the render mesh; the convex envelope is unchanged."""
        started = time.perf_counter()
        if update:
            piece = self.registry.pieces[path]
            self._visual(path, mesh, (mesh.vertices - piece.position) @ piece.rotation)
            return
        prop = mass_properties(mesh)
        centre = prop["centre"]
        self.centres[path] = centre
        self.root(path, centre, np.eye(3), True, prop["mass"], prop["inertia"])
        PhysxSchema.PhysxRigidBodyAPI(
            self.stage.GetPrimAtPath(path)
        ).GetSolverPositionIterationCountAttr().Set(8)
        self._visual(path, mesh, mesh.vertices - centre)
        collider = UsdGeom.Mesh.Define(self.stage, path + "/Collider")
        collider.CreatePointsAttr(Vt.Vec3fArray((mesh.vertices - centre).tolist()))
        collider.CreateFaceVertexCountsAttr(Vt.IntArray([3] * len(mesh.triangles)))
        collider.CreateFaceVertexIndicesAttr(
            Vt.IntArray(mesh.triangles.astype(np.int32).ravel().tolist())
        )
        collider.CreateVisibilityAttr("invisible")
        UsdPhysics.CollisionAPI.Apply(collider.GetPrim())
        UsdPhysics.MeshCollisionAPI.Apply(collider.GetPrim()).CreateApproximationAttr(
            "boundingCube" if self.collider == "box" else "convexHull"
        )
        api = PhysxSchema.PhysxCollisionAPI.Apply(collider.GetPrim())
        thickness = float(np.ptp(mesh.vertices, axis=0).min())
        api.CreateContactOffsetAttr(max(5e-6, min(0.0003, thickness * 0.05)))
        api.CreateRestOffsetAttr(0.0)
        UsdPhysics.FilteredPairsAPI.Apply(collider.GetPrim()).CreateFilteredPairsRel().AddTarget(
            "/World/Knife/Shape"
        )
        UsdShade.MaterialBindingAPI.Apply(collider.GetPrim()).Bind(
            self.contact, UsdShade.Tokens.weakerThanDescendants, "physics"
        )
        self.metrics["collider_builds"] += 1
        self.metrics["author_s"] += time.perf_counter() - started
        self.batch = None

    def install_fragment_batch(self, removed, created, released, template=False):
        """Build complete USD specs off-stage, then submit one live change block.

        No USD queries run while the live layer is inside its change block.
        Geometry, mass, collision approximation and materials match author().
        """
        live = self.stage
        staging = Usd.Stage.CreateInMemory()
        try:
            self.stage = staging
            if template:
                self._template_fragments(staging, created, released)
            else:
                for name, mesh in created.items():
                    self.author(name, mesh)
                    if name in released:
                        UsdPhysics.RigidBodyAPI(
                            staging.GetPrimAtPath(name)
                        ).GetKinematicEnabledAttr().Set(False)
                        UsdPhysics.FilteredPairsAPI(
                            staging.GetPrimAtPath(name + "/Collider")
                        ).GetFilteredPairsRel().RemoveTarget("/World/Knife/Shape")
        finally:
            self.stage = live
        layer = live.GetEditTarget().GetLayer()
        with Sdf.ChangeBlock():
            for name in removed:
                spec = layer.GetPrimAtPath(name)
                if spec is not None:
                    del spec.nameParent.nameChildren[spec.name]
            for name in created:
                if not Sdf.CopySpec(staging.GetRootLayer(), name, layer, name):
                    raise RuntimeError("Failed to install fragment " + name)
        self.released.difference_update(removed)
        self.released.update(released)
        self.batch = None

    def _template_fragments(self, staging, created, released):
        from cooking.fastcut.appearance import food_normals

        first = next(iter(created))
        self.author(first, created[first])
        started = time.perf_counter()
        layer = staging.GetRootLayer()
        with Sdf.ChangeBlock():
            for name, mesh in created.items():
                if name != first and not Sdf.CopySpec(layer, first, layer, name):
                    raise RuntimeError("Failed to copy child template")
                piece = self.registry.pieces.get(name)
                prop = (
                    piece.properties
                    if piece is not None and piece.mesh is mesh
                    else mass_properties(mesh)
                )
                centre = prop["centre"]
                self.centres[name] = centre
                local = np.asarray(mesh.vertices - centre, dtype=np.float32)
                faces = mesh.triangles.astype(np.int32)
                values, axes = np.linalg.eigh(prop["inertia"])
                if np.linalg.det(axes) < 0:
                    axes[:, 0] *= -1
                q = quaternion(axes)
                attrs = {
                    "xformOp:translate": Gf.Vec3d(*centre.tolist()),
                    "physics:mass": float(prop["mass"]),
                    "physics:diagonalInertia": Gf.Vec3f(*values.tolist()),
                    "physics:principalAxes": Gf.Quatf(q.GetReal(), Gf.Vec3f(*q.GetImaginary())),
                    "physics:kinematicEnabled": name not in released,
                }
                for key, value in attrs.items():
                    layer.GetAttributeAtPath(name + "." + key).default = value
                for child in ("Surface", "Collider"):
                    prefix = name + "/" + child + "."
                    layer.GetAttributeAtPath(prefix + "points").default = Vt.Vec3fArray.FromNumpy(local)
                    layer.GetAttributeAtPath(
                        prefix + "faceVertexCounts"
                    ).default = Vt.IntArray.FromNumpy(np.full(len(faces), 3, dtype=np.int32))
                    layer.GetAttributeAtPath(
                        prefix + "faceVertexIndices"
                    ).default = Vt.IntArray.FromNumpy(faces.ravel())
                normals = food_normals(mesh.vertices - centre, mesh.triangles, mesh.materials).astype(
                    np.float32
                )
                layer.GetAttributeAtPath(name + "/Surface.normals").default = Vt.Vec3fArray.FromNumpy(
                    normals
                )
                for i, selected in enumerate((mesh.materials == 0, mesh.materials > 0)):
                    layer.GetAttributeAtPath(
                        name + f"/Surface/material{i}.indices"
                    ).default = Vt.IntArray.FromNumpy(np.flatnonzero(selected).astype(np.int32))
                thickness = float(np.ptp(mesh.vertices, axis=0).min())
                layer.GetAttributeAtPath(name + "/Collider.physxCollision:contactOffset").default = max(
                    5e-6, min(0.0003, thickness * 0.05)
                )
                layer.GetRelationshipAtPath(
                    name + "/Collider.physics:filteredPairs"
                ).targetPathList.explicitItems = (
                    [] if name in released else [Sdf.Path("/World/Knife/Shape")]
                )
        self.metrics["author_s"] += time.perf_counter() - started
        self.metrics["visual_updates"] += len(created) - 1
        self.metrics["collider_builds"] += len(created) - 1

    def body(self, path):
        handle = self.handles.get(path)
        if not handle:
            handle = self.dc.get_rigid_body(path)
            if not handle:
                return None
            self.handles[path] = handle
        p = self.dc.get_rigid_body_pose(handle)
        v = self.dc.get_rigid_body_linear_velocity(handle)
        w = self.dc.get_rigid_body_angular_velocity(handle)
        q = np.array([p.r.x, p.r.y, p.r.z, p.r.w])
        self.metrics["scalar_reads"] += 1
        return {
            "handle": handle,
            "position": np.array([p.p.x, p.p.y, p.p.z]),
            "quaternion": q,
            "rotation": rotation(q),
            "velocity": np.array([v.x, v.y, v.z]),
            "angular_velocity": np.array([w.x, w.y, w.z]),
        }

    def poses(self):
        from omni.physics import tensors

        if self.batch is None:
            self.batch_owner = tensors.create_simulation_view("numpy")
            self.batch_owner.set_subspace_roots("/")
            self.batch = self.batch_owner.create_rigid_body_view("/World/Food*")
        transforms = np.array(self.batch.get_transforms(), copy=True)
        self.metrics["batch_reads"] += 1
        return dict(zip(self.batch.prim_paths, transforms))

    def sync_registry(self):
        for name, pose in self.poses().items():
            if name in self.registry.pieces:
                p = self.registry.pieces[name]
                p.position = pose[:3].copy()
                p.rotation = rotation(pose[3:])

    def release(self, name, now, cut=None):
        if name in self.released:
            return
        UsdPhysics.RigidBodyAPI(self.stage.GetPrimAtPath(name)).GetKinematicEnabledAttr().Set(False)
        UsdPhysics.FilteredPairsAPI(
            self.stage.GetPrimAtPath(name + "/Collider")
        ).GetFilteredPairsRel().RemoveTarget("/World/Knife/Shape")
        self.released.add(name)
        self.events.append({"type": "SLICE_RELEASE", "time_s": now, "piece": name, "cut": cut})

    def split_targets(self, requests, now, cut, executor):
        """Parallel geometry with one batched USD commit; no unhit body mutation."""
        if any(request["name"] in self.released for request in requests):
            raise RuntimeError("Reclamp dynamic targets before cutting")
        started = time.perf_counter()
        results = self.registry.cut_many(requests, executor, cut_id=cut)
        self.metrics["geometry_s"] += time.perf_counter() - started
        removed = []
        created = {}
        released = []
        pending_events = []
        for request, result in zip(requests, results):
            name = request["name"]
            if not result["complete"]:
                if result["changed_visual"]:
                    self.author(name, self.registry.pieces[name].visual, True)
                continue
            removed.append(name)
            self.parts.pop(name)
            self.centres.pop(name)
            self.handles.pop(name, None)
            self.active.discard(name)
            for child in result["children"]:
                mesh = self.registry.pieces[child].mesh
                created[child] = mesh
                self.parts[child] = mesh
                if not hasattr(self, "deferred_meshes"):
                    self.deferred_meshes = {}
                self.deferred_meshes[child] = self.registry.pieces[child]
            held = max(
                result["children"], key=lambda child: self.registry.pieces[child].properties["volume"]
            )
            free = next(child for child in result["children"] if child != held)
            self.active.add(held)
            released.append(free)
            pending_events.extend(
                [
                    {"type": "SLICE_RELEASE", "time_s": now, "piece": free, "cut": cut},
                    dict(
                        type="TARGET_SPLIT",
                        time_s=now,
                        cut=cut,
                        source=name,
                        held=held,
                        released=free,
                        normal=np.asarray(request["normal"]).tolist(),
                        offset_m=request["offset"],
                        **{k: v for k, v in result.items() if k not in ("source", "cut")},
                    ),
                ]
            )
        if created:
            self.install_fragment_batch(removed, created, released, template=True)
        self.events.extend(pending_events)
        return results

    def release_all(self, now):
        for name in self.registry.pieces:
            self.release(name, now)
        self.active.clear()
        self.events.append({"type": "ALL_FIXTURES_RELEASED", "time_s": now})

    def save_meshes(self):
        # Birth meshes were already exported exactly once. Final membership and
        # the latest finite incisions are separate from immutable geometry.
        if not hasattr(self, "registry"):
            return
        for piece in getattr(self, "deferred_meshes", {}).values():
            self.mesh_writer.save(piece)
        if hasattr(self, "deferred_meshes"):
            self.deferred_meshes.clear()
        import json

        (self.out / "active_pieces.json").write_text(
            json.dumps(list(self.registry.pieces), indent=2) + "\n"
        )
        visual_dir = self.out / "incisions"
        visual_dir.mkdir(exist_ok=True)
        for name, p in self.registry.pieces.items():
            self.mesh_writer.save(p)
            if p.visual is not p.mesh:
                np.savez_compressed(
                    visual_dir / (name.split("/")[-1] + ".npz"),
                    vertices=p.visual.vertices,
                    triangles=p.visual.triangles,
                    materials=p.visual.materials,
                )
