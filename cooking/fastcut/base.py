"""Native adapter. Import only after creating Isaac SimulationApp."""

from pathlib import Path

import numpy as np
from isaacsim.core.api import World
from isaacsim.sensors.camera import Camera
from omni.isaac.dynamic_control import _dynamic_control
from pxr import Gf, PhysxSchema, Sdf, UsdGeom, UsdLux, UsdPhysics, UsdShade

from cooking.cutting.geometry import (
    MCut,
    ellipsoid,
)


def rotation(q):
    x, y, z, w = np.asarray(q) / np.linalg.norm(q)
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )


def quaternion(matrix):
    return Gf.Matrix3d(*matrix.T.ravel().tolist()).ExtractRotation().GetQuat()


class Scene:
    def __init__(self, output, knife_mass, render):
        self.out = Path(output)
        self.render = render
        self.dt = 1 / 240
        self.world = World(physics_dt=self.dt, rendering_dt=self.dt, stage_units_in_meters=1.0)
        self.world.get_physics_context().set_solver_type("TGS")
        self.stage = self.world.stage
        self.dc = _dynamic_control.acquire_dynamic_control_interface()
        self.parts = {}
        self.visual_meshes = {}
        self.centres = {}
        self.held = "/World/Food0"
        self.counter = 0
        self.events = []
        self.released = set()
        self.contact = UsdShade.Material.Define(self.stage, "/World/Looks/Contact")
        contact = UsdPhysics.MaterialAPI.Apply(self.contact.GetPrim())
        contact.CreateStaticFrictionAttr(0.45)
        contact.CreateDynamicFrictionAttr(0.35)
        contact.CreateRestitutionAttr(0.0)
        self.materials = [
            self.material("Skin", (0.42, 0.25, 0.105)),
            self.material("Flesh1", (0.9, 0.78, 0.46)),
            self.material("Flesh2", (0.9, 0.78, 0.46)),
        ]
        steel = self.material("Steel", (0.65, 0.69, 0.73), 0.8, 0.24)
        self.box(
            "/World/Board",
            [0, 0, -0.012],
            [0.36, 0.25, 0.024],
            self.material("Wood", (0.24, 0.12, 0.045)),
        )
        self.box(
            "/World/Ground", [0, 0, -0.033], [3, 3, 0.018], self.material("Ground", (0.13, 0.16, 0.18))
        )
        size = np.array([0.0008, 0.16, 0.08])
        inertia = np.diag(knife_mass / 12 * (np.sum(size**2) - size**2))
        self.root("/World/Knife", [0, 0, 0.5], np.eye(3), False, knife_mass, inertia)
        shape = UsdGeom.Cube.Define(self.stage, "/World/Knife/Shape")
        shape.CreateSizeAttr(1.0)
        UsdGeom.Xformable(shape).AddScaleOp().Set(Gf.Vec3f(*size.tolist()))
        UsdPhysics.CollisionAPI.Apply(shape.GetPrim())
        UsdShade.MaterialBindingAPI.Apply(shape.GetPrim()).Bind(steel)
        PhysxSchema.PhysxCollisionAPI.Apply(shape.GetPrim()).CreateContactOffsetAttr(0.0003)
        PhysxSchema.PhysxRigidBodyAPI(self.stage.GetPrimAtPath("/World/Knife")).CreateDisableGravityAttr(
            True
        )
        pair = UsdPhysics.FilteredPairsAPI.Apply(
            self.stage.GetPrimAtPath("/World/Knife")
        ).CreateFilteredPairsRel()
        pair.AddTarget("/World/Board")
        self.initial = ellipsoid()
        self.parts[self.held] = self.initial
        self.author(self.held, self.initial)
        dome = UsdLux.DomeLight.Define(self.stage, "/World/Dome")
        dome.CreateIntensityAttr(500.0)
        light = UsdLux.DistantLight.Define(self.stage, "/World/Sun")
        light.CreateIntensityAttr(1800.0)
        UsdGeom.Xformable(light).AddRotateXYZOp().Set(Gf.Vec3f(300, 0, 30))
        self.camera = None
        if render:
            p = np.array([0.20, -0.24, 0.20])
            target = np.array([0, 0, 0.025])
            q = (
                Gf.Matrix4d()
                .SetLookAt(Gf.Vec3d(*p), Gf.Vec3d(*target), Gf.Vec3d(0, 0, 1))
                .GetInverse()
                .ExtractRotationQuat()
            )
            q = np.r_[q.GetReal(), np.asarray(q.GetImaginary())]
            self.camera = Camera(
                "/World/Camera", position=p, orientation=q, frequency=30, resolution=(1280, 800)
            )
            self.camera.set_world_pose(p, q, camera_axes="usd")
        self.cutter = MCut()
        self.frames = 0

    def material(self, name, color, metallic=0.0, roughness=0.5):
        mat = UsdShade.Material.Define(self.stage, "/World/Looks/" + name)
        shader = UsdShade.Shader.Define(self.stage, str(mat.GetPath()) + "/Shader")
        shader.CreateIdAttr("UsdPreviewSurface")
        shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color))
        shader.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(metallic)
        shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(roughness)
        mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
        return mat

    def pose(self, prim, p, r):
        xf = UsdGeom.Xformable(prim)
        xf.AddTranslateOp().Set(Gf.Vec3d(*np.asarray(p).tolist()))
        xf.AddOrientOp(precision=UsdGeom.XformOp.PrecisionDouble).Set(quaternion(r))

    def root(self, path, p, r, kinematic=True, mass=None, inertia=None):
        prim = UsdGeom.Xform.Define(self.stage, path).GetPrim()
        self.pose(prim, p, r)
        UsdPhysics.RigidBodyAPI.Apply(prim).CreateKinematicEnabledAttr(kinematic)
        api = PhysxSchema.PhysxRigidBodyAPI.Apply(prim)
        api.CreateLinearDampingAttr(0.0)
        api.CreateAngularDampingAttr(0.0)
        api.CreateMaxDepenetrationVelocityAttr(0.2)
        api.CreateSolverPositionIterationCountAttr(32)
        api.CreateSolverVelocityIterationCountAttr(4)
        if mass is not None:
            m = UsdPhysics.MassAPI.Apply(prim)
            m.CreateMassAttr(float(mass))
            m.CreateCenterOfMassAttr(Gf.Vec3f(0, 0, 0))
            values, axes = np.linalg.eigh(inertia)
            if np.linalg.det(axes) < 0:
                axes[:, 0] *= -1
            m.CreateDiagonalInertiaAttr(Gf.Vec3f(*values.tolist()))
            q = quaternion(axes)
            m.CreatePrincipalAxesAttr(Gf.Quatf(q.GetReal(), Gf.Vec3f(*q.GetImaginary())))
        UsdShade.MaterialBindingAPI.Apply(prim).Bind(
            self.contact, UsdShade.Tokens.weakerThanDescendants, "physics"
        )
        return prim

    def box(self, path, p, size, material):
        prim = UsdGeom.Cube.Define(self.stage, path)
        prim.CreateSizeAttr(1.0)
        xf = UsdGeom.Xformable(prim)
        xf.AddTranslateOp().Set(Gf.Vec3d(*p))
        xf.AddScaleOp().Set(Gf.Vec3f(*size))
        UsdPhysics.CollisionAPI.Apply(prim.GetPrim())
        UsdShade.MaterialBindingAPI.Apply(prim.GetPrim()).Bind(material)
        UsdShade.MaterialBindingAPI.Apply(prim.GetPrim()).Bind(
            self.contact, UsdShade.Tokens.weakerThanDescendants, "physics"
        )

    def reset(self):
        self.world.reset()
        if self.camera:
            self.camera.initialize()
            self.camera.set_focal_length(3.0)
            self.camera.set_clipping_range(0.001, 10.0)
        for _ in range(35):
            self.world.step(render=False)
            if self.render:
                self.world.render()
        PhysxSchema.PhysxRigidBodyAPI(
            self.stage.GetPrimAtPath("/World/Knife")
        ).GetDisableGravityAttr().Set(False)
        np.savez_compressed(
            self.out / "initial_mesh.npz",
            vertices=self.initial.vertices,
            triangles=self.initial.triangles,
            materials=self.initial.materials,
        )
