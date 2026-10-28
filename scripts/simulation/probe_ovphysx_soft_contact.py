#!/usr/bin/env python3
"""Headless native PhysX soft-contact probe, separate from Isaac Sim/Kit.

Uses ovphysx 0.6.4 (Isaac Lab 3.0's pinned optional backend). The tool is a
force-driven rigid proxy, not a Wuji hand or Tianji arm. No cutting model or
material anchors are added. Records whether plain FEM changes topology.
"""
import argparse
from itertools import permutations, product
import json
from pathlib import Path
import time

import numpy as np
import ovphysx
import ovstage
from ovphysx import PhysX, PhysXConfig
from ovphysx.types import TensorType
from pxr import Plug, Usd, UsdGeom, UsdPhysics, UsdShade, Gf, Vt, Sdf


def build_scene(path, kind):
    Plug.Registry().RegisterPlugins([str(p) for p in ovphysx.codeless_schema_paths()])
    stage = Usd.Stage.CreateNew(str(path))
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.y)
    UsdGeom.SetStageMetersPerUnit(stage, 1.)
    UsdGeom.Xform.Define(stage, '/World')
    stage.SetDefaultPrim(stage.GetPrimAtPath('/World'))
    scene = UsdPhysics.Scene.Define(stage, '/World/PhysicsScene')
    scene.CreateGravityDirectionAttr(Gf.Vec3f(0., -1., 0.))
    scene.CreateGravityMagnitudeAttr(9.81)
    scene.GetPrim().ApplyAPI('PhysxSceneAPI')
    scene.GetPrim().CreateAttribute('physxScene:enableGPUDynamics', Sdf.ValueTypeNames.Bool).Set(True)
    scene.GetPrim().CreateAttribute('physxScene:broadphaseType', Sdf.ValueTypeNames.Token).Set('GPU')
    scene.GetPrim().CreateAttribute('physxScene:timeStepsPerSecond', Sdf.ValueTypeNames.UInt).Set(500)
    board = UsdGeom.Cube.Define(stage, '/World/Board')
    board.CreateSizeAttr(1.)
    board.AddScaleOp().Set(Gf.Vec3f(.20, .01, .14))
    board.AddTranslateOp().Set(Gf.Vec3d(0., -.005, 0.))
    # Set translate before scale so the static board top is exactly y=0.
    board.SetXformOpOrder(list(reversed(board.GetOrderedXformOps())))
    UsdPhysics.CollisionAPI.Apply(board.GetPrim())
    points = np.array(list(product(np.linspace(-.04, .04, 9),
                                   np.linspace(.001, .041, 5),
                                   np.linspace(-.02, .02, 5))))
    def node(v):
        return int(np.ravel_multi_index(v, (9, 5, 5)))
    tets = []
    for cell in product(range(8), range(4), range(4)):
        for perm in permutations(range(3)):
            vertex = np.array(cell)
            ids = [node(vertex)]
            for axis in perm:
                vertex = vertex.copy(); vertex[axis] += 1; ids.append(node(vertex))
            if np.linalg.det((points[ids[1:]]-points[ids[0]]).T) < 0:
                ids[1], ids[2] = ids[2], ids[1]
            tets.append(ids)
    tet = UsdGeom.TetMesh.Define(stage, '/World/Food')
    tet.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(points.astype(np.float32)))
    tet.CreateTetVertexIndicesAttr(Vt.Vec4iArray.FromNumpy(np.array(tets, dtype=np.int32)))
    tet.CreateSurfaceFaceVertexIndicesAttr(UsdGeom.TetMesh.ComputeSurfaceFaces(tet))
    prim = tet.GetPrim()
    for api in ('OmniPhysicsDeformableBodyAPI', 'OmniPhysicsVolumeDeformableSimAPI',
                'PhysxBaseDeformableBodyAPI', 'PhysxCollisionAPI'):
        assert prim.ApplyAPI(api), api
    prim.GetAttribute('omniphysics:restShapePoints').Set(tet.GetPointsAttr().Get())
    prim.GetAttribute('omniphysics:restTetVtxIndices').Set(tet.GetTetVertexIndicesAttr().Get())
    prim.GetAttribute('omniphysics:mass').Set(.14)
    prim.CreateAttribute('physxCollision:contactOffset', Sdf.ValueTypeNames.Float).Set(.0005)
    prim.CreateAttribute('physxCollision:restOffset', Sdf.ValueTypeNames.Float).Set(0.)
    UsdPhysics.CollisionAPI.Apply(prim)
    material = UsdShade.Material.Define(stage, '/World/FoodMaterial')
    mat = material.GetPrim()
    for api in ('OmniPhysicsBaseMaterialAPI', 'OmniPhysicsDeformableMaterialAPI', 'PhysxDeformableMaterialAPI'):
        assert mat.ApplyAPI(api), api
    for key, value in {'omniphysics:youngsModulus': 6000., 'omniphysics:poissonsRatio': .35,
                       'omniphysics:dynamicFriction': .5,
                       'physxDeformableMaterial:elasticityDamping': .05}.items():
        mat.CreateAttribute(key, Sdf.ValueTypeNames.Float).Set(value)
    UsdShade.MaterialBindingAPI.Apply(prim).Bind(material, materialPurpose='physics')
    tool = (UsdGeom.Cube.Define(stage, '/World/Tool') if kind == 'blade'
            else UsdGeom.Sphere.Define(stage, '/World/Tool'))
    start = .09 if kind == 'blade' else .065
    tool.AddTranslateOp().Set(Gf.Vec3d(0., start, 0.))
    if kind == 'blade':
        tool.CreateSizeAttr(1.); tool.AddScaleOp().Set(Gf.Vec3f(.002, .04, .06))
    else:
        tool.CreateRadiusAttr(.01)
    UsdPhysics.CollisionAPI.Apply(tool.GetPrim())
    UsdPhysics.RigidBodyAPI.Apply(tool.GetPrim())
    UsdPhysics.MassAPI.Apply(tool.GetPrim()).CreateMassAttr(.08)
    tool.GetPrim().ApplyAPI('PhysxRigidBodyAPI')
    tool.GetPrim().CreateAttribute('physxRigidBody:linearDamping', Sdf.ValueTypeNames.Float).Set(0.)
    tool.GetPrim().ApplyAPI('PhysxCollisionAPI')
    tool.GetPrim().CreateAttribute('physxCollision:contactOffset', Sdf.ValueTypeNames.Float).Set(.0005)
    tool.GetPrim().CreateAttribute('physxCollision:restOffset', Sdf.ValueTypeNames.Float).Set(0.)
    stage.GetRootLayer().Save()
    return points, np.asarray(tets), start


def run(directory, kind):
    directory.mkdir(parents=True, exist_ok=False)
    reference, tets, start_height = build_scene(directory/'scene.usda', kind)
    ovstage.population.register_usd_schemas([str(ovphysx.codeless_schema_root()),
                                           str(ovphysx.newton_schema_root())])
    solver = PhysX(config=PhysXConfig(num_threads=2,
                     carbonite_overrides={'/physics/suppressReadback': True}))
    stage = None; bindings = []
    dt, duration = .002, 3.
    snapshots, poses, times, commands, reactions = [], [], [], [], []
    started = time.monotonic()
    try:
        stage = ovstage.Stage('soft-contact-probe')
        ovstage.population.open_usd(stage, str((directory/'scene.usda').resolve()), ordinal=1,
                                   domains=ovstage.PopulationDomain.PHYSICS)
        stage.advance_write_floor(ordinal=1).wait()
        solver.attach_ovstage(stage, read_ordinal=1); solver.wait_all(); solver.warmup()
        def bind(pattern, kind):
            value = solver.create_tensor_binding(pattern=pattern, tensor_type=kind)
            bindings.append(value); return value
        food = bind('/World/Food', TensorType.DEFORMABLE_SIM_NODAL_POSITION)
        elements = bind('/World/Food', TensorType.DEFORMABLE_SIM_ELEMENT_INDICES)
        pose = bind('/World/Tool', TensorType.RIGID_BODY_POSE)
        velocity = bind('/World/Tool', TensorType.RIGID_BODY_VELOCITY)
        force = bind('/World/Tool', TensorType.RIGID_BODY_WRENCH)
        assert food.shape == (1, len(reference), 3), ('native soft nodes', food.shape)
        x, body, vel = np.zeros(food.shape, np.float32), np.zeros(pose.shape, np.float32), np.zeros(velocity.shape, np.float32)
        initial_elements = np.zeros(elements.shape, dtype=np.int32); elements.read(initial_elements)
        for step in range(round(duration/dt)):
            if time.monotonic()-started > 90:
                raise TimeoutError('90 second native probe budget exceeded')
            t = step*dt
            pose.read(body); velocity.read(vel)
            down = (.023 if kind == 'blade' else .030) if kind != 'hover' else start_height
            target = np.interp(t, [0., .4, 1.2, 2.0, 2.7, 3.],
                               [start_height, start_height, down, down, start_height, start_height])
            applied_xyz = 500*(np.array([0., target, 0.])-body[0, :3])-8*vel[0, :3]
            applied_xyz[1] += .08*9.81
            applied_xyz *= min(1., 5./max(np.linalg.norm(applied_xyz), 1e-12))
            torque = -.04*np.sign(body[0, 6])*body[0, 3:6]-.002*vel[0, 3:6]
            torque *= min(1., .05/max(np.linalg.norm(torque), 1e-12))
            applied = applied_xyz[1]
            f = np.zeros(force.shape, np.float32)
            f[0, :3] = applied_xyz; f[0, 3:6] = torque; f[0, 6:9] = body[0, :3]
            force.write(f); old_velocity = vel.copy()
            solver.step_sync(dt)
            if step % 10 == 0 or step == round(duration/dt)-1:
                food.read(x); pose.read(body); velocity.read(vel)
                reaction = .08*(vel[0, 1]-old_velocity[0, 1])/dt-applied+.08*9.81
                if not np.isfinite(x).all():
                    raise ValueError('Non-finite native material state')
                snapshots.append(x[0].copy()); poses.append(body[0].copy()); times.append(t+dt)
                commands.append(float(applied)); reactions.append(float(reaction))
        final_elements = np.zeros(elements.shape, dtype=np.int32); elements.read(final_elements)
        nodes = np.array(snapshots)
        height = np.ptp(nodes[:, :, 1], axis=1)
        report = {'case': kind, 'backend': f'ovphysx {ovphysx.__version__}',
                  'scope': 'native PhysX GPU FEM with force-driven rigid proxy; no Isaac Sim/Kit, no robot asset, no fracture model',
                  'nodes': len(reference), 'tetrahedra': len(tets), 'duration_s': duration,
                  'minimum_height_m': float(height.min()), 'final_height_m': float(height[-1]),
                  'initial_height_m': float(np.ptp(reference[:, 1])),
                  'tool_min_y_m': float(np.array(poses)[:, 1].min()),
                  'max_horizontal_tool_error_m': float(np.linalg.norm(np.array(poses)[:, [0, 2]], axis=1).max()),
                  'controller': 'bounded 3D force PD plus bounded orientation torque; 5 N and 0.05 Nm limits',
                  'peak_derived_contact_reaction_n': float(max(reactions)),
                  'reaction_definition': 'm*dv_y/dt - applied_force_y - gravity_y; inverse-dynamics estimate, not a native contact-force sensor',
                  'native_connectivity_unchanged': bool(np.array_equal(initial_elements, final_elements)),
                  'wall_time_s': time.monotonic()-started, 'finite': True}
        np.savez_compressed(directory/'states.npz', position=nodes, tool_pose=poses, time_s=times,
                            drive_force_y=commands, derived_reaction_y=reactions,
                            reference=reference, tets=tets, native_elements=initial_elements)
        (directory/'report.json').write_text(json.dumps(report, indent=2)+'\n')
        print(json.dumps(report, indent=2), flush=True)
    finally:
        for binding in reversed(bindings): binding.destroy()
        if stage is not None:
            solver.detach_ovstage(); stage.destroy()
        solver.destroy()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--case', choices=('hover', 'press', 'blade'), default='press')
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    run(args.output, args.case)
