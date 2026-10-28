#!/usr/bin/env python3
"""Official MJCF conversion plus explicit native PhysX scene preparation.

Run in .venv-isaac-assets. Keeps positive-mass links and their source inertias,
merges only massless fixed frames, and explicitly authors the fixed articulation
root, joint drives, source parent/weld filtering and contact reporting.
"""
import argparse
import itertools
import json
from pathlib import Path

from mujoco_usd_converter import Converter
from pxr import Usd,UsdGeom,UsdPhysics,UsdShade,Sdf,Gf


def prepare(root, friction=.65):
    metadata=json.loads((root/'source/metadata.json').read_text())
    model_path=root/'robot_native_verified.usda'
    if model_path.exists():raise FileExistsError(model_path)
    result=Converter(layer_structure=False).convert(
        str((root/'source/tianji_wuji2_file_meshes.xml').resolve()),str(root/'converted'))
    stage=Usd.Stage.Open(result.path)
    stage.GetRootLayer().Export(str(model_path));stage=Usd.Stage.Open(str(model_path))
    cache=UsdGeom.XformCache()
    bodies={p.GetName():p for p in stage.Traverse() if p.HasAPI(UsdPhysics.RigidBodyAPI)}
    names=metadata['body_names'];ids={n:i for i,n in enumerate(names)}
    world={str(p.GetPath()):cache.GetLocalToWorldTransform(p) for p in bodies.values()}
    zero={n for n in bodies if metadata['body_mass'][ids[n]]==0}
    redirect={}
    for name in zero:
        parent=metadata['body_parentid'][ids[name]]
        while parent and metadata['body_mass'][parent]==0:parent=metadata['body_parentid'][parent]
        if not parent:raise ValueError('A world-attached massless body needs explicit conversion: '+name)
        redirect[str(bodies[name].GetPath())]=bodies[names[parent]].GetPath()
    for prim in list(stage.Traverse()):
        if not prim.IsA(UsdPhysics.Joint):continue
        targets=[]
        for suffix in ('0','1'):
            rel=prim.GetRelationship('physics:body'+suffix);old=rel.GetTargets()
            if not old:targets.append(None);continue
            path=str(old[0]);new=redirect.get(path,old[0]);targets.append(new)
            if str(new)!=path:
                a,b=world[path],world[str(new)]
                p=prim.GetAttribute('physics:localPos'+suffix).Get() or Gf.Vec3f(0)
                q=prim.GetAttribute('physics:localRot'+suffix).Get() or Gf.Quatf(1)
                pos=b.GetInverse().Transform(a.Transform(Gf.Vec3d(p)))
                rot=b.ExtractRotationQuat().GetInverse()*a.ExtractRotationQuat()*Gf.Quatd(q)
                prim.GetAttribute('physics:localPos'+suffix).Set(Gf.Vec3f(pos))
                prim.GetAttribute('physics:localRot'+suffix).Set(Gf.Quatf(rot));rel.SetTargets([new])
        if targets[0] is not None and targets[0]==targets[1]:stage.RemovePrim(prim.GetPath())
    for name,prim in bodies.items():
        i=ids[name]
        if name in zero:
            prim.RemoveAPI(UsdPhysics.RigidBodyAPI);continue
        xf=UsdGeom.Xformable(prim);xf.ClearXformOpOrder();xf.AddTransformOp().Set(world[str(prim.GetPath())]);xf.SetResetXformStack(True)
        mass=UsdPhysics.MassAPI.Apply(prim)
        mass.CreateMassAttr(metadata['body_mass'][i]);mass.CreateCenterOfMassAttr(Gf.Vec3f(*metadata['body_ipos'][i]))
        mass.CreateDiagonalInertiaAttr(Gf.Vec3f(*metadata['body_inertia'][i]))
        q=metadata['body_iquat'][i];mass.CreatePrincipalAxesAttr(Gf.Quatf(q[0],Gf.Vec3f(*q[1:])))
        for key in ('linearDamping','angularDamping'):
            prim.CreateAttribute('physxRigidBody:'+key,Sdf.ValueTypeNames.Float).Set(0.)
        op=prim.GetMetadata('apiSchemas');schemas=list(op.GetAppliedItems()) if op else []
        prim.SetMetadata('apiSchemas',Sdf.TokenListOp.CreateExplicit(schemas+['PhysxContactReportAPI']))
        prim.CreateAttribute('physxContactReport:threshold',Sdf.ValueTypeNames.Float).Set(0.)
    # Put the articulation root on the world joint, giving a truly fixed base.
    for prim in list(stage.Traverse()):
        if prim.HasAPI(UsdPhysics.ArticulationRootAPI):prim.RemoveAPI(UsdPhysics.ArticulationRootAPI)
    base=bodies['robot_base']
    fixed=next(p for p in base.GetChildren() if p.IsA(UsdPhysics.FixedJoint))
    fixed.GetRelationship('physics:body0').ClearTargets(True)
    UsdPhysics.ArticulationRootAPI.Apply(fixed)
    fixed.CreateAttribute('physxArticulation:enabledSelfCollisions',Sdf.ValueTypeNames.Bool).Set(True)
    for key,value in [('solverPositionIterationCount',32),('solverVelocityIterationCount',8)]:
        fixed.CreateAttribute('physxArticulation:'+key,Sdf.ValueTypeNames.UInt).Set(value)
    excluded={tuple(sorted(p)) for p in metadata['exclude_pairs']};pair_count=0
    for a,b in itertools.combinations([n for n in bodies if n not in zero],2):
        i,j=ids[a],ids[b];wi,wj=metadata['body_weldid'][i],metadata['body_weldid'][j]
        pi,pj=metadata['body_parentid'][wi],metadata['body_parentid'][wj]
        adjacent=(pi!=0 and metadata['body_weldid'][pi]==wj) or (pj!=0 and metadata['body_weldid'][pj]==wi)
        if wi==wj or adjacent or tuple(sorted((i,j))) in excluded:
            UsdPhysics.FilteredPairsAPI.Apply(bodies[a]).GetFilteredPairsRel().AddTarget(bodies[b].GetPath());pair_count+=1
    material=UsdShade.Material.Define(stage,'/CookingMaterials/Contact')
    mat=UsdPhysics.MaterialAPI.Apply(material.GetPrim())
    mat.CreateStaticFrictionAttr(friction);mat.CreateDynamicFrictionAttr(friction);mat.CreateRestitutionAttr(0.)
    for prim in stage.Traverse():
        if prim.IsA(UsdPhysics.RevoluteJoint):
            drive=UsdPhysics.DriveAPI.Apply(prim,'angular')
            drive.CreateStiffnessAttr(0.);drive.CreateDampingAttr(0.);drive.CreateMaxForceAttr(0.)
        if prim.HasAPI(UsdPhysics.CollisionAPI):
            if prim.IsA(UsdGeom.Mesh):UsdPhysics.MeshCollisionAPI.Apply(prim).CreateApproximationAttr('convexHull')
            prim.CreateAttribute('physxCollision:contactOffset',Sdf.ValueTypeNames.Float).Set(.0005)
            prim.CreateAttribute('physxCollision:restOffset',Sdf.ValueTypeNames.Float).Set(0.)
            UsdShade.MaterialBindingAPI.Apply(prim).Bind(material,materialPurpose='physics')
    scenes=[p for p in stage.Traverse() if p.IsA(UsdPhysics.Scene)]
    if not scenes:scenes=[UsdPhysics.Scene.Define(stage,'/PhysicsScene').GetPrim()]
    for prim in scenes:
        scene=UsdPhysics.Scene(prim);scene.CreateGravityDirectionAttr(Gf.Vec3f(0,0,-1));scene.CreateGravityMagnitudeAttr(9.81)
        for key,value in [('enableGPUDynamics',True),('broadphaseType','GPU'),('solverType','TGS')]:
            prim.CreateAttribute('physxScene:'+key,Sdf.ValueTypeNames.Bool if isinstance(value,bool) else Sdf.ValueTypeNames.Token).Set(value)
    stage.GetRootLayer().Save()
    mapping={'robot_root':str(base.GetPath()),'body_paths':{n:str(p.GetPath()) for n,p in bodies.items() if n not in zero},
             'joint_paths':{p.GetName():str(p.GetPath()) for p in stage.Traverse() if p.IsA(UsdPhysics.RevoluteJoint)},
             'scene':str(model_path.resolve()),'uniform_native_friction':friction,
             'merged_massless_frames':sorted(zero),'parent_weld_exclusion_pairs':pair_count}
    if len(mapping['joint_paths'])!=34:raise ValueError('Expected 34 controlled revolute joints')
    (root/'usd_map.json').write_text(json.dumps(mapping,indent=2)+'\n')
    print('Native PhysX scene:',model_path)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root',type=Path,required=True)
    args=parser.parse_args();prepare(args.root)
