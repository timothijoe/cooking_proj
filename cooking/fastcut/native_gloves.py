"""Bind native hand GLBs to time-sampled USD skeletons in Isaac Sim."""
import json
import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdSkel, UsdShade, Vt

HANDS = ('Wuji1_Left','Wuji22_Right')


def transforms(poses):
    a=np.broadcast_to(np.eye(4),(len(poses),4,4)).copy()
    a[:,:3]=poses
    return Vt.Matrix4dArray.FromNumpy(np.ascontiguousarray(a.transpose(0,2,1)))


def surface(scene, m, part, out):
    spec=json.loads(str(m[part+'_mat']))
    mat=scene.material(part,tuple(spec.get('baseColorFactor',[.025,.026,.03])[:3]),
                       spec['metallicFactor'],spec['roughnessFactor'])
    if part+'_png' not in m:
        return mat
    path=out/(part+'.png')
    path.write_bytes(m[part+'_png'].tobytes())
    root=str(mat.GetPath())
    uv=UsdShade.Shader.Define(scene.stage,root+'/UV')
    uv.CreateIdAttr('UsdPrimvarReader_float2')
    uv.CreateInput('varname',Sdf.ValueTypeNames.Token).Set('st')
    tex=UsdShade.Shader.Define(scene.stage,root+'/Knit')
    tex.CreateIdAttr('UsdUVTexture')
    tex.CreateInput('file',Sdf.ValueTypeNames.Asset).Set(Sdf.AssetPath(str(path)))
    tex.CreateInput('sourceColorSpace',Sdf.ValueTypeNames.Token).Set('sRGB')
    tex.CreateInput('st',Sdf.ValueTypeNames.Float2).ConnectToSource(
        uv.CreateOutput('result',Sdf.ValueTypeNames.Float2))
    shader=UsdShade.Shader.Get(scene.stage,root+'/Shader')
    shader.GetInput('diffuseColor').ConnectToSource(tex.CreateOutput('rgb',Sdf.ValueTypeNames.Float3))
    return mat


def build(scene,m,out):
    stage=scene.stage
    animations={}
    for key in HANDS:
        path='/World/M6Lite750/'+key
        root=UsdSkel.Root.Define(stage,path)
        # Each transform already incorporates the native URDF parent chain.
        sk=UsdSkel.Skeleton.Define(stage,path+'/Skeleton')
        names=Vt.TokenArray(m[key+'_bones'].tolist())
        sk.CreateJointsAttr(names)
        bind=transforms(m[key+'_bind'])
        sk.CreateBindTransformsAttr(bind)
        sk.CreateRestTransformsAttr(bind)
        animation=UsdSkel.Animation.Define(stage,path+'/Motion')
        animation.CreateJointsAttr(names)
        animation.SetTransforms(transforms(m[key+'_poses'][0]))
        animations[key]=animation
        UsdSkel.BindingAPI.Apply(sk.GetPrim()).CreateAnimationSourceRel().SetTargets([animation.GetPath()])
        root.CreateExtentAttr([(-1,-1,-1),(1,1,1)])
        for part in m[key+'_parts']:
            prefix=key+'_'+part
            geo=UsdGeom.Mesh.Define(stage,path+'/'+part)
            points=m[prefix+'_v']
            faces=m[prefix+'_f']
            geo.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(points))
            geo.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(faces))
            geo.CreateFaceVertexCountsAttr(Vt.IntArray(len(faces)//3,3))
            geo.CreateSubdivisionSchemeAttr('none')
            geo.CreateDoubleSidedAttr(True)
            if prefix+'_uv' in m:
                uv=UsdGeom.PrimvarsAPI(geo).CreatePrimvar('st',Sdf.ValueTypeNames.TexCoord2fArray,'vertex')
                uv.Set(Vt.Vec2fArray.FromNumpy(m[prefix+'_uv']))
            UsdShade.MaterialBindingAPI.Apply(geo.GetPrim()).Bind(surface(scene,m,prefix,out))
            api=UsdSkel.BindingAPI.Apply(geo.GetPrim())
            api.CreateSkeletonRel().SetTargets([sk.GetPath()])
            api.CreateGeomBindTransformAttr(Gf.Matrix4d(1.))
            api.CreateJointIndicesPrimvar(False,4).Set(Vt.IntArray.FromNumpy(m[prefix+'_ids'].ravel()))
            api.CreateJointWeightsPrimvar(False,4).Set(Vt.FloatArray.FromNumpy(m[prefix+'_weights'].ravel()))
    return animations


def animate(animations,replay,m,i):
    for key,animation in animations.items():
        xf=transforms(m[key+'_poses'][i])
        animation.SetTransforms(xf)
        UsdSkel.Animation.Get(replay,animation.GetPath()).SetTransforms(xf,i)
