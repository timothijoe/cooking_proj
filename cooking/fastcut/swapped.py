"""Isaac Sim 5.1: native URDF hand motion and skinned GLBs, physical MCUT/PhysX fragments."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('motion', type=Path)
parser.add_argument('output', type=Path)
args = parser.parse_args()
out = args.output.resolve()
out.mkdir(parents=True, exist_ok=False)
from isaacsim import SimulationApp

app = SimulationApp(dict(headless=True, width=960, height=600,
                         renderer='RayTracedLighting', fast_shutdown=True))
import numpy as np
from PIL import Image
from cooking.fastcut.three_views import (Director, SIDE_Y_MM, SIDE_Z_MM, SIDE_HEIGHT_MM,
                                        OVERVIEW_EYE, OVERVIEW_TARGET, OVERVIEW_WIDTH)
from pxr import Gf, UsdGeom, UsdPhysics, UsdShade, Vt, Usd, Sdf
from cooking.fastcut.scene import Scene
from cooking.fastcut.base import rotation
from cooking.fastcut import native_gloves
from cooking.fastcut.registry import Registry
from cooking.cutting.geometry import Mesh, closed, mass_properties


def write(name, data):
    (out/name).write_text(json.dumps(data, indent=2, default=lambda x:x.tolist()))


def matrix(pose):
    m = np.eye(4)
    m[:3] = pose
    return Gf.Matrix4d(m.T.tolist())


def robot(scene, motion):
    ops = []
    mats = {}
    for key, color in zip(motion['names'], motion['colors']):
        group, name = key.split('/')
        path = '/World/M6Lite750/'+key
        geo = UsdGeom.Mesh.Define(scene.stage, path)
        faces = np.ascontiguousarray(motion[key+'_f'], dtype=np.int32)
        points = np.ascontiguousarray(motion[key+'_v'], dtype=np.float32)
        geo.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(points))
        geo.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(faces.ravel()))
        geo.CreateFaceVertexCountsAttr(Vt.IntArray(len(faces),3))
        geo.CreateSubdivisionSchemeAttr('none')
        geo.CreateDoubleSidedAttr(True)
        if group=='Cleaver':
            color = (.13,.055,.026) if name=='g199' else (.52,.61,.68)
        elif group=='Guard':
            color = (.03,.48,.52)
        else:
            color = tuple(map(float,color))
        if color not in mats:
            mats[color] = scene.material('Robot'+str(len(mats)), color,
                                         .55 if group=='Cleaver' else .12, .34)
        UsdShade.MaterialBindingAPI.Apply(geo.GetPrim()).Bind(mats[color])
        ops.append(geo.AddTransformOp())
    return ops


def inspection_lighting(scene):
    """Shadow-free lighting for tracking dark fingertips over the cut surface."""
    from pxr import UsdLux
    import carb
    settings = carb.settings.get_settings()
    for key in ('/rtx/ambientOcclusion/enabled', '/rtx/reflections/enabled',
                '/rtx/indirectDiffuse/enabled', '/rtx/shadows/enabled'):
        settings.set_bool(key, False)
    dome = UsdLux.DomeLight.Get(scene.stage, '/World/Dome')
    dome.GetIntensityAttr().Set(0.)
    UsdLux.ShadowAPI.Apply(dome.GetPrim()).CreateShadowEnableAttr(False)
    # Visual backdrop only, behind the entire workspace. No collider or rigid body.
    wall = UsdGeom.Cube.Define(scene.stage, '/World/Backdrop')
    wall.CreateSizeAttr(1.)
    wall.AddTranslateOp().Set(Gf.Vec3d(-1.6,0.,.8))
    # Cover the outer rays of the oblique 43 overview as well as the side view.
    wall.AddScaleOp().Set(Gf.Vec3f(.01,36.,6.))
    UsdShade.MaterialBindingAPI.Apply(wall.GetPrim()).Bind(
        scene.material('Backdrop',(.105,.16,.215),0.,1.))
    # Key from the side camera (+X), overhead fill and a weaker back light.
    for name, angles, strength in [('Sun', (0,62,0), 1250.),
                                    ('TopFill', (0,0,0), 950.),
                                    ('Rim', (45,-38,0), 500.),
                                    ('LowFill', (0,141,0), 245.),
                                    ('CutFill', (-90,0,0), 875.)]:
        light = UsdLux.DistantLight.Define(scene.stage, '/World/'+name)
        light.CreateIntensityAttr(strength)
        light.CreateAngleAttr(14.)
        UsdLux.ShadowAPI.Apply(light.GetPrim()).CreateShadowEnableAttr(False)
        xf = UsdGeom.Xformable(light)
        xf.ClearXformOpOrder()
        xf.AddRotateXYZOp(opSuffix='inspection').Set(Gf.Vec3f(*angles))


def run():
    m = dict(np.load(args.motion))
    assert str(m['knife_hand'])=='left' and str(m['support_hand'])=='right'
    scene = Scene(out, render=True, fabric=False)
    # Leave room for the potato end to roll along +Y.
    scene.stage.GetPrimAtPath('/World/Board').GetAttribute('xformOp:scale').Set(Gf.Vec3f(.36,.42,.024))
    assert not np.any(m['phase']=='SWEEP') and 'sweep_offset' not in m
    # Retain the support surface and the full motion of trial 43. Round the
    # underside along Y so a released slice can rock on its narrow base.
    scene.stage.RemovePrim(scene.held)
    # MJCF retains unreferenced seam vertices; MCUT requires a connected index set.
    stock=m['stock'].copy()
    y,z=stock[:,1:].T
    h=.032
    low=z<h
    u=(z[low]-.00005)/(h-.00005)
    y[low]*=12/73.+(1.-12/73.)*np.sin(np.pi*.5*u)
    z[low]=.00005+(h-.00005)*(1.-np.cos(np.pi*.5*u))
    used, remap = np.unique(m['faces'].ravel(), return_inverse=True)
    scene.initial = Mesh(stock[used], remap.reshape(-1,3).astype(np.int32),
                         np.zeros(len(m['faces']),dtype=np.int32))
    assert closed(scene.initial)
    scene.parts[scene.held] = scene.initial
    scene.registry = Registry(scene.initial)
    scene.mesh_writer.saved.clear()
    scene.author(scene.held,scene.initial)
    scene.mesh_writer.save(scene.registry.pieces[scene.held])
    stand = scene.material('Stand', (.085,.14,.18), .35, .32)
    scene.box('/World/Pedestal',[-.5857,-.3403,.179],[.086,.08,.442],stand)
    scene.box('/World/Foot',[-.5857,-.3403,-.012],[.235,.21,.024],stand)
    # Kinematic stock stays fixed while released pieces contact this separate blade.
    knife = scene.root('/World/BladeContact',[0,0,.5],np.eye(3),True)
    # Extrude the measured cleaver cross section, including the narrow edge.
    blade = UsdGeom.Mesh.Define(scene.stage,'/World/BladeContact/Shape')
    profile = [(-.00285,.04),(-.00285,-.0309),(0.,-.04),(.00028,-.04),
               (.00285,-.0309),(.00285,.04)]
    verts = [(x,y,z) for x in (-.09,.09) for y,z in profile]
    polys = [list(reversed(range(6))),list(range(6,12))]
    polys += [[i,(i+1)%6,(i+1)%6+6,i+6] for i in range(6)]
    blade.CreatePointsAttr(Vt.Vec3fArray(verts))
    blade.CreateFaceVertexCountsAttr([len(p) for p in polys])
    blade.CreateFaceVertexIndicesAttr([i for p in polys for i in p])
    blade.CreateSubdivisionSchemeAttr('none')
    UsdPhysics.MeshCollisionAPI.Apply(blade.GetPrim()).CreateApproximationAttr('convexHull')
    UsdPhysics.CollisionAPI.Apply(blade.GetPrim())
    from pxr import PhysxSchema
    # Polished steel slips past the cut face more easily than potato on wood.
    steel=UsdShade.Material.Define(scene.stage,'/World/Looks/BladeContact')
    friction=UsdPhysics.MaterialAPI.Apply(steel.GetPrim())
    friction.CreateStaticFrictionAttr(.10)
    friction.CreateDynamicFrictionAttr(.07)
    friction.CreateRestitutionAttr(0.)
    PhysxSchema.PhysxMaterialAPI.Apply(steel.GetPrim()).CreateFrictionCombineModeAttr('min')
    UsdShade.MaterialBindingAPI.Apply(blade.GetPrim()).Bind(steel,UsdShade.Tokens.strongerThanDescendants,'physics')
    PhysxSchema.PhysxCollisionAPI.Apply(blade.GetPrim()).CreateContactOffsetAttr(.0002)
    UsdGeom.Imageable(blade).MakeInvisible()
    knife_pos = knife.GetAttribute('xformOp:translate')
    knife_pos.Set(Gf.Vec3d(*map(float,m['edge'][0]+[0,0,.04])))
    inspection_lighting(scene)
    # Effective friction for the food, board and other slices. Simulation
    # parameters, not measurements. Steel uses the lower coefficient above.
    contact=UsdPhysics.MaterialAPI(scene.contact.GetPrim())
    contact.GetStaticFrictionAttr().Set(.22)
    contact.GetDynamicFrictionAttr().Set(.14)
    scene.reset()
    scene.stage.RemovePrim('/World/Knife')
    from omni.physics import tensors
    def knife_view():
        owner=tensors.create_simulation_view('numpy')
        owner.set_subspace_roots('/')
        view=owner.create_rigid_body_view('/World/BladeContact')
        return owner,view
    owner,view=knife_view()
    idx=np.array([0],dtype=np.int32)
    ops = robot(scene,m)
    gloves = native_gloves.build(scene,m,out)
    # A small diffuse component keeps silver nail caps readable in the unreflected view.
    for part in m['Wuji22_Right_parts']:
        if 'nail_cap' in part:
            mat=UsdShade.Shader.Get(scene.stage, '/World/Looks/Wuji22_Right_'+part+'/Shader')
            mat.GetInput('metallic').Set(.48)
            mat.GetInput('roughness').Set(.48)
    retained={}
    overview_frames = out/'overview'
    overview_frames.mkdir()
    frames = out/'frames'
    frames.mkdir()
    detail=out/'fingers'
    detail.mkdir()
    sample=0
    director = Director(scene,m)
    traces, cuts, moves = [],[],[]
    last = None
    armed = False
    # Save a self-contained time-sampled playback layer alongside the live scene.
    replay = Usd.Stage.CreateNew(str(out/'replay.usdc'))
    replay.SetTimeCodesPerSecond(24)
    replay.SetFramesPerSecond(24)
    replay.SetStartTimeCode(0)
    replay.SetEndTimeCode(len(m['time'])-1)
    UsdGeom.SetStageUpAxis(replay,UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(replay,1.)
    world = UsdGeom.Xform.Define(replay,'/World')
    replay.SetDefaultPrim(world.GetPrim())
    def copy(path):
        assert Sdf.CopySpec(scene.stage.GetRootLayer(),path,replay.GetRootLayer(),path)
    for path in ['Looks','M6Lite750','Board','Ground','Pedestal','Foot','Dome','Sun','TopFill','Rim','LowFill','CutFill','Backdrop']:
        copy('/World/'+path)
    anim = [replay.GetPrimAtPath(op.GetAttr().GetPrim().GetPath()).GetAttribute('xformOp:transform') for op in ops]
    previous=set()
    with ThreadPoolExecutor(1) as pool:
        for i,(time,phase,edge,poses) in enumerate(zip(m['time'],m['phase'],m['edge'],m['poses'])):
            native_gloves.animate(gloves,replay,m,i)
            with Sdf.ChangeBlock():
                for op,attr,pose in zip(ops,anim,poses):
                    mat=matrix(pose)
                    op.Set(mat)
                    attr.Set(mat,i)
            if i==0:
                for name in ('Camera','Side','Top','Slices'):
                    copy('/World/'+name)
            if i==0:
                for _ in range(6):
                    scene.world.render()
                scene.stage.GetRootLayer().Export(str(out/'initial.usdc'))
            if edge[2]>.055:
                armed=True
            if armed and edge[2]<.0004 and abs(edge[0])<.01:
                armed=False
                scene.sync_registry()
                name, = scene.active
                y=float(edge[1])
                req=dict(name=name, normal=[0,1,0],offset=y,bottom=-.001,top=.14,half_width=.095)
                result,=scene.split_targets([req],float(time),len(cuts)+1,pool)
                assert result['complete']
                released=scene.events[-1]['released']
                assert released not in retained and name not in retained
                retained[released]=i
                owner,view=knife_view()
                cuts.append(dict(time_s=time,edge_m=edge,frame=i))
                print('CUT',len(cuts),time,edge,flush=True)
            if phase=='LIFT_CLEAR' and last!=phase:
                start=i
            if phase=='HOLD' and last=='SETTLE':
                dy=(m['tips'][i,1,1:4,1]-m['tips'][start,1,1:4,1])*1000
                moves.append(dict(start_s=m['time'][start],end_s=time,dy_mm=dy))
            last=phase
            # Interpolate the 24 Hz motion target over ten 240 Hz PhysX steps.
            prev = m['edge'][max(0,i-1)]
            for sub in range(1,11):
                center = prev + (edge-prev)*(sub/10.) + [0,0,.04]
                target=np.array([[*center,0,0,0,1]],dtype=np.float32)
                if hasattr(view,'set_kinematic_targets'):
                    view.set_kinematic_targets(target,idx)
                else:
                    view.set_transforms(target,idx)
                scene.world.step(render=False)
            actual=view.get_transforms()[0,:3]
            assert np.linalg.norm(actual-center)<.0001,(actual,center)
            if i%50==0:
                print('knife xyz',actual,center,flush=True)
            state=scene.poses()
            assert len(state)==len(cuts)+1 and np.isfinite(list(state.values())).all()
            assert set(retained)==scene.released and set(state)==set(retained)|scene.active
            for piece in retained:
                surface=scene.stage.GetPrimAtPath(piece+'/Surface')
                assert surface and UsdGeom.Imageable(surface).ComputeVisibility()=='inherited'
            # The normal of the cut surface starts along Y and points up/down when flat.
            tilt={name:float(np.degrees(np.arcsin(np.clip(abs(rotation(state[name][3:])[2,1]),0,1))))
                  for name in retained}
            traces.append(dict(time_s=time,poses=state,tilt_deg=tilt))
            for name in previous-set(state):
                replay.GetPrimAtPath(name).GetAttribute('visibility').Set('invisible',i)
            for name,p in state.items():
                if name not in previous:
                    copy(name)
                    prim=replay.GetPrimAtPath(name)
                    UsdPhysics.RigidBodyAPI(prim).GetRigidBodyEnabledAttr().Set(False)
                    xf=UsdGeom.Xformable(prim)
                    xf.ClearXformOpOrder()
                    xf.AddTransformOp(opSuffix='playback')
                    vis=UsdGeom.Imageable(prim).CreateVisibilityAttr()
                    if i: vis.Set('invisible',0)
                    vis.Set('inherited',i)
                mat=Gf.Matrix4d(1.)
                mat.SetRotate(Gf.Quatd(float(p[6]),Gf.Vec3d(*map(float,p[3:6]))))
                mat.SetTranslateOnly(Gf.Vec3d(*map(float,p[:3])))
                replay.GetPrimAtPath(name).GetAttribute('xformOp:transform:playback').Set(mat,i)
            previous=set(state)
            # Isaac 5.1's RTX queue has three outstanding renders on this host.
            # Flush it before overlaying current poses. No physics step is taken.
            for _ in range(4):
                scene.world.render()
            overview=Image.fromarray(director.views[1].get_rgba()[:,:,:3])
            overview.save(overview_frames/f'{i:05}.jpg',quality=95)
            im=director.frame(time,scene.events,moves,len(retained),poses,overview)
            im.save(frames/f'{i:05}.jpg',quality=94)
            director.slices(out,i,time,phase,tilt)
            while sample<len(m['detail_time']) and m['detail_time'][sample]<=time:
                assert len(retained)==3
                for key,animation in gloves.items():
                    animation.SetTransforms(native_gloves.transforms(m['detail_'+key+'_poses'][sample]))
                with Sdf.ChangeBlock():
                    for op,pose in zip(ops,m['detail_poses'][sample]):
                        op.Set(matrix(pose))
                for _ in range(4):
                    scene.world.render()
                director.detail(scene,m,sample,detail)
                sample+=1
    planes = np.array([e['offset_m']*1000 for e in scene.events if e['type']=='TARGET_SPLIT'])
    assert len(planes)==9 and np.all(np.diff(planes)<0)
    np.testing.assert_allclose(planes,[c['edge_m'][1]*1000 for c in cuts],atol=1e-6)
    video_frames=len(traces)
    write('guard_contact.json',dict(times_s=m['time'],point_m=director.contacts,
          detail_times_s=m['detail_time'],detail_point_m=[director.contact.point(p) for p in m['detail_poses']],
          source='Guard mesh intersection with guard-facing blade surface; null when absent'))
    replay.GetRootLayer().Save()
    check = Usd.Stage.Open(str(out/'replay.usdc'), load=Usd.Stage.LoadAll)
    assert check.GetPrimAtPath('/World/Camera').IsValid()
    assert all(attr.GetNumTimeSamples()==len(traces) for attr in anim)
    assert all(check.GetPrimAtPath('/World/M6Lite750/'+k).IsValid()
               for k in ['Wuji1_Left','Wuji22_Right'])
    for key in native_gloves.HANDS:
        anim_prim = check.GetPrimAtPath('/World/M6Lite750/'+key+'/Motion')
        assert anim_prim.GetAttribute('rotations').GetNumTimeSamples()==len(traces)
    for piece,birth in retained.items():
        surface=UsdGeom.Imageable(check.GetPrimAtPath(piece+'/Surface'))
        assert all(surface.ComputeVisibility(frame)=='inherited' for frame in range(birth,len(traces)))
    scene.save_meshes()
    write('events.json',scene.events)
    write('body_trace.json',traces)
    pieces=[p.mesh for p in scene.registry.pieces.values()]
    error=abs(sum(mass_properties(p)['volume'] for p in pieces)/mass_properties(scene.initial)['volume']-1)
    travel = {}
    for name in sorted(scene.released):
        # Include the first ten physics steps after the split, before first render.
        origin = scene.centres[name]
        travel[name] = float(np.linalg.norm(state[name][:3]-origin)*1000)
    print('Released slice travel mm',travel,flush=True)
    landed={}
    for name,birth in retained.items():
        f=next((f for f in traces[birth:] if f['tilt_deg'][name]>=60),None)
        p=state[name]
        mesh=scene.registry.pieces[name]
        xyz=(mesh.mesh.vertices-mesh.properties['centre'])@rotation(p[3:]).T+p[:3]
        landed[name]=dict(final_tilt_deg=tilt[name],first_60_s=None if f is None else f['time_s'],
                          final_min_z_mm=float(xyz[:,2].min()*1000),
                          on_board=bool(np.all(np.abs(xyz[:,:2])<[.18,.21]) and xyz[:,2].min()>-.002))
    print('FINAL TILTS',tilt,flush=True)
    ok=(len(travel)==9 and min(travel.values())>5 and len(cuts)==9 and len(moves)==3 and len(state)==10 and all(closed(p) for p in pieces)
        and all(item['on_board'] and item['final_tilt_deg']>=60 for item in landed.values())
        and error<1e-6 and all(np.max(move['dy_mm']) < -5 for move in moves))
    write('report.json',dict(success=bool(ok),knife_hand='left',support_hand='right',
          retained_from_frame=retained,retained_through_frame=len(traces)-1,
          lighting='shadow-free side key and overhead fill',side_view='orthographic +X toward -X',side_elevation_deg=0,
          overview=dict(eye_m=OVERVIEW_EYE,target_m=OVERVIEW_TARGET,width_m=OVERVIEW_WIDTH,
                        mirrored_from='cooking.cutting.film750.camera'),
          side_height_mm=SIDE_HEIGHT_MM,side_center_yz_mm=[SIDE_Y_MM,SIDE_Z_MM],
          detail_samples=sample,detail_tip_displacement_mm=(m['detail_tips'][:,1,1:4]-m['detail_tips'][0,1,1:4])*1000,
          thumb_to_pinky_m=np.median(m['tips'][:,1,4]-m['tips'][:,1,0],axis=0),
          visual_only_alternate_skin=False,
          landing=landed,sweep_mm=0,board_mm=[360,420],motion_input=str(args.motion),
          underside=dict(round_below_mm=32,base_y_scale=12/73),
          friction=dict(food_static=.22,food_dynamic=.14,steel_static=.10,steel_dynamic=.07),
          guard_contact_frames=sum(p is not None for p in director.contacts),
          guard_link='r_middle_finger_middle',cuts=cuts,transfers=moves,volume_error=error,
          slice_travel_mm=travel,pieces=len(state),frames=video_frames,simulation_frames=len(traces),fps=24,
          planes_y_mm=planes,spacing_mm=-np.diff(planes),slow_replay_speed=.125,tip_error_median_mm=np.median(m['errors'],0)*1000,
          tip_error_max_mm=m['errors'].max(0)*1000,
          hands={k:dict(sha256=json.loads(str(m[k+'_source'])),joints=m[k+'_joints'].tolist(),
                         skins=m[k+'_parts'].tolist()) for k in native_gloves.HANDS},
          scope='Original no-sweep motion. Native Wuji1 left and Wuji2.2 right, black GLB skinning. Kinematic beveled knife (5.7 mm spine, 0.28 mm edge). No hand/knife force feedback. Rounded stock held until MCUT release. PhysX rigid fragments.'))
    print('RESULT',ok,len(cuts),moves,error,flush=True)
    if not ok:
        raise RuntimeError('Check report.json')


try:
    run()
except Exception:
    import traceback
    traceback.print_exc()
    raise
finally:
    app.close()
