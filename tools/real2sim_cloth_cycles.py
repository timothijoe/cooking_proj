"""Offline Blender 4.3 Cycles appearance pass. Input is a fitted tabletop directory."""
import argparse
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import bpy
import numpy as np
from mathutils import Matrix, Vector

cli=argparse.ArgumentParser(description=__doc__)
cli.add_argument('scene',type=Path)
cli.add_argument('--cams',type=int,nargs='+',default=[4,3,1,2,5])
cli.add_argument('--samples',type=int,default=24)
cli.add_argument('--scale',type=int,default=2)
args=cli.parse_args()
src=args.scene.resolve()
out=src/'cloth'
work=src/'textile'
meta=json.loads((src/'metrics.json').read_text())
xml=ET.parse(work/'station.xml')
field=dict(np.load(out/'field.npz'))
bpy.ops.wm.read_factory_settings(use_empty=True)
scene=bpy.context.scene
scene.render.engine='CYCLES'
prefs=bpy.context.preferences.addons['cycles'].preferences
prefs.compute_device_type='OPTIX'
prefs.get_devices()
for dev in prefs.devices:
    dev.use=dev.type=='OPTIX'
scene.cycles.device='GPU' if any(d.use for d in prefs.devices) else 'CPU'
scene.cycles.samples=args.samples
scene.cycles.max_bounces=4
scene.cycles.use_denoising=True
scene.render.use_persistent_data=True
scene.render.resolution_percentage=100
scene.render.resolution_x=960*args.scale
scene.render.resolution_y=540*args.scale
scene.render.image_settings.file_format='PNG'
scene.render.image_settings.color_mode='RGB'
scene.render.image_settings.color_depth='16'
scene.view_settings.view_transform='Standard'
scene.world=bpy.data.worlds.new('studio')
scene.world.color=(.095,.11,.10)


def surface(name,color,rough=.6,metal=0):
    m=bpy.data.materials.new(name)
    m.use_nodes=True
    bs=m.node_tree.nodes.get('Principled BSDF')
    bs.inputs['Base Color'].default_value=(*color,1)
    bs.inputs['Roughness'].default_value=rough
    bs.inputs['Metallic'].default_value=metal
    return m


def fabric():
    m=surface('Wuji knit',(.02,)*3,.86)
    nt=m.node_tree
    bs=nt.nodes.get('Principled BSDF')
    bs.inputs['Specular IOR Level'].default_value=.16
    bs.inputs['Sheen Weight'].default_value=.16
    bs.inputs['Sheen Roughness'].default_value=.72
    bs.inputs['Sheen Tint'].default_value=(.24,.26,.25,1)
    for src_path,normal in [(work/'knit.png',False),(out/'normal.png',True)]:
        tex=nt.nodes.new('ShaderNodeTexImage')
        tex.image=bpy.data.images.load(str(src_path))
        if normal:
            tex.image.colorspace_settings.name='Non-Color'
            bump=nt.nodes.new('ShaderNodeNormalMap')
            bump.inputs['Strength'].default_value=1.15
            nt.links.new(tex.outputs[0],bump.inputs['Color'])
            nt.links.new(bump.outputs[0],bs.inputs['Normal'])
        else:
            nt.links.new(tex.outputs[0],bs.inputs['Base Color'])
    return m


def foam(name,color):
    m=surface(name,color,.85)
    nt=m.node_tree
    bs=nt.nodes.get('Principled BSDF')
    noise=nt.nodes.new('ShaderNodeTexNoise')
    coord=nt.nodes.new('ShaderNodeTexCoord')
    nt.links.new(coord.outputs['Object'],noise.inputs['Vector'])
    noise.inputs['Scale'].default_value=585 if name!='sponge' else 1.65
    noise.inputs['Detail'].default_value=3
    bump=nt.nodes.new('ShaderNodeBump')
    bump.inputs['Strength'].default_value=.39
    bump.inputs['Distance'].default_value=.00062
    nt.links.new(noise.outputs['Fac'],bump.inputs['Height'])
    nt.links.new(bump.outputs[0],bs.inputs['Normal'])
    mix=nt.nodes.new('ShaderNodeMixRGB')
    mix.inputs[1].default_value=(*[c*.82 for c in color],1)
    mix.inputs[2].default_value=(*[c*1.22 for c in color],1)
    nt.links.new(noise.outputs['Fac'],mix.inputs[0])
    nt.links.new(mix.outputs[0],bs.inputs['Base Color'])
    return m


def deform(o):
    # Trilinear interpolation of the same world-space displacement for all views.
    v=o.data.vertices
    xyz=np.empty(len(v)*3,np.float32)
    v.foreach_get('co',xyz)
    xyz=xyz.reshape(-1,3)
    grid=field['shift']
    u=np.clip((xyz-field['origin'])/field['step'],0,np.array(grid.shape[:3])-1.001)
    idx=u.astype(int)
    f=u-idx
    for bit in np.ndindex(2,2,2):
        xyz+=grid[tuple((idx+bit).T)]*np.where(bit,f,1-f).prod(axis=1)[:,None]
    v.foreach_set('co',xyz.ravel())
    o.data.update()


knit=fabric()
for g in xml.findall('worldbody/geom'):
    name=g.get('name')
    col=tuple(float(v)**2.2 for v in g.get('rgba','.8 .8 .8 1').split()[:3])
    pos=Vector(list(map(float,g.get('pos','0 0 0').split())))
    if g.get('type')=='box':
        bpy.ops.mesh.primitive_cube_add(size=2,location=pos)
        o=bpy.context.object
        o.scale=tuple(map(float,g.get('size').split()))
    elif g.get('type')=='capsule':
        points=np.fromstring(g.get('fromto'),sep=' ').reshape(2,3)
        a,b=map(Vector,points)
        bpy.ops.mesh.primitive_cylinder_add(vertices=24,radius=float(g.get('size')),depth=(a-b).length,location=(a+b)/2)
        o=bpy.context.object
        o.rotation_euler=(b-a).to_track_quat('Z','Y').to_euler()
    else:
        spec=xml.find(f"asset/mesh[@name='{name}']")
        path=work/'meshes'/spec.get('file')
        if path.suffix=='.obj':
            bpy.ops.wm.obj_import(filepath=str(path),forward_axis='Y',up_axis='Z')
        else:
            bpy.ops.wm.stl_import(filepath=str(path),forward_axis='Y',up_axis='Z')
        o=bpy.context.object
        o.location=pos
        o.scale=tuple(map(float,spec.get('scale','1 1 1').split()))
        if g.get('xyaxes'):
            x,y=map(Vector,np.fromstring(g.get('xyaxes'),sep=' ').reshape(2,3))
            o.rotation_euler=Matrix((x,y,x.cross(y))).transposed().to_euler()
    o.name=name
    if name.startswith(('Wuji','r_')):
        deform(o)
        o.pass_index=1
        if name.startswith('Wuji'):
            weld=o.modifiers.new("Seal UV seams","WELD")
            weld.merge_threshold=.00009
            mod=o.modifiers.new('Relax knitted corners','SMOOTH')
            mod.factor=.61
            mod.iterations=9
            bpy.ops.object.shade_smooth()
    if name.startswith('Wuji2_knit'):
        mat=knit
    elif name=='Wuji2_grip':
        mat=surface(name,(.008,.009,.008),.64)
    elif name.startswith('foam') or name=='sponge':
        mat=foam(name,(1.12,1.12,1.1) if name=='sponge' else (.76,.8,.79))
    elif name.startswith('Link'):
        mat=surface(name,(.79,.81,.8),.24,.14)
        bpy.ops.object.shade_smooth_by_angle()
    elif name=='desk':
        mat=surface(name,(.69,.71,.70),.75)
    else:
        mat=surface(name,col,.32,.6 if name.startswith('cleaver') and name!='cleaver_3' else .03)
    o.data.materials.clear()
    o.data.materials.append(mat)


# The MuJoCo export split the large knit mesh across two OBJ files.
bpy.ops.object.select_all(action='DESELECT')
for i in range(2):
    part=bpy.data.objects[f'Wuji2_knit_{i}']
    part.select_set(True)
    bpy.context.view_layer.objects.active=part
bpy.ops.object.join()


def area(pos,energy,size,color):
    bpy.ops.object.light_add(type='AREA',location=pos)
    o=bpy.context.object
    o.rotation_euler=(Vector((.05,0,.09))-o.location).to_track_quat('-Z','Y').to_euler()
    o.data.shape='DISK'
    o.data.size=size
    o.data.energy=energy
    o.data.color=color


area((-.82,-.54,1.27),13,.88,(1,.985,.93))
area((.35,.65,1.6),5,1.15,(.91,.97,1))
area((-.76,.2,.85),4.2,1.18,(.95,1,.99))
bpy.ops.object.camera_add()
cam=bpy.context.object
scene.camera=cam
cam.data.sensor_fit='HORIZONTAL'
cam.data.clip_start=.01
for i in args.cams:
    key=f'Cam{i}'
    cfg=meta['cameras'][key]
    k=np.array(cfg['pinhole'])
    mat=Matrix(np.array(cfg['camera_to_world'])@np.diag([1,-1,-1])).to_4x4()
    mat.translation=Vector(cfg['center_m'])
    cam.matrix_world=mat
    cam.data.lens=k[0,0]*cam.data.sensor_width/960
    cam.data.shift_x=(480-k[0,2])/960
    cam.data.shift_y=(k[1,2]-270)/960
    scene.render.filepath=str(out/(key+'_raw.png'))
    bpy.ops.render.render(write_still=True)
