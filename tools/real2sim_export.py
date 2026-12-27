"""Export a static, appearance-only MJCF with five pinhole cameras."""
from pathlib import Path
import xml.etree.ElementTree as ET

import bpy
import numpy as np


def write_mjcf(out: Path, rig: dict):
    base = out/'meshes'
    base.mkdir(exist_ok=True)
    xml = ET.Element('mujoco', model='750 fixed head visual reference')
    ET.SubElement(xml, 'compiler', meshdir='meshes')
    visual = ET.SubElement(xml, 'visual')
    ET.SubElement(visual, 'global', offwidth='1920', offheight='1080')
    ET.SubElement(visual, 'map', znear='0.005')
    ET.SubElement(xml,'statistic',center='0.25 0 1.0',extent='2.0')
    asset = ET.SubElement(xml,'asset')
    world = ET.SubElement(xml,'worldbody')
    ET.SubElement(world,'light',pos='1 -1 3',dir='-.3 .3 -1',directional='true',castshadow='false',diffuse='.58 .58 .58')
    ET.SubElement(world,'light',pos='1 1 3',dir='-.3 -.3 -1',castshadow='false',diffuse='.35 .35 .35')
    def numbers(v):
        return ' '.join(str(float(a)) for a in v)
    for name,c in rig['cameras'].items():
        R=np.array(c['camera_to_world'])
        k=c['intrinsics']
        w,h=(1280,720) if name=='Cam5' else (1920,1080)
        ET.SubElement(world,'camera',name=name,pos=numbers(c['center_m']),
                      xyaxes=numbers(np.r_[R[:,0],-R[:,1]]),
                      resolution=f'{w} {h}',sensorsize='1 1',
                      focalpixel=numbers([k['fx'],k['fy']]),
                      principalpixel=numbers([w/2-k['cx'],h/2-k['cy']]))
    deps=bpy.context.evaluated_depsgraph_get()
    groups={}
    for ob in bpy.context.scene.objects:
        if ob.type not in ('MESH','CURVE'):
            continue
        obj=ob.evaluated_get(deps)
        mesh=obj.to_mesh()
        mesh.calc_loop_triangles()
        v=np.empty(3*len(mesh.vertices),np.float32)
        mesh.vertices.foreach_get('co',v)
        f=np.empty(3*len(mesh.loop_triangles),np.int32)
        mesh.loop_triangles.foreach_get('vertices',f)
        T=np.array(obj.matrix_world)
        xyz=v.reshape(-1,3)@T[:3,:3].T+T[:3,3]
        mat=ob.active_material
        rgba=tuple(mat.diffuse_color) if mat else (.1,.1,.1,1.)
        if ob.name.startswith(('right_','left_')):
            rgba=(.018,.018,.022,1.)
        name=ob.users_collection[0].name
        groups.setdefault((name,rgba),[]).append(xyz[f.reshape(-1,3)])
        obj.to_mesh_clear()
    # MuJoCo's binary STL reader caps each file at 200,000 triangles.
    batches=[(part,color,batch) for (part,color),chunks in groups.items()
             for batch in np.array_split(np.concatenate(chunks),
                                         (sum(map(len,chunks))+179999)//180000)]
    for i,(part,color,faces) in enumerate(batches):
        name='part%02d'%i
        arr=np.zeros(len(faces),dtype=[('normal','<f4',3),('xyz','<f4',(3,3)),('attr','<u2')])
        arr['xyz']=faces
        with (base/(name+'.stl')).open('wb') as file:
            file.write(bytes(80)+len(faces).to_bytes(4,'little'))
            arr.tofile(file)
        ET.SubElement(asset,'mesh',name=name,file=name+'.stl',inertia='shell')
        rgba=[float(t)**.45 for t in color[:3]]+[1.]
        ET.SubElement(world,'geom',name=part+' '+name,type='mesh',mesh=name,rgba=numbers(rgba),
                      contype='0',conaffinity='0',density='0')
    ET.indent(xml)
    ET.ElementTree(xml).write(out/'station.xml',encoding='unicode')
