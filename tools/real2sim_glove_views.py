"""Re-render a tabletop V2 fit with the custom glove UVs. No device access."""
import argparse
import json
from pathlib import Path
import shutil
import xml.etree.ElementTree as ET

import cv2 as cv
import mujoco as mj
import numpy as np
from cooking.glove_visuals import SOURCE, glb
from tools import real2sim_tabletop as base


def textile(src, out):
    meta = json.loads((src/'metrics.json').read_text())
    out.mkdir(exist_ok=False)
    tree = ET.parse(src/'station.xml')
    root = tree.getroot()
    assets = root.find('asset')
    (out/'meshes').mkdir()
    for item in assets.findall('mesh'):
        if not item.get('name').startswith('Wuji2_knit'):
            shutil.copyfile(src/'meshes'/item.get('file'), out/'meshes'/item.get('file'))
    for tex in assets.findall('texture'):
        shutil.copyfile(src/tex.get('file'), out/tex.get('file'))

    doc, raw, get = glb(SOURCE/'models/wuji2_2_right_glove.glb')
    node = next(n for n in doc['nodes'] if n['name']=='Wuji2_knit')
    prim = doc['meshes'][node['mesh']]['primitives'][0]
    mat = doc['materials'][prim['material']]
    tex = mat['pbrMetallicRoughness']['baseColorTexture']['index']
    image = doc['images'][doc['textures'][tex]['source']]
    buf = doc['bufferViews'][image['bufferView']]
    start = buf.get('byteOffset',0)
    (out/'knit.png').write_bytes(raw[start:start+buf['byteLength']])
    ET.SubElement(assets,'texture',name='knit',type='2d',file='knit.png')
    ET.SubElement(assets,'material',name='cloth',texture='knit',specular='.045',shininess='.18')
    uv = get(prim['attributes']['TEXCOORD_0'])
    q = np.array(meta['wrist_xyz_mm_rotvec_rad'])
    v, f = base.skin(meta['finger_pose_rad'])['Wuji2_knit']
    xyz = (v @ base.hand_rot(q).T + q[:3]) * .001
    assert len(uv)==len(xyz)
    # Keep the same triangle order and the same two mesh partitions as V2.
    for i, faces in enumerate(np.array_split(f,2)):
        name = f'Wuji2_knit_{i}'
        indices, inv = np.unique(faces, return_inverse=True)
        with (out/'meshes'/(name+'.obj')).open('w') as stream:
            np.savetxt(stream, xyz[indices], fmt='v %.9g %.9g %.9g')
            np.savetxt(stream, uv[indices]*[1,-1]+[0,1], fmt='vt %.8g %.8g')
            np.savetxt(stream, np.repeat(inv.reshape(-1,3)+1,2,axis=1),fmt='f %d/%d %d/%d %d/%d')
        assets.find(f"mesh[@name='{name}']").set('file',name+'.obj')
        geom = root.find(f"worldbody/geom[@name='{name}']")
        geom.attrib.pop('rgba')
        geom.set('material','cloth')
    tree.write(out/'station.xml')


def render(out):
    m = mj.MjModel.from_xml_path(str(out/'station.xml'))
    d = mj.MjData(m)
    glove = [m.geom(n).id for n in ('Wuji2_knit_0','Wuji2_knit_1','Wuji2_grip')]
    m.vis.global_.offwidth, m.vis.global_.offheight = 1920,1080
    origin = m.light_pos[0].copy()
    with mj.Renderer(m,1080,1920) as ren:
        for i in range(1,6):
            acc = np.zeros((1080,1920,3),np.float32)
            for k in range(12):
                angle = np.pi*(3-np.sqrt(5))*k
                radius = .52*np.sqrt((k+.5)/12)
                m.light_pos[0] = origin + radius*np.array([np.cos(angle),np.sin(angle),0])
                m.light_dir[0] = -base.unit(m.light_pos[0])
                mj.mj_forward(m,d)
                ren.update_scene(d,camera=f'Cam{i}')
                acc += ren.render()
            ren.enable_depth_rendering()
            z = ren.render().copy()
            ren.disable_depth_rendering()
            ren.enable_segmentation_rendering()
            seg = ren.render()
            ren.disable_segmentation_rendering()
            mask = (seg[...,1]==int(mj.mjtObj.mjOBJ_GEOM)) & np.isin(seg[...,0],glove)
            assert mask.any()
            np.savez(out/f'Cam{i}.npz', rgb=np.rint(acc/12).astype(np.uint8),z=z,mask=mask)
            print(i,mask.sum(),np.median(acc[mask]/12,axis=0),flush=True)



def finish(src, out):
    rows=[]
    for i in (1,2,3,4,5):
        with np.load(out/f'Cam{i}.npz') as a:
            rgb,z,mask = a['rgb'],a['z'],a['mask']
        # Approximate broad grazing illumination and occlusion in screen space.
        # Only the median glove brightness is sampled from the reference photo.
        dy,dx = np.gradient(z)
        slope = (-.73*dy-.68*dx)/np.sqrt(dx*dx+dy*dy+.00000012)
        near = np.clip((z-cv.erode(z,np.ones((3,3),np.uint8))-.002)/.012,0,1)
        rim = np.clip((cv.dilate(z,np.ones((3,3),np.uint8))-z-.002)/.012,0,1)
        light = (27*np.maximum(slope,0)**2 + 9*slope +
                 115*cv.GaussianBlur(rim,(0,0),2) - 95*cv.GaussianBlur(near,(0,0),4))
        cloth = rgb[mask].astype(np.float32)*[1.44,1.62,1.31] + light[mask,None]
        rgb[mask] = np.clip(cloth,10,255).astype(np.uint8)
        sim=cv.resize(rgb[:,:,::-1],(960,540),interpolation=cv.INTER_AREA)
        # Match one scalar per view, excluding silhouette pixels. Never copy image detail.
        real = cv.imread(str(src/f'Cam{i}_real.jpg'),cv.IMREAD_GRAYSCALE)
        inside = cv.erode(cv.resize(mask.astype(np.uint8),(960,540)),np.ones((11,11),np.uint8))>0
        median = np.median(cv.cvtColor(sim,cv.COLOR_BGR2GRAY)[inside])
        gain = np.median(real[inside])/max(1.,median)
        rgb[mask] = np.clip(rgb[mask]*gain,0,255).astype(np.uint8)
        sim=cv.resize(rgb[:,:,::-1],(960,540),interpolation=cv.INTER_AREA)
        cv.imwrite(str(out/f'Cam{i}_sim.png'),sim)
        images=[cv.imread(str(src/f'Cam{i}_{k}.jpg')) for k in ('real','sim')]+[sim]
        panel=np.hstack(images)
        if i in (3,4):
            x,y = 520,0
            crops=np.hstack([im[y:y+414,x:x+440] for im in images])
            rows.append(crops)
        cv.imwrite(str(out/f'Cam{i}_triptych.png'),panel)
    def title(panel,cam):
        h,w=panel.shape[:2]
        bar=np.full((46,w,3),(40,30,22),np.uint8)
        for j,cap in enumerate(('REAL','ORIGINAL SIM','TEXTILE SIM')):
            cv.putText(bar,f'CAM {cam}   /   {cap}',(w*j//3+14,31),cv.FONT_HERSHEY_SIMPLEX,.66,
                       (177,234,102) if j==2 else (239,234,227),1,cv.LINE_AA)
        return np.vstack([bar,panel])
    cv.imwrite(str(out/'detail.png'),np.vstack([title(row,i) for i,row in enumerate(rows,3)]))
    cv.imwrite(str(out/'five.jpg'),np.vstack([title(cv.resize(cv.imread(str(out/f'Cam{i}_triptych.png')),
              (1728,324),interpolation=cv.INTER_AREA),i) for i in range(1,6)]),[cv.IMWRITE_JPEG_QUALITY,96])


if __name__=='__main__':
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument('scene',type=Path)
    src=cli.parse_args().scene.resolve()
    out=src/'textile'
    textile(src,out)
    render(out)
    finish(src,out)
