#!/usr/bin/env python3
"""Offline rendering of native PhysX rigid-link states with the existing meshes.

No physics stepping. Robot geom transforms are reconstructed directly from
recorded native link poses; MuJoCo is used as a rasterizer/model asset loader.
"""
import argparse
import json
import os
from pathlib import Path

os.environ.setdefault('MUJOCO_GL','egl')
import imageio.v2 as imageio
import mujoco
import numpy as np
from PIL import Image,ImageDraw

def render(directory, overview=False):
    report=json.loads((directory/'report.json').read_text())
    with np.load(directory/'rollout.npz') as data:states=dict(data)
    model_file=directory.parent/'source/tianji_wuji2_file_meshes.xml'
    m=mujoco.MjModel.from_xml_path(str(model_file));d=mujoco.MjData(m)
    links=report['result']['native_link_names']
    body_to_link={m.body(name).id:i for i,name in enumerate(links)}
    local_rotation=[]
    for quat in m.geom_quat:
        mat=np.zeros(9);mujoco.mju_quat2Mat(mat,quat);local_rotation.append(mat.reshape(3,3))
    m.geom_rgba[m.geom('right_blade_visual').id,3]=.35
    m.vis.global_.offwidth=960;m.vis.global_.offheight=720
    camera=mujoco.MjvCamera()
    camera.lookat[:]=[.15,0.,.35] if overview else [.43,-.005,.31]
    camera.distance,camera.azimuth,camera.elevation=(1.45,135,-20) if overview else (.58,135,-25)
    option=mujoco.MjvOption();option.geomgroup[2]=0
    movie=directory/('overview.mp4' if overview else 'chopping.mp4')
    frames=len(states['qpos']);records=report['steps']
    with mujoco.Renderer(m,height=720,width=960) as renderer,imageio.get_writer(movie,fps=25) as writer:
        for frame in range(0,frames,2):
            d.qpos[:]=states['qpos'][frame];d.qvel[:]=states['qvel'][frame]
            mujoco.mj_fwdPosition(m,d)
            native=states['native_links'][frame]
            rotation={}
            for body,i in body_to_link.items():
                mat=np.zeros(9);mujoco.mju_quat2Mat(mat,native[i,[6,3,4,5]])
                rotation[body]=mat.reshape(3,3)
                d.xpos[body]=native[i,:3];d.xmat[body]=mat
            for geom,body in enumerate(m.geom_bodyid):
                if body in body_to_link:
                    d.geom_xpos[geom]=d.xpos[body]+rotation[body]@m.geom_pos[geom]
                    d.geom_xmat[geom]=(rotation[body]@local_rotation[geom]).ravel()
            renderer.update_scene(d,camera=camera,scene_option=option)
            picture=Image.fromarray(renderer.render());draw=ImageDraw.Draw(picture)
            r=records[frame];hand=r['hand']
            draw.rectangle((0,0,960,80),fill=(15,20,25))
            draw.text((10,7),'ISAAC / PHYSX NATIVE DYNAMICS | '+r['phase'],fill='white')
            draw.text((10,29),f"Cuts {r['cuts']}/9 | Regrasps {hand['completed']}/3 | "
                      f"drift {hand['max_drift_mm']:.2f} mm | loads {np.round(hand['loads_n'],2)} N",fill='white')
            draw.text((10,51),'Recorded native link poses | offline MuJoCo rendering | rigid food, no slicing',fill='white')
            writer.append_data(np.asarray(picture))
            if frame==0:picture.save(directory/('overview_initial.png' if overview else 'initial.png'))
            if frame>=frames-2:picture.save(directory/('overview_final.png' if overview else 'final.png'))
    print(movie,flush=True)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory',type=Path);parser.add_argument('--overview',action='store_true')
    args=parser.parse_args();render(args.directory,args.overview)
