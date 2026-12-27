"""360-degree showcase of the V5 fit. Hide studio walls only in this render."""
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET
import mujoco as mj
import numpy as np
import cv2

p=Path('local/research/experiments/real2sim-align-v5')
tree=ET.parse(p/'station.xml')
compiler=tree.find('compiler')
compiler.set('meshdir',str((p/compiler.get('meshdir')).resolve()))
world=tree.find('worldbody')
for geom in world.findall('geom'):
    if geom.get('name') in ('Prep station part47','Prep station part48','Prep station part49'):
        world.remove(geom)
ET.SubElement(world,'geom',type='plane',size='0 0 .1',pos='0 0 -.001',rgba='.26 .32 .39 1')
for light in world.findall('light'):
    light.set('diffuse','.16 .16 .16')
    light.set('specular','.08 .08 .08')
ET.SubElement(world,'light',pos='1 -1 3',dir='-.32 .35 -1',directional='false',cutoff='50',exponent='1',diffuse='.43 .42 .41',specular='.22 .22 .22')
ET.SubElement(tree.find('visual'),'headlight',ambient='.29 .30 .32',diffuse='.19 .19 .2',specular='.12 .12 .12')
ET.SubElement(tree.find('visual'),'rgba',haze='.26 .32 .39 1')
ET.SubElement(tree.find('asset'),'texture',type='skybox',builtin='gradient',rgb1='.045 .075 .12',rgb2='.26 .32 .39',width='512',height='512')
m=mj.MjModel.from_xml_string(ET.tostring(tree.getroot(),encoding='unicode'))
d=mj.MjData(m)
mj.mj_forward(m,d)
cam=mj.MjvCamera()
mj.mjv_defaultCamera(cam)
def render(t):
    cam.lookat[:]=[.31,0,.65]
    cam.azimuth=136+360*t
    cam.elevation=-18+7*np.sin(t*2*np.pi)
    cam.distance=3.26
    ren.update_scene(d,camera=cam)
    return ren.render()

with mj.Renderer(m,1080,1920) as ren:
    preview=np.vstack([np.hstack([cv2.resize(render(j/12),(384,216)) for j in range(i,i+3)]) for i in range(0,12,3)])
    cv2.imwrite(str(p/'orbit.jpg'),preview[:,:,::-1])
    enc=subprocess.Popen(['local/runtime/bin/ffmpeg','-loglevel','error','-y','-f','rawvideo','-pix_fmt','rgb24','-s','1920x1080','-r','30','-i','-','-vcodec','libx264','-threads','8','-preset','veryfast','-crf','16','-pix_fmt','yuv420p','-movflags','+faststart',str(p/'V5-360.mp4')],stdin=subprocess.PIPE)
    for i in range(720):
        enc.stdin.write(render(i/720).tobytes())
    enc.stdin.close()
    assert enc.wait()==0
