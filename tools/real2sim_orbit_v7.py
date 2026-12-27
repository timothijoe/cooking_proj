"""360-degree showcase of the V7 fit. Hide studio walls only in this render."""
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET
import mujoco as mj
import numpy as np
import cv2

p=Path('local/research/experiments/real2sim-joint-v7')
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

def frame(shot, t):
    if shot == 0:
        a,e,r,x,z=136+360*t,-18+7*np.sin(t*2*np.pi),3.32,.31,.67
    else:
        start,end=shots[shot-1]
        t=t*t*(3-2*t)
        a,e,r,x,z=(1-t)*np.array(start)+t*np.array(end)
    cam.lookat[:]=[x,0,z]
    cam.azimuth,cam.elevation,cam.distance=a,e,r
    ren.update_scene(d,camera=cam)
    return ren.render()

shots=[
    ((120,22,.52,.105,1.39),(219,9,.45,.105,1.39)),
    ((122,5,.34,0,1.123),(158,-24,.365,0,1.185)),
    ((59,-36,1.6,0,.15),(-22,-45,1.6,0,.14)),
]
with mj.Renderer(m,1080,1920) as ren:
    preview=np.vstack([np.hstack([cv2.resize(frame(j,t),(384,216),interpolation=cv2.INTER_AREA)
                          for t in (0,.5,1)]) for j in range(1,4)])
    cv2.imwrite(str(p/'closeups.jpg'),preview[:,:,::-1])
    args=['local/runtime/bin/ffmpeg','-loglevel','error','-y','-f','rawvideo','-pix_fmt','rgb24',
          '-s','1920x1080','-r','30','-i','-','-vcodec','libx264','-threads','8',
          '-preset','veryfast','-crf','16','-pix_fmt','yuv420p','-movflags','+faststart',
          str(p/'V7-360.mp4')]
    with subprocess.Popen(args,stdin=subprocess.PIPE) as enc:
        for j,n in enumerate([720,150,150,150]):
            for i in range(n):
                enc.stdin.write(frame(j,i/(n if j==0 else n-1)).tobytes())
        enc.stdin.close()
        assert enc.wait()==0
v=cv2.VideoCapture(str(p/'V7-360.mp4'))
assert v.get(cv2.CAP_PROP_FPS)==30
samples=[]
i=0
while True:
    ok,img=v.read()
    if not ok:
        break
    if i in [0,90,180,270,360,450,540,630,719,790,882,950,1015,1080,1169]:
        samples.append(cv2.resize(img,(320,180),interpolation=cv2.INTER_AREA))
    i+=1
assert i==1170
cv2.imwrite(str(p/'preview.jpg'),np.vstack([np.hstack(samples[k:k+3]) for k in range(0,15,3)]))
