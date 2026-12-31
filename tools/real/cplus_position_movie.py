"""Render saved MuJoCo states. Run after tools.real.cplus_position_sim."""
import os
import subprocess
import sys
from functools import lru_cache

os.environ.setdefault('MUJOCO_GL','egl')
import mujoco as mj
import numpy as np
from .cplus_position_sim import DEST, scene
from cooking.real.resources import PROJECT

sys.path.append('/usr/lib/python3/dist-packages')
from PIL import Image, ImageDraw, ImageFont

COLORS = ['#44e1bd','#ffb35e','#c3a4ff']
INK, SUB, LINE = '#f2f7fd','#a7c0d7','#294459'


@lru_cache(None)
def font(size, bold):
    name = 'Bold' if bold else 'Regular'
    return ImageFont.truetype('/usr/share/fonts/opentype/noto/NotoSansCJK-'+name+'.ttc',size,index=2)


def main(preview=False):
    m,d = scene(None,None,position=True)
    frames = np.load(DEST/'one.npz')
    a,q = frames['samples'],frames['qpos']
    d.qpos[:] = q[0]
    mj.mj_forward(m,d)
    m.vis.global_.offwidth=840
    m.vis.global_.offheight=540
    m.vis.quality.offsamples=4
    m.vis.headlight.ambient[:]=.58
    m.vis.headlight.diffuse[:]=.73
    names = ['index','middle','ring']
    for name,c in zip(names,COLORS):
        skin = mj.mj_name2id(m,mj.mjtObj.mjOBJ_SKIN,'r_'+name+'_finger_distal_nail_cap')
        if skin>=0:
            m.skin_rgba[skin,:3] = [int(c[j:j+2],16)/255 for j in [1,3,5]]
    cam = mj.MjvCamera()
    cam.azimuth,cam.elevation,cam.distance = 294,-11,.137
    cam.lookat[:] = np.mean([d.body('r_'+s+'_finger_tip').xpos for s in names],axis=0)+[.010,.004,.017]
    ffmpeg = PROJECT/'local/runtime/bin/ffmpeg'
    if not preview:
        proc = subprocess.Popen([str(ffmpeg),'-v','error','-y','-f','rawvideo','-s','1440x840',
                  '-pix_fmt','rgb24','-r','25','-i','-','-c:v','libx264','-threads','4','-crf','16',
                  '-preset','fast','-pix_fmt','yuv420p','-movflags','+faststart',str(DEST/'exchange.mp4')],
                  stdin=subprocess.PIPE)
    with mj.Renderer(m,540,840) as ren:
        for stride in ([4] if preview else [8,4]):
            seq = [442] if preview else [0]*12+list(range(0,len(a),stride))+[len(a)-1]*22
            for i in seq:
                row = a[i]
                im = Image.new('RGB',(1440,840),'#0a1a29')
                g = ImageDraw.Draw(im)
                def label(x,y,s,size=20,color=INK,bold=False,anchor='lm'):
                    g.text((x,y),s,font=font(size,bold),fill=color,anchor=anchor)
                label(34,51,'C+   /   右臂与三指悬空倒手',34,INK,True)
                label(1402,51,'MuJoCo    •    位置跟随仿真    /    '+('原速' if stride==8 else '0.5 倍速回放'),23,SUB,False,'rm')
                g.line((34,94,1406,94),LINE,2)
                group = '食指' if row[1]==0 else '中指与无名指'
                state = '等待按下 X' if i<40 else '完成，五指回到 C+' if not row[18] else group+('抬起' if row[2]<20 else '换位' if row[2]<80 else '落下')
                label(36,136,state,26,INK,True)
                label(870,136,f'腕部后退   {max(0.,row[4]):.2f} / 5.00 mm',23,COLORS[0],True,'rm')
                d.qpos[:]=q[i]
                mj.mj_forward(m,d)
                ren.update_scene(d,camera=cam)
                im.paste(Image.fromarray(ren.render()),(34,176))
                label(923,136,'指尖轨迹放大',24,INK,True)
                label(1406,136,'相对起点  /  mm',18,SUB,False,'rm')
                for j,(name,c) in enumerate(zip(['食指','中指','无名指'],COLORS)):
                    y = 198+185*j
                    x0,y0 = 948,y+130
                    label(924,y,name,22,c,True)
                    dx,dz = row[9+j],row[12+j]
                    label(1405,y,f'后退 {max(dx,0):.2f}     抬高 {max(dz,0):.2f}',19,INK,False,'rm')
                    for k in range(6):
                        x = x0+k*85
                        g.line((x,y0,x,y0-84),LINE,1)
                        label(x,y0+18,str(k),15,SUB,False,'mm')
                    for k in [0,3]:
                        g.line((x0,y0-k*28,x0+425,y0-k*28),LINE,2)
                        label(x0-14,y0-k*28,str(k),15,SUB,False,'rm')
                    points = list(zip(x0+85*a[:i+1,9+j],y0-28*a[:i+1,12+j]))
                    if len(points)>1:
                        g.line(points,c,4)
                    x,y = points[-1]
                    g.ellipse((x-7,y-7,x+7,y+7),c,INK,2)
                g.line((34,752,1406,752),LINE,5)
                g.line((34,752,34+1372*i/(len(a)-1),752),COLORS[0],5)
                label(34,793,'按住 RB，单击 X 一次     /     食指先走，中指与无名指再一起走。手腕每段后退 2.5 mm。',21,SUB)
                label(1406,793,f'{max(0.,min(2.91,row[0]-.2)):.2f}  /  2.91 s',22,INK,True,'rm')
                if preview:
                    im.save(DEST/'preview.png')
                else:
                    proc.stdin.write(im.tobytes())
    if not preview:
        proc.stdin.close()
        if proc.wait():
            raise RuntimeError('视频编码失败')


if __name__=='__main__':
    main('--preview' in sys.argv)
