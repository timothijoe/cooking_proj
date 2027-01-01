"""Three fixed views of saved expert physics. V6 skin is display only."""
import argparse
from concurrent.futures import ProcessPoolExecutor
import copy
import hashlib
import json
from pathlib import Path
import subprocess
from xml.etree import ElementTree as E
import mujoco as mj
import numpy as np
from PIL import Image,ImageDraw,ImageFont
from scipy.spatial.transform import Rotation

from cooking.sim2real.potato_expert import PHASES

ROOT=Path('local/research/experiments/flat_hover_01/simulation').resolve()
POTATO=Path('local/research/experiments/potato_mesh_165235_v2').resolve()
W,H=1600,1000
COLORS=['#79d6ff','#70e3b0','#cba0ff']
LABELS=['食指','中指','无名指']
NAMES=['逐指探触','抬指与卸载','腕指协调横移','慢速落指','确认支撑','八轮完成','停止 / 未完成']


def quat(R):return ' '.join(map(str,Rotation.from_matrix(R).as_quat()[[3,0,1,2]]))

def scene():
    root=E.fromstring('<mujoco><compiler angle="radian"/><visual><global offwidth="1100" offheight="800"/><quality offsamples="1" shadowsize="1024"/><map znear=".001" zfar="15"/><headlight ambient=".45 .45 .48" diffuse=".55 .52 .48" specular=".10 .10 .10"/></visual><statistic extent=".5"/><asset/><worldbody/></mujoco>')
    old=E.parse(ROOT/'v6.xml').getroot()
    world=root.find('worldbody');asset=root.find('asset')
    hand=copy.deepcopy(old.find(".//body[@name='r_mount']"))
    hand.set('mocap','true');hand.set('pos','0 0 0');hand.set('quat','1 0 0 0')
    for g in hand.iter('geom'):g.set('contype','0');g.set('conaffinity','0')
    world.append(hand)
    for g in old.find('asset'):
        if g.get('name','').startswith(('r_','wuji_')):asset.append(copy.deepcopy(g))
    root.append(copy.deepcopy(old.find('deformable')))
    for g in root.iter():
        if 'file' in g.attrib:g.set('file',str(ROOT/g.get('file')))
    E.SubElement(asset,'texture',name='boardtex',type='2d',builtin='checker',width='512',height='512',rgb1='.13 .19 .23',rgb2='.16 .23 .28')
    E.SubElement(asset,'material',name='boardmat',texture='boardtex',texrepeat='12 12',reflectance='0')
    E.SubElement(world,'geom',type='plane',size='.3 .3 .01',material='boardmat',group='1')
    E.SubElement(world,'light',pos='-.15 -.1 .4',dir='.3 .2 -1',diffuse='.65 .60 .55',castshadow='true')
    E.SubElement(asset,'texture',name='spudtex',type='2d',file=str(POTATO/'spud.png'))
    E.SubElement(asset,'material',name='spudmat',texture='spudtex',specular='.25',shininess='.2')
    E.SubElement(asset,'mesh',name='spudmesh',file=str(POTATO/'potato.obj'))
    fruit=E.SubElement(world,'body',name='visual_potato',mocap='true')
    E.SubElement(fruit,'geom',type='mesh',mesh='spudmesh',material='spudmat',contype='0',conaffinity='0',group='1')
    m=mj.MjModel.from_xml_string(E.tostring(root,encoding='unicode'))
    d=mj.MjData(m);mj.mj_forward(m,d)
    return m,d,d.body('r_wrist').xpos.copy(),d.body('r_wrist').xmat.reshape(3,3).copy()


def camera(az,el,distance,center):
    c=mj.MjvCamera();c.azimuth=az;c.elevation=el;c.distance=distance;c.lookat[:]=center
    return c


def font(n):return ImageFont.truetype('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc',n,index=2)
FONTS={n:font(n) for n in (18,20,22,24,28,32)}

def label(draw,xy,s,n=22,color='#e7eff5'):draw.text(xy,s,font=FONTS[n],fill=color)


class Video:
    def __init__(self,folder):
        self.folder=folder;self.a=dict(np.load(folder/'trace.npz'))
        self.report=json.loads((folder/'report.json').read_text())
        self.phys=mj.MjModel.from_xml_path(str((folder/'scene.xml').resolve()));self.p=mj.MjData(self.phys)
        self.m,self.d,self.local,self.rot=scene()
        self.renderer=mj.Renderer(self.m,690,1000)
        self.small=mj.Renderer(self.m,330,540)
        self.views=[(20,120,1000,690,'低角度 · 落指与离面',camera(90,-10,.24,[-.003,.024,.060])),
                    (1040,120,540,330,'斜视 · 腕部高度与倾角',camera(40,-24,.36,[-.005,.05,.10])),
                    (1040,480,540,330,'俯视 · 三指交替与落点',camera(90,-86,.28,[-.005,.035,.065]))]
        self.option=mj.MjvOption()
        self.option.geomgroup[:]=[0,1,1,1,1,1]
        self.start=np.flatnonzero(self.a['round']>0)[0] if np.any(self.a['round']>0) else 0

    def frame(self,i):
        a=self.a;m,d=self.m,self.d
        self.p.qpos[:]=a['qpos'][i];mj.mj_forward(self.phys,self.p)
        target=self.p.body('r_wrist')
        R=target.xmat.reshape(3,3)@self.rot.T
        d.mocap_pos[0]=target.xpos-R@self.local
        d.mocap_quat[0]=Rotation.from_matrix(R).as_quat()[[3,0,1,2]]
        fruit=self.p.body('mandarin')
        d.mocap_pos[1]=fruit.xpos;d.mocap_quat[1]=fruit.xquat
        d.qpos[:]=a['qpos'][i,4:24]
        mj.mj_forward(m,d)
        im=Image.new('RGB',(W,H),'#0a1723');draw=ImageDraw.Draw(im)
        label(draw,(24,20),'土豆八轮倒手  /  本体感知专家策略',32)
        label(draw,(24,67),'MIT_V2 形式阻抗 · 修正版土豆 · 固定三机位 · 1× 原速',22,'#a2bed1')
        r=int(a['round'][i]);h=int(a['half'][i]);phase=int(a['phase'][i])
        label(draw,(1040,23),f'{r:02d} / 08 轮   '+NAMES[phase],28,'#ffc478')
        label(draw,(1040,68),f"t = {a['t'][i]:.2f} s    退腕 {a['wrist'][i,0]*1000:.1f} / 40 mm",22)
        for x,y,w,height,title,cam in self.views:
            renderer=self.renderer if w==1000 else self.small
            renderer.update_scene(d,camera=cam,scene_option=self.option)
            if w!=1000:renderer.scene.flags[mj.mjtRndFlag.mjRND_SHADOW]=False
            image=Image.fromarray(renderer.render())
            # Preserve the camera aspect via centered crop before resize.
            desired=w/height;sw,sh=image.size
            if sw/sh>desired:
                cw=round(sh*desired);image=image.crop(((sw-cw)//2,0,(sw+cw)//2,sh))
            else:
                ch=round(sw/desired);image=image.crop((0,(sh-ch)//2,sw,(sh+ch)//2))
            im.paste(image.resize((w,height),Image.Resampling.LANCZOS),(x,y))
            draw.rectangle((x+8,y+8,x+min(w-8,365),y+44),fill='#102536')
            label(draw,(x+17,y+12),title,20)
        z=a['wrist'][i,1]*1000;pitch,roll=np.degrees(a['wrist'][i,2:])
        label(draw,(25,822),f'腕部：高度偏移 {z:+.2f} mm    俯仰 {pitch:+.2f}°    侧倾 {roll:+.2f}°',24)
        for j in range(3):
            x=25+520*j
            ready=bool(a['ready'][i,j])
            role=('探触' if phase==0 else '保持' if phase in (4,5,6) else '换位' if a['moving'][i,j] else '支撑')
            label(draw,(x,865),LABELS[j]+f' · {role}    '+('受阻已确认' if ready else '未确认'),22,COLORS[j])
            label(draw,(x,900),f"退让线索 {a['estimate'][i,j]:+.2f} mm",22)
            label(draw,(x+240,900),f"参考力 {a['force'][i,j]:.3f} N",22,'#a7bdcb')
        label(draw,(25,954),'策略输入：关节反馈、腕姿、目标历史与空载标定。参考力只用于评估；腕部为理想位置台。',20,'#a7bdcb')
        return im


def render_chunk(args):
    folder,part,ids,fps=args
    v=Video(folder)
    folder.joinpath('video_parts').mkdir(exist_ok=True)
    output=folder/'video_parts'/f'part-{part:02d}.mp4'
    ff=Path('local/runtime/bin/ffmpeg');ff=str(ff) if ff.exists() else 'ffmpeg'
    cmd=[ff,'-v','error','-n','-f','rawvideo','-s',f'{W}x{H}','-pix_fmt','rgb24','-r',str(fps),'-i','-','-an','-c:v','libx264','-threads','1','-crf','18','-pix_fmt','yuv420p','-movflags','+faststart',str(output)]
    proc=subprocess.Popen(cmd,stdin=subprocess.PIPE)
    for n,i in enumerate(ids):
        frame=v.frame(i);proc.stdin.write(frame.tobytes())
        if n%100==0:print('render part',part,n,'/',len(ids),flush=True)
        if n in (0,len(ids)//2,len(ids)-1):frame.save(folder/'video_parts'/f'part-{part:02d}-frame-{n}.jpg')
    proc.stdin.close()
    if proc.wait():raise RuntimeError('ffmpeg failed')
    v.renderer.close();v.small.close()
    return str(output.resolve())


def main():
    p=argparse.ArgumentParser();p.add_argument('folder',type=Path);p.add_argument('--preview',type=int);p.add_argument('--fps',type=int,default=25);p.add_argument('--workers',type=int,default=8)
    opt=p.parse_args()
    if opt.preview is not None:
        v=Video(opt.folder)
        v.frame(min(opt.preview,len(v.a['t'])-1)).save(opt.folder/'preview.jpg')
        v.renderer.close();v.small.close();return
    t=np.load(opt.folder/'trace.npz')['t']
    ids=np.searchsorted(t,np.arange(0,t[-1],1/opt.fps)).clip(0,len(t)-1)
    jobs=[(opt.folder,k,chunk,opt.fps) for k,chunk in enumerate(np.array_split(ids,opt.workers)) if len(chunk)]
    with ProcessPoolExecutor(max_workers=opt.workers) as pool:
        paths=list(pool.map(render_chunk,jobs))
    listing=opt.folder/'video_parts'/'concat.txt'
    listing.write_text(''.join("file '"+p+"'\n" for p in paths))
    ff=Path('local/runtime/bin/ffmpeg');ff=str(ff) if ff.exists() else 'ffmpeg'
    subprocess.run([ff,'-v','error','-n','-f','concat','-safe','0','-i',str(listing),'-c','copy','-movflags','+faststart',str(opt.folder/'three_view.mp4')],check=True)
    (opt.folder/'video.json').write_text(json.dumps(dict(frames=len(ids),fps=opt.fps,width=W,height=H,speed=1,trace_sha256=hashlib.sha256((opt.folder/'trace.npz').read_bytes()).hexdigest(),indices=ids.tolist()),indent=2))

if __name__=='__main__':main()
