"""Offline render of the complete OMI A-series. Run replay.py first."""
import json
import subprocess
import sys
from functools import lru_cache
from pathlib import Path

import mujoco as mj
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from .replay import OUT, model
from .resources import LOCAL

DEST = LOCAL / 'media/videos/omi_right'
BG, TILE, GRID = '#0b121e', '#131f2f', '#29394c'
WHITE, GREY = '#edf4ff', '#a1b5ca'
REAL, SIM, PINK = '#50dec9', '#ffb75b', '#cb9aff'
COLORS = [PINK, '#77baff', '#f583a5']
W,H,FPS = 1600,900,24


@lru_cache(None)
def font(size,bold):
    f = 'Bold' if bold else 'Regular'
    return ImageFont.truetype(f'/usr/share/fonts/opentype/noto/NotoSansCJK-{f}.ttc',size,index=2)


def label(p,x,y,s,size=21,color=WHITE,bold=False,anchor='lm'):
    p.text((x,y),s,font=font(size,bold),fill=color,anchor=anchor)


def card(p,box):
    p.rounded_rectangle(box,18,TILE,outline=GRID,width=1)


def chart(p,y,t,lines,colors,maximum,low=0):
    h=127
    for u in [0,.5,1]:
        Y=y+h*(1-u)
        p.line((1130,Y,1534,Y),GRID,2)
        label(p,1118,Y,f'{low+(maximum-low)*u:.2f}',15,GREY,anchor='rm')
    for line,c in zip(lines,colors):
        coords=np.column_stack((1130+404*t/t[-1],y+h*(maximum-line)/(maximum-low)))
        p.line([tuple(x) for x in coords],c,3)


def layout(k,a,speed,count):
    im=Image.new('RGB',(W,H),BG)
    p=ImageDraw.Draw(im)
    label(p,43,49,'腕指联动   /   右手悬空回撤',35,WHITE,True)
    label(p,1554,47,f'WUJI  HAND  2    /    A  方案      •      {k:02d}  /  {count:02d}',22,GREY,True,'rm')
    for j,(c,title,sub) in enumerate([(REAL,'真机反馈重建','实测腕位移  +  编码器关节角'),(SIM,'MuJoCo 动力学','参考腕位移  +  关节目标驱动')]):
        x=40+505*j
        card(p,(x,100,x+485,715))
        p.rounded_rectangle((x+22,125,x+29,153),3,c)
        label(p,x+44,138,title,27,c,True)
        label(p,x+23,178,sub,19,GREY)
        label(p,x+23,680,'腕部回撤',20,GREY)
    card(p,(1050,100,1560,393))
    card(p,(1050,410,1560,715))
    label(p,1075,138,'腕部轴向位移',24,WHITE,True)
    label(p,1533,138,'mm',19,GREY,anchor='rm')
    label(p,1075,448,'指尖相对手腕的三维偏差',24,WHITE,True)
    label(p,1533,448,'mm',19,GREY,anchor='rm')
    t=a['t']
    hi=max(.5,np.ceil(max(a['actual'].max(),a['ref'].max())*2)/2)
    chart(p,173,t,[a['ref'],a['actual']],[SIM,REAL],hi,-.2)
    chart(p,489,t,a['diff'].T,COLORS,max(.5,np.ceil(a['diff'].max()*2)/2))
    for i,n in enumerate(['食指','中指','无名指']):
        label(p,1076+i*157,662,n,19,COLORS[i])
    label(p,41,820,'关节反馈经同一手模重建   /   腕部仅回放轴向位移   /   指尖偏差由模型计算',20,GREY)
    label(p,1557,820,f'原始时长  {t[-1]:.2f} s     ·     {speed}× 回放',20,GREY,anchor='rm')
    p.line((40,864,1560,864),GRID,5)
    return im


def frame(m,d,renderer,canvas,a,i,elapsed):
    im=canvas.copy()
    p=ImageDraw.Draw(im)
    for j,(q,z,c) in enumerate([(a['q'],a['actual'],REAL),(a['sim'],a['ref'],SIM)]):
        x=40+505*j
        # Map logged withdrawal to wrist +Z for display only.
        m.body('r_mount').pos[2]=z[i]/1000
        d.qpos[:]=q[i]
        mj.mj_forward(m,d)
        renderer.update_scene(d,camera='cam')
        pix=renderer.render()
        mask=Image.fromarray(pix.max(2)).point(lambda v:min(255,v*12))
        im.paste(Image.fromarray(pix),(x+9,192),mask)
        label(p,x+460,678,f'{z[i]:.3f}  mm',30,c,True,'rm')
    t=a['t']; u=t[i]/t[-1]; X=1130+404*u
    for y in (173,489):
        p.line((X,y,X,y+127),WHITE,2)
    label(p,1076,347,f"反馈  {a['actual'][i]:.3f}",21,REAL,True)
    label(p,1300,347,f"参考  {a['ref'][i]:.3f}",21,SIM,True)
    for j,v in enumerate(a['diff'][i]):
        label(p,1147+j*157,662,f'{v:.3f}',20,WHITE,True)
    st='X    食指阶段' if a['stage'][i]==0 else 'Y    中指与无名指阶段'
    label(p,42,763,st,24,WHITE,True)
    label(p,521,763,f"腕部差值    {a['actual'][i]-a['ref'][i]:+.3f} mm",23,WHITE)
    label(p,1000,763,f"三指关节 RMSE    {np.sqrt(np.mean(a['angle'][i]**2)):.3f}°",22,WHITE)
    label(p,1556,763,f'{elapsed:05.2f} s',24,WHITE,True,'rm')
    p.line((40,864,40+1520*u,864),REAL,5)
    return im


def summary(rows,arrays):
    im=Image.new('RGB',(W,H),BG); p=ImageDraw.Draw(im)
    label(p,55,59,'腕指联动   /   全部记录对照',36,WHITE,True)
    label(p,1540,58,'MUJOCO    /    A  方案',21,GREY,True,'rm')
    diff=np.concatenate([a['diff'] for a in arrays])
    angle=np.concatenate([a['angle'] for a in arrays])
    wrist=np.concatenate([a['actual']-a['ref'] for a in arrays])
    for j,(n,v,c) in enumerate([('腕部平均绝对差',f'{abs(wrist).mean():.3f} mm',REAL),
           ('三指关节 RMSE',f'{np.sqrt((angle**2).mean()):.3f}°',SIM),
           ('指尖平均偏差',f'{diff.mean():.3f} mm',PINK),
           ('指尖峰值偏差',f'{diff.max():.3f} mm',PINK)]):
        x=54+376*j
        card(p,(x,108,x+355,230))
        label(p,x+22,141,n,20,GREY)
        label(p,x+22,193,v,34,c,True)
    xs=[70,250,470,723,1005,1270,1510]
    for i,s in enumerate(['记录','时长 / s','腕部末值','参考末值','关节 RMSE','指尖均值','指尖峰值']):
        label(p,xs[i],275,s,20,GREY,anchor='rm' if i else 'lm')
    for k,r in enumerate(rows,1):
        y=280+42*k
        if k in (5,6,9): p.rounded_rectangle((54,y-19,1538,y+20),7,TILE)
        vals=[f'{k:02d}',f"{r['seconds']:.2f}",f"{r['wrist_final_mm']:.3f}",f"{r['ref_final_mm']:.3f}",
              f"{r['angle_rmse_deg']:.3f}°",f"{r['tip_mean_mm']:.3f}",f"{r['tip_max_mm']:.3f}"]
        for i,s in enumerate(vals):
            label(p,xs[i],y,s,21,[GREY,WHITE,REAL,SIM,WHITE,PINK,PINK][i],True,'rm' if i else 'lm')
    label(p,56,794,'位移单位 mm    /    指尖按腕坐标系比较    /    汇总按采样点统计，含等待与提前结束片段',21,WHITE)
    label(p,56,842,'腕部对比使用记录的参考值和反馈值。手指采用无重力 PD 近似，未辨识电机摩擦和延迟。',20,GREY)
    return im


def main():
    DEST.mkdir(parents=True,exist_ok=True)
    rows=json.loads((OUT/'metrics.json').read_text())
    arrays=[dict(np.load(OUT/f'trial_{k:02d}.npz')) for k in range(1,len(rows)+1)]
    end=summary(rows,arrays)
    end.save(DEST/'summary.png')
    m=model();d=mj.MjData(m)
    for j in range(m.ngeom):
        name=m.body(m.geom_bodyid[j]).name
        m.geom_rgba[j,:3]=(.62,.70,.79) if 'wrist' in name else (.70,.74,.78)
        if 'mount' in name: m.geom_rgba[j,:3]=(.28,.36,.47)
        if 'sensor_frame' in name:
            m.geom_rgba[j,:3]=(.33,.43,.56)
            for f,col in zip(('index','middle','ring'),COLORS):
                if f in name: m.geom_rgba[j,:3]=np.frombuffer(bytes.fromhex(col[1:]),dtype=np.uint8)/320.
    m.vis.headlight.diffuse[:]=.32
    preview='--preview' in sys.argv
    if not preview:
        enc=subprocess.Popen([str(LOCAL/'runtime/bin/ffmpeg'),'-loglevel','error','-y','-f','rawvideo',
           '-s',f'{W}x{H}','-pix_fmt','rgb24','-r',str(FPS),'-i','-','-c:v','libx264','-preset','veryfast',
           '-threads','6','-crf','16','-pix_fmt','yuv420p','-movflags','+faststart',str(DEST/'omi_replay.mp4')],stdin=subprocess.PIPE)
    with mj.Renderer(m,width=466,height=450) as renderer:
        count=0
        for k,a in enumerate(arrays,1):
            if preview and k!=5: continue
            speed=2 if k in (5,9) else 4
            canvas=layout(k,a,speed,len(rows))
            t=a['t']
            print(k,count/FPS,flush=True)
            for tm in ([19.] if preview else np.linspace(0,t[-1],round(FPS*t[-1]/speed))):
                i=np.argmin(abs(t-tm))
                pic=frame(m,d,renderer,canvas,a,i,t[i])
                if preview:
                    pic.save(DEST/'preview.png');return
                enc.stdin.write(pic.tobytes());count+=1
            for _ in range(18 if k in (5,6,9) else 6):
                enc.stdin.write(pic.tobytes());count+=1
        for _ in range(FPS*7): enc.stdin.write(end.tobytes())
        enc.stdin.close()
        assert enc.wait()==0
        print('frames',count+FPS*7)


if __name__=='__main__':
    main()
