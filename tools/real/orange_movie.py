"""Render synchronized recorded poses only. Requires ModernGL EGL, Pillow and ffmpeg."""
import argparse
import json
from pathlib import Path
import subprocess
from functools import lru_cache

import moderngl as gl
import numpy as np
import trimesh
from PIL import Image, ImageDraw, ImageFont

from cooking.assets import LOCAL
from tools.produce import sample
from .orange_roll import CASES, bench

VERT = """#version 330
uniform mat4 pose[28], view;
in vec3 vert, normal, color;
in float idx;
out vec3 P,N,C,local;
flat out int group;
void main(){
    int i=int(idx);
    P=(pose[i]*vec4(vert,1)).xyz;
    N=mat3(pose[i])*normal;
    C=color; local=vert;
    group=i; gl_Position=view*vec4(P,1);
}"""
FRAG = """#version 330
uniform mat4 light;
uniform vec3 eye, sun, fruit;
uniform sampler2DShadow shadow;
in vec3 P,N,C,local;
flat in int group;
out vec4 frag;
float hash(vec3 p){
    p=fract(p*.1031);
    p+=dot(p,p.yxz+33.33);
    return fract((p.x+p.y)*p.z);
}
void main(){
    vec3 c=C, n=normalize(N);
    vec3 q=(light*vec4(P,1)).xyz*.5+.5;
    float d=clamp(dot(n,sun),0.,1.);
    float f=0.;
    float spread=group==27?0.013:0.005;
    for(int i=0;i<24;i++){
        float a=2.399963*float(i);
        vec2 off=vec2(cos(a),sin(a))*sqrt((float(i)+.5)/24.)*spread;
        f+=texture(shadow,q+vec3(off,-.0007-.007*(1.-d)));
    }
    f/=24.;
    float ao=1.;
    if(group==27){
        vec2 grid=abs(fract(P.xy*.1+.5)-.5);
        float l=1.-smoothstep(.002,.016,min(grid.x,grid.y));
        c=vec3(.101,.155,.205)*(1.-.47*l);
        ao=1.-.94*exp(-.00097*dot(P.xy-fruit.xy,P.xy-fruit.xy));
        ao*=.63+.37*(1.-smoothstep(10.,185.,length(P.xy)));
    }else if(group==26){
        c=pow(c,vec3(.78))*vec3(1.14,1.04,.96);
        float grain=hash(floor(local*2.8));
        c*=.89+grain*.22;
        vec3 r=normalize(local-vec3(.58,.13,31.8));
        // A physical-space ink cross, fixed in the fruit frame.
        vec2 mark=vec2(r.x,r.z-.12);
        if(r.y<0. && (length(mark)<.046 ||
          (abs(mark.x)<.012 && abs(mark.y)<.20) ||
          (abs(mark.y)<.012 && abs(mark.x)<.12))) c=vec3(.026,.03,.033);
        if(r.y<0. && abs(length(mark)-.064)<.009)c=vec3(1.,.93,.75);
        ao=.55+.45*smoothstep(0.,15.,P.z);
    }else{
        ao=clamp(.58+.035*(length(P-fruit)-34.),.5,1.);
    }
    vec3 H=normalize(sun+eye);
    float k=group==26?.12:group==27?.04:.32;
    vec3 ambient=vec3(.35,.4,.48)+vec3(.17,.15,.12)*n.z;
    vec3 col=c*(ambient+vec3(.93,.87,.8)*d*(.1+.9*f))*ao;
    col+=k*pow(max(dot(H,n),0.),32.)*f;
    col+=vec3(.15,.19,.25)*pow(1.-abs(clamp(dot(n,eye),-1.,1.)),3.)*max(0.,n.z+.15);
    if(group<26) col+=vec3(.11,.033,.002)*max(0.,-n.z)*max(0.,1.-length(P-fruit)/67.);
    frag=vec4(pow(max(col,vec3(0)),vec3(1./2.2)),1.);
}"""


def unit(x):
    return np.array(x)/np.linalg.norm(x)


def view(eye, center, width, aspect):
    z=unit(eye)
    x=unit(np.cross([0,0,1],z))
    y=np.cross(z,x)
    matrix=np.eye(4)
    matrix[:3,:3]=np.stack((x*2/width,y*2*aspect/width,-z/300))
    matrix[:3,3]=-matrix[:3,:3]@center
    return matrix.astype('f')


def geometry(m,key):
    vertices=[]
    faces=[]
    start=0
    for i in range(28):
        if i<26:
            j=m.geom_dataid[i+1]
            va,fa=m.mesh_vertadr[j],m.mesh_faceadr[j]
            t=trimesh.Trimesh(m.mesh_vert[va:va+m.mesh_vertnum[j]],m.mesh_face[fa:fa+m.mesh_facenum[j]],process=False)
            name=m.body(m.geom_bodyid[i+1]).name
            c=[.64,.71,.77]
            if name.endswith(('proximal','distal')): c=[.115,.148,.18]
            if name.endswith(('sensor_frame','finger_distal')):
                c=([.055,.48,.63] if 'index' in name else [.055,.57,.35] if 'middle' in name
                   else [.53,.22,.74] if 'ring' in name else [.18,.21,.25])
        elif i==26:
            t=sample(key)
            c=np.array(t.visual.vertex_attributes['color'])[:,:3]/255.
        else:
            t=trimesh.Trimesh(np.array([[-1,-1,0],[1,-1,0],[1,1,0],[-1,1,0]]),[[0,1,2],[2,3,0]])
            c=[1.,1.,1.]
        vertices.append(np.c_[t.vertices*1000,t.vertex_normals,np.broadcast_to(c,t.vertices.shape),np.full(len(t.vertices),i)])
        faces.append(t.faces+start)
        start+=len(t.vertices)
    return np.vstack(vertices).astype('f'),np.vstack(faces).astype('i')


class Studio:
    def __init__(self, cfg, slow=False):
        self.slow=slow
        self.ctx=ctx=gl.create_standalone_context(backend='egl')
        ctx.enable(gl.DEPTH_TEST)
        m=bench(cfg['sample'],cfg['mass'],cfg['friction'],cfg['dt'],cfg['offset'])
        v,f=geometry(m,cfg['sample'])
        vb,ib=ctx.buffer(v),ctx.buffer(f)
        self.prog=p=ctx.program(vertex_shader=VERT,fragment_shader=FRAG)
        self.dep=d=ctx.program(vertex_shader=VERT,fragment_shader='#version 330\nvoid main(){}')
        self.mesh=ctx.vertex_array(p,[(vb,'3f 3f 3f 1f','vert','normal','color','idx')],ib)
        self.block=ctx.vertex_array(d,[(vb,'3f 24x 1f','vert','idx')],ib)
        self.shadow=ctx.depth_texture((1536,1536))
        self.shadow.repeat_x=self.shadow.repeat_y=False
        self.sh=ctx.framebuffer(depth_attachment=self.shadow)
        sun=unit([-.42,-.52,1.])
        p['sun'].value=tuple(sun)
        light=view(sun,[0,30,50],340,1)
        for prog,k in [(p,'light'),(d,'view')]:
            prog[k].write(light.T.tobytes())
        self.frames=[]
        cameras = ([(608,504,[-1.,-.62,.32],[0,10,68],177),
                   (608,244,[.04,-1.,.06],[0,1,68],97)] if slow else
                   [(608,504,[.16,-1,.27],[-5,6,65],173),
                   (608,244,[1.1,-1,.14],[0,4,68],111)])
        for w,h,eye,center,span in cameras:
            self.frames.append((ctx.simple_framebuffer((w*2,h*2)),unit(eye),view(eye,center,span,w/h)))
        self.poses=np.tile(np.eye(4,dtype='f'),(28,1,1))

    def render(self,a,i):
        poses=self.poses
        poses[:26,:3,:3]=a['mat'][i].reshape(26,3,3)
        poses[:26,:3,3]=1000*a['pos'][i]
        poses[26,:3,:3]=a['rot'][i].reshape(3,3)
        poses[26,:3,3]=a['origin'][i]*1000
        for prog in (self.prog,self.dep):
            prog['pose'].write(poses.transpose(0,2,1).tobytes())
        self.sh.use()
        self.sh.clear()
        self.block.render()
        self.shadow.use(0)
        p=self.prog
        p['fruit'].value=tuple(a['com'][i]*1000)
        out=[]
        for frame,eye,matrix in self.frames:
            frame.use()
            frame.clear(.14,.19,.25)
            p['eye'].value=tuple(eye)
            p['view'].write(matrix.T.tobytes())
            self.mesh.render()
            im=Image.frombytes('RGB',frame.size,frame.read(), 'raw','RGB',0,-1)
            out.append(im.reduce(2))
        return out


@lru_cache(None)
def font(size,bold=False):
    return ImageFont.truetype('/usr/share/fonts/opentype/noto/NotoSansCJK-'+('Bold' if bold else 'Medium')+'.ttc',size,index=2)


def text(d,x,y,t,size=22,c='#EBF2F9',bold=False,anchor='lm'):
    d.text((x,y),t,font=font(size,bold),fill=c,anchor=anchor)


COLORS=['#6dd2fc','#61deb0','#cf9bfa']
LABELS=['原 C+   ·   基准刚度','原 C+   ·   三指刚度减半','弧形预摆   ·   中指更软']


def compose(studio,records,i,summary=False):
    im=Image.new('RGB',(1920,1080),'#0b141f')
    d=ImageDraw.Draw(im)
    a=records[0]
    stage=int(a['cycle'][i])
    half=int(a['half'][i])
    status=('接近果面' if a['height'][i]>-9 else '静置') if not stage else ('食指换位' if half==1 else '中指与无名指换位' if half else '停稳观察')
    text(d,34,43,'橘子上的连续倒手',36,bold=True)
    text(d,371,46,'V5-B   /   侧视慢放  0.5×' if studio.slow else 'V5-B   /   自由滚动仿真',23,'#95adbf')
    text(d,805,45,('五轮汇总' if summary else f'第 {stage} / 5 轮    {status}' if stage else status),26,'#ffbc66',True)
    text(d,1886,44,f"退腕   {a['retreat'][i]:05.2f} / 25 mm",26,anchor='rm')
    for j,(rec,title) in enumerate(zip(records,LABELS)):
        x=30+626*j
        d.rounded_rectangle((x,83,x+607,1006),12,'#192836')
        text(d,x+18,115,f'0{j+1}',25,'#f9b459',True)
        text(d,x+70,115,title,24,bold=True)
        top,bottom=studio.render(rec,i)
        im.paste(top,(x,149))
        im.paste(bottom,(x,660))
        d.rounded_rectangle((x+7,666,x+92,695),5,'#122132')
        text(d,x+14,680,'指腹特写',17,'#fff')
        for k,(name,color) in enumerate(zip(('食','中','无名'),COLORS)):
            force=rec['force'][i,k]
            xk=x+399+(2-k)*69
            d.rounded_rectangle((xk,106,xk+16,122),5,color if force>.001 else '#374e62')
            text(d,xk+23,114,name,19,color)
        for k,(label,tag,unitname) in enumerate([('水平位移','shift','mm'),('倾角变化','tilt','°')]):
            left=x+18+298*k
            series=rec[tag][399:i+1]
            value=series.max() if summary else series[-1]
            text(d,left,938,('最大' if summary else '')+label,19,'#b2c6d6')
            text(d,left+266,937,f'{value:.2f} {unitname}',26,'#fff',True,'rm')
            d.line((left,990,left+265,990),fill='#435366',width=1)
            if len(series)>1:
                every=max(1,len(series)//450)
                d.line([(left+n*265/(len(rec[tag])-400),990-min(31,v*(8 if k==0 else 6.5)))
                        for n,v in enumerate(series) if n%every==0],fill=('#65ccf1' if k==0 else '#ffc070'),width=2)
    text(d,36,1042,'果皮十字随橘子转动    /    彩色方块亮起代表该指接触    /    曲线从接近前开始记录',21,'#acc1d2')
    text(d,1886,1042,'固定机位     ·     模型质量 190 g     ·     每轮 5 mm',21,'#acc1d2',anchor='rm')
    return im


if __name__=='__main__':
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument('folder',type=Path)
    cli.add_argument('--still',type=int)
    cli.add_argument('--slow',action='store_true')
    opt=cli.parse_args()
    cfg=json.loads((opt.folder/'summary.json').read_text())['settings']
    records=[dict(np.load(opt.folder/(case+'.npz'))) for case in CASES]
    studio=Studio(cfg,opt.slow)
    if opt.still is not None:
        compose(studio,records,opt.still).save(opt.folder/'preview.png')
    else:
        pipe=subprocess.Popen([str(LOCAL/'runtime/bin/ffmpeg'),'-v','error','-n','-f','rawvideo','-s','1920x1080',
          '-pix_fmt','rgb24','-r','30','-i','-','-vcodec','libx264','-threads','8','-crf','16','-pix_fmt','yuv420p',
          '-movflags','+faststart',str(opt.folder/('orange-v5b-slow.mp4' if opt.slow else 'orange-v5b.mp4'))],stdin=subprocess.PIPE)
        start=np.flatnonzero(records[0]['cycle'])[0]-60 if opt.slow else 399
        for i in np.arange(start,len(records[0]['t']), (100 if opt.slow else 200)/30).astype(int):
            frame=compose(studio,records,i)
            pipe.stdin.write(frame.tobytes())
        frame=compose(studio,records,len(records[0]['t'])-1,True)
        frame.save(opt.folder/('summary-slow.png' if opt.slow else 'summary.png'))
        for _ in range(75):
            pipe.stdin.write(frame.tobytes())
        pipe.stdin.close()
        if pipe.wait():
            raise RuntimeError('video encoding failed')
