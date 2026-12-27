"""Compare projected and annotated coordinates on identical archived crops."""
from PIL import Image, ImageDraw, ImageFont
import json
import numpy as np
from real2sim_joint_v7 import out, socket, floor, keys

data=json.loads((out/'metrics.json').read_text())['views']
im=Image.new('RGB',(1040,1120),'#101a24')
d=ImageDraw.Draw(im)
font=ImageFont.truetype('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc',21,index=2)
def text(x,y,msg,color='white'):
    d.text((x,y),msg,font=font,fill=color,anchor='lm')
text(20,27,'同一实拍局部放大 3 倍    /    白色十字为人工标注，彩色圆圈为模型投影    /    误差单位为原视口像素')
text(230,70,'V6    几何优化','#ffae51')
text(640,70,'V7    联合优化','#48e6cd')
for i,key in enumerate(keys):
    name='slot' if i in socket else 'feet'
    obs=np.array(socket[i] if i in socket else floor[i][1])
    x,y=obs.mean(0).astype(int)-[64,32]
    src=Image.open(out/f'{key}-real.png').crop((x,y,x+128,y+64)).resize((384,192))
    top=95+i*204
    text(16,top+44,key+('  留出' if i==4 else ''))
    text(16,top+88,'槽内螺钉' if i in socket else '支脚旋钮')
    vals=[data[key][t][name+'_px'] for t in ('before','after')]
    text(16,top+133,'%.1f  →  %.1f px'%tuple(vals))
    for j,(stage,color) in enumerate([('before','#ffae51'),('after','#48e6cd')]):
        left=219+j*410
        im.paste(src,(left,top))
        for a,e in zip(obs,data[key][stage][name+'_residual']):
            u,v=(a-[x,y])*3+[left+1,top+1]
            m,n=np.rint([u,v]+np.array(e)*3).astype(int)
            d.ellipse((m-11,n-11,m+11,n+11),outline=color,width=3)
            for w,c in [(4,'#101a24'),(2,'white')]:
                d.line((u-6,v,u+6,v),fill=c,width=w)
                d.line((u,v-6,u,v+6),fill=c,width=w)
im.save(out/'details.png')
