"""Offline fit for the 20261227-200033 frames. Run from project root after V5 verification."""
import base64
import json
import xml.etree.ElementTree as ET
from pathlib import Path

import cv2 as cv
import mujoco as mj
import numpy as np
from PIL import Image, ImageDraw, ImageFont
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

p = Path("local/research/experiments/real2sim-column-v5")
out = p.with_name("real2sim-align-v5")
out.mkdir(exist_ok=True)
source = Path("local/research/recordings/camera-preview/session_20261227-200033")
cams = json.loads((p/"rig.json").read_text())["cameras"]
views = json.loads((p/"verification.json").read_text())["views"]
keys = [f"Cam{i}" for i in range(1,6)]
C = np.array([cams[k]["center_m"] for k in keys])
A = np.array([cams[k]["camera_to_world"] for k in keys])
K = np.array([views[k]["pinhole"] for k in keys])
K[:,:2] *= np.array([.5,.5,.5,.5,.75])[:,None,None]
pivot = C[:2].mean(0)

# Manually picked on rectified frames at 960 x 540. Approximate V5 surface points, metres.
caps = [[.033,y,1.084] for y in (.035,-.035)]
bridge = [[.060,y,1.165] for y in (.040,-.040)]
feet = [[.265,y,.078] for y in (.24,-.24)]
anchors = [
    (caps+bridge, [[521,289],[611,289],[524,294],[678,294]]),
    (caps+bridge, [[380,325],[469,324],[310,326],[470,326]]),
    (caps, [[475,445],[752,445]]), (caps, [[200,504],[486,495]]),
    (bridge, [[356,239],[534,237]])]
floor = [(feet, [[370,39],[630,43]]), (feet, [[364,75],[625,78]]),
         ([[-.265,.24,.078]], [[145,426]]), ([[-.265,-.24,.078]], [[825,483]]),
         (feet, [[324,34],[610,34]])]
shoulder = {0: ([375,410,455,490,795,830,870],[342,341,341,342,339,339,341]),
            1: ([115,160,206,552,590,620],[375,374,374,372,372,374]),
            4: ([155,200,250,650,690,735],[290,288,288,282,282,283])}

screws = [[x,y,1.242] for x in (.043,.025) for y in (.009,-.009)]
socket = {0:[[641,429],[701,429],[643,457],[696,457]],
          1:[[285,461],[343,461],[289,490],[345,490]],
          4:[[397,346],[464,346],[400,382],[466,382]]}

def pose(q):
    D = Rotation.from_rotvec(np.deg2rad(q[3:])).as_matrix()
    return (C-pivot)@D.T+pivot+q[:3]/1000, D@A

def project(q,i,xyz):
    c,a = pose(q)
    uvz = (xyz-c[i])@a[i]@K[i].T
    assert np.all(uvz[:,2]>0)
    return uvz[:,:2]/uvz[:,2:]

def residual(q):
    errors = [(project(q,i,x)-uv).ravel()*500/K[i,0,0]
              for i,(x,uv) in enumerate(anchors[:4])]
    errors.extend((project(q,i,screws)-socket[i]).ravel()*.6 for i in (0,1))
    return np.concatenate(errors+[5*q/[8,8,8,2,2,2]])

zero = np.zeros(6)
fit = least_squares(residual,zero,loss="soft_l1",f_scale=7)
assert fit.success
q = fit.x
print(q)
c,a = pose(q)
tree = ET.parse(p/"station.xml")
rot = Rotation.from_rotvec(np.deg2rad(q[3:]))
for geom in tree.iter("geom"):
    if geom.get("name","").startswith("Rigid camera array"):
        assert "pos" not in geom.attrib and "quat" not in geom.attrib
        geom.set("pos"," ".join(map(str,pivot-rot.apply(pivot)+q[:3]/1000)))
        geom.set("quat"," ".join(map(str,np.roll(rot.as_quat(),1))))
tree.find("compiler").set("meshdir","../"+p.name+"/meshes")
for i,key in enumerate(keys):
    el = tree.find(f".//camera[@name='{key}']")
    el.set("pos"," ".join(map(str,c[i])))
    el.set("xyaxes"," ".join(map(str,np.r_[a[i,:,0],-a[i,:,1]])))
tree.write(out/"station.xml")
report = dict(source=str(source),viewport=[960,540],pivot_m=pivot.tolist(),
              translation_mm=q[:3].tolist(),rotation_vector_deg=q[3:].tolist(),
              fit_views=keys[:4],views={})
for stage,path,x in [("before",p,zero),("after",out,q)]:
    m = mj.MjModel.from_xml_path(str(path/"station.xml"))
    assert m.nu==m.njnt==0 and m.ncam==5
    d = mj.MjData(m)
    mj.mj_forward(m,d)
    with mj.Renderer(m,540,960) as renderer:
        for i,key in enumerate(keys):
            idx = m.camera(key).id
            R = d.cam_xmat[idx].reshape(3,3)@np.diag([1,-1,-1])
            assert np.allclose(R,pose(x)[1][i],atol=1e-6)
            assert np.allclose(d.cam_xpos[idx],pose(x)[0][i],atol=1e-7)
            assert np.allclose(R.T@(pose(x)[0]-d.cam_xpos[idx]).T,A[i].T@(C-C[i]).T,atol=1e-6)
            renderer.disable_segmentation_rendering()
            renderer.update_scene(d,camera=key)
            sim = renderer.render()[:,:,::-1].copy()
            renderer.enable_segmentation_rendering()
            renderer.update_scene(d,camera=key)
            seg = renderer.render()[:,:,0]
            row = report["views"].setdefault(key,{})
            stats = row[stage] = dict(center_m=d.cam_xpos[idx].tolist(),camera_to_world=R.tolist())
            for name,(xyz,uv) in [("near",anchors[i]),("feet",floor[i])]:
                pred = project(x,i,xyz)
                stats[name+"_px"] = np.linalg.norm(pred-uv,axis=1).mean()
                stats[name+"_uv"] = pred.tolist()
            if i in socket:
                pred = project(x,i,screws)
                stats["socket_px"] = np.linalg.norm(pred-socket[i],axis=1).mean()
                stats["socket_uv"] = pred.tolist()
            if i in shoulder:
                cols,ys = shoulder[i]
                mask = np.isin(seg,[0,1,7,8])
                yp = [int(np.flatnonzero(mask[:,u])[0]) if mask[:,u].any() else -1 for u in cols]
                stats["shoulder_y"] = yp
                assert min(yp)>=0
                stats["shoulder_px"] = np.abs(np.subtract(ys,yp)).mean()
            print(stage,key,[(k,round(v,1)) for k,v in stats.items() if k.endswith("_px")],stats.get("shoulder_y"))
            assert cv.imwrite(str(out/f"{key}-{stage}.png"),sim)
            assert cv.imwrite(str(out/f"{key}-{stage}-ids.png"),(seg+1).astype(np.uint16))
(out/"metrics.json").write_text(json.dumps(report,indent=2))

def label(draw,pos,s,size=21,color="#eff5f8"):
    font = ImageFont.truetype("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",size,index=2)
    draw.text(pos,s,font=font,fill=color,anchor="lm")

def sheet(titles,width):
    im = Image.new("RGB",(24+(width+8)*len(titles),86+5*(width*9//16+12)),"#101a24")
    draw = ImageDraw.Draw(im)
    label(draw,(18,23),"750 V5    /    五路相机对齐实验      ·      2026-12-27  20:00:33      /      Cam5 留出验证",20)
    for j,t in enumerate(titles):
        label(draw,(18+j*(width+8),59),t,19,["#e2e9f0","#ffb05a","#50ebda"][j+3-len(titles)])
    return im

raw = sheet(["实拍   /   去畸变","优化前   /   MuJoCo","优化后   /   MuJoCo"],480)
edges = sheet(["优化前   /   橙线为仿真边缘","优化后   /   青线为仿真边缘"],608)
html = ['''<!doctype html><html lang="zh"><meta charset="utf-8"><title>五路对齐核对</title>
<style>body{background:#101a24;color:#eaf2f8;margin:2% auto;width:96%;max-width:1920px;font:16px/1.6 system-ui}
header{position:sticky;top:0;background:#101a24;z-index:1;padding:12px 0}input{width:32%;vertical-align:middle}
section{display:flex;gap:6px}article{position:relative;width:50%}img{width:100%;display:block}
.sim,.line{position:absolute;inset:0}.sim{opacity:var(--alpha,0)}.line{display:var(--line,block)}
b{color:#ffb05a}strong{color:#50ebda}h3{font-weight:400;border-top:1px solid #456;padding-top:14px}</style>
<h2>五路实拍与 MuJoCo 对照　·　固定机间外参</h2>
<p>同一组存档实拍，统一去畸变至 960 × 540。近景为螺栓或连接座角点的平均投影距离，脚垫为底座检查点的平均投影距离，肩线为上沿平均垂直偏差。单位均为像素。Cam5 未参与此次位姿拟合。</p>
<header><b>左侧　优化前</b>　　 <strong>右侧　优化后</strong>　　 实拍
<input type=range min=0 max=100 value=0 oninput="document.body.style.setProperty('--alpha',value/100)"> 仿真　　
<label><input style="width:auto" type=checkbox checked onchange="document.body.style.setProperty('--line',checked?'block':'none')">显示仿真边缘</label></header>''']

def embed(im,cls):
    ext = ".png" if cls=="line" else ".jpg"
    data = base64.b64encode(cv.imencode(ext,im)[1]).decode()
    return f'<img class="{cls}" src="data:image/{ext[1:]};base64,{data}">'

for i,key in enumerate(keys):
    orig = cv.imread(str(source/(key+".jpg")))
    k = cams[key]["intrinsics"]
    intr = np.array([[k["fx"],0,k["cx"]],[0,k["fy"],k["cy"]],[0,0,1.]])
    D = np.array([k[t] for t in ("k1 k2 k3 k4" if i<2 else "k1 k2 p1 p2 k3").split()])
    fn = cv.fisheye.initUndistortRectifyMap if i<2 else cv.initUndistortRectifyMap
    real = cv.remap(orig,*fn(intr,D,np.eye(3),K[i],(960,540),cv.CV_32FC1),cv.INTER_LINEAR)
    cv.imwrite(str(out/f"{key}-real.png"),real)
    row = report["views"][key]
    desc = [f'{t}　{row["before"][f]:.1f} → {row["after"][f]:.1f}' for t,f in
            [("近景","near_px"),("槽内螺钉","socket_px"),("脚垫","feet_px"),("肩线","shoulder_px")] if f in row["before"]]
    html.append("<h3>"+key+"　　　 "+"　　 ".join(desc)+"</h3><section>")
    sims, overlays = [real],[]
    for stage,color in [("before",(45,157,255)),("after",(218,245,28))]:
        sim = cv.imread(str(out/f"{key}-{stage}.png"))
        sims.append(sim)
        ids = cv.imread(str(out/f"{key}-{stage}-ids.png"),-1).astype(int)-1
        edge = cv.Canny(cv.cvtColor(sim,cv.COLOR_BGR2GRAY),48,105)
        edge[(ids>=23)&(ids<44)] = 0
        edge = cv.dilate(edge,np.ones((2,2),np.uint8))
        line = np.zeros((540,960,4),np.uint8)
        line[edge>0] = (*color,242)
        blend = (real*.8).astype(np.uint8)
        blend[edge>0] = color
        overlays.append(blend)
        html.append("<article>"+embed(real,"real")+embed(sim,"sim")+embed(line,"line")+"</article>")
    html.append("</section>")
    for page,images,w in [(raw,sims,480),(edges,overlays,608)]:
        for j,im in enumerate(images):
            tile = Image.fromarray(cv.resize(im,(w,w*9//16),interpolation=cv.INTER_AREA)[:,:,::-1])
            if j==0:
                draw = ImageDraw.Draw(tile)
                draw.rectangle((0,0,76,32),fill="#101a24")
                label(draw,(9,15),key,18)
            page.paste(tile,(16+j*(w+8),78+i*(w*9//16+12)))
raw.save(out/"views.jpg",quality=95)
edges.save(out/"edges.jpg",quality=95,subsampling=0)
(out/"compare.html").write_text("\n".join(html)+"</html>")
