"""Render and verify the geometry already built by real2sim_look.py."""
import base64
import json
import zipfile
import cv2 as cv
import mujoco as mj
import numpy as np
from PIL import Image, ImageDraw, ImageFont
import sys
from real2sim_geometry_v6 import source, keys, K, shoulder, cams
joint = '--joint' in sys.argv
if joint:
    from real2sim_joint_v7 import out, base, initial, errors, features, pose, solve, C0, A0
    v=solve()
    spec=json.loads((out/'geometry.json').read_text())
    assert np.allclose(v[:15],spec['mm']+[spec['socket_top_mm']])
else:
    from real2sim_geometry_v6 import (out, base, initial, A as A0, C as C0, errors,
                                      features, fit_geometry)
    v=np.array(json.loads((out/'geometry.json').read_text())['mm'])
    assert np.allclose(v,fit_geometry())
report=dict(source=str(source),fit_views=keys[:4],viewport=[960,540],views={})
for stage,path,x in [("before",base,initial),("after",out,v)]:
    C,A = pose(x) if joint else (C0,A0)
    m = mj.MjModel.from_xml_path(str(path/"station.xml"))
    assert m.nu==m.njnt==0 and m.ncam==5
    d = mj.MjData(m)
    mj.mj_forward(m,d)
    with mj.Renderer(m,540,960) as renderer:
        for i,key in enumerate(keys):
            idx = m.camera(key).id
            R = d.cam_xmat[idx].reshape(3,3)@np.diag([1,-1,-1])
            assert np.allclose(R,A[i],atol=1e-6)
            assert np.allclose(d.cam_xpos[idx],C[i],atol=1e-6)
            assert np.allclose(R.T@(C-d.cam_xpos[idx]).T,A0[i].T@(C0-C0[i]).T,atol=1e-6)
            assert np.allclose(R.T@A,A0[i].T@A0,atol=1e-6)
            renderer.disable_segmentation_rendering()
            renderer.update_scene(d,camera=key)
            sim = renderer.render()[:,:,::-1].copy()
            renderer.enable_segmentation_rendering()
            renderer.update_scene(d,camera=key)
            seg = renderer.render()[:,:,0]
            row = report["views"].setdefault(key,{})
            stats = row[stage] = dict(center_m=d.cam_xpos[idx].tolist(),camera_to_world=R.tolist())
            for name,err in errors(x,i).items():
                if err.size:
                    stats[name+"_px"] = np.mean(np.linalg.norm(err,axis=1) if err.ndim==2 else abs(err))
                    stats[name+"_residual"] = err.tolist()
            if i<2:
                pt=features(x,2+i)[1][0]
                r=(np.array(pt)*.001-C[i])@A[i]@K[i].T
                stats["rear_check_px"]=np.linalg.norm(r[:2]/r[2]-[[385,283],[610,320]][i])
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
    draw.text(pos,versioned(s),font=font,fill=color,anchor="lm")

def versioned(text):
    if not joint:
        return text
    return text.replace("V6","V7").replace("V5","V6").replace("几何拟合，五路相机位姿均固定","联合优化，五路相机间的相对位姿固定")

def sheet(titles,width):
    im = Image.new("RGB",(24+(width+8)*len(titles),86+5*(width*9//16+12)),"#101a24")
    draw = ImageDraw.Draw(im)
    label(draw,(18,23),"750 V5 → V6    /    五路相机对齐实验      ·      2026-12-27  20:00:33      /      Cam5 留出验证",20)
    for j,t in enumerate(titles):
        label(draw,(18+j*(width+8),59),t,19,["#e2e9f0","#ffb05a","#50ebda"][j+3-len(titles)])
    return im

raw = sheet(["实拍   /   去畸变","V5   /   MuJoCo","V6   /   MuJoCo"],480)
edges = sheet(["V5   /   橙线为仿真边缘","V6   /   青线为仿真边缘"],608)
html = ['''<!doctype html><html lang="zh"><meta charset="utf-8"><title>五路对齐核对</title>
<style>body{background:#101a24;color:#eaf2f8;margin:2% auto;width:96%;max-width:1920px;font:16px/1.6 system-ui}
header{position:sticky;top:0;background:#101a24;z-index:1;padding:12px 0}input{width:32%;vertical-align:middle}
section{display:flex;gap:6px}article{position:relative;width:50%}img{width:100%;display:block}
.sim,.line{position:absolute;inset:0}.sim{opacity:var(--alpha,0)}.line{display:var(--line,block)}
b{color:#ffb05a}strong{color:#50ebda}h3{font-weight:400;border-top:1px solid #456;padding-top:14px}</style>
<h2>五路实拍与 MuJoCo 对照　·　固定机间外参</h2>
<p>同一组存档实拍，统一去畸变至 960 × 540。近景为螺栓或连接座角点的平均投影距离，支脚旋钮为底座检查点的平均投影距离，肩线为上沿平均垂直偏差。单位均为像素。Cam5 未参与此次几何拟合，五路相机位姿均固定。</p>
<header><b>左侧　V5</b>　　 <strong>右侧　V6</strong>　　 实拍
<input type=range min=0 max=100 value=0 oninput="document.body.style.setProperty('--alpha',value/100)"> 仿真　　
<label><input style="width:auto" type=checkbox checked onchange="document.body.style.setProperty('--line',checked?'block':'none')">显示仿真边缘</label></header>''']

def embed(im,cls):
    ext = ".png" if cls=="line" else ".jpg"
    data = base64.b64encode(cv.imencode(ext,im)[1]).decode()
    return f'<img class="{cls}" src="data:image/{ext[1:]};base64,{data}">'

html=[versioned(t) for t in html]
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
            [("近景","near_px"),("槽内螺钉","slot_px"),("支脚旋钮","feet_px"),("肩线","shoulder_px")] if f in row["before"]]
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

with zipfile.ZipFile(out/versioned("V6-mujoco.zip"),"w",zipfile.ZIP_DEFLATED) as z:
    for f in [*sorted((out/"meshes").glob("*.stl")),*[out/name for name in ["station.xml","rig.json","geometry.json","metrics.json","alignment.json"]]]:
        z.write(f,f.relative_to(out))
