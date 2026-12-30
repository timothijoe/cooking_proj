"""Render forearm and fingertip overlays at matching camera poses, offline only."""
import argparse
import json
from pathlib import Path

import cv2 as cv
import mujoco as mj
import numpy as np
from PIL import Image, ImageDraw
from cooking.assets import OUTPUTS
from tools.real.render_mirror import Replay, INK, GREY, MINT, WHITE, GOLD, label

RED = "#ff8b80"
BLUE = "#82bcff"
LIME = "#b1efad"
BOX = {1:(0,165,800,715), 2:(0,165,800,715), 3:(750,0,1510,720), 4:(515,50,1250,840)}
# Manual contours from the calibrated 16:08 pair. Re-check landmarks against the current pair.
OUTER = [
 [(0,295),(150,242),(171,239),(194,241),(206,250),(211,271),(242,252),(267,244),(296,243),(311,240),(340,244),(355,252),(370,265),(377,285),(375,311),(363,328),(338,341),(301,357),(277,380),(257,390),(214,407),(180,438),(133,471),(0,538)],
 [(0,294),(37,307),(52,320),(53,336),(89,318),(121,310),(149,311),(173,306),(211,309),(238,321),(250,339),(258,360),(254,383),(245,398),(220,413),(170,424),(151,426),(121,453),(92,464),(47,483),(0,515)]]
HOLE = [[(83,394),(90,378),(115,380),(162,389),(185,390),(152,405),(112,420),(105,418)],[(0,455),(38,459),(24,467),(0,474)]]


def wrist(i):
    mask = Image.new("L",(800,550))
    d = ImageDraw.Draw(mask)
    d.polygon(OUTER[i-1],255)
    d.polygon(HOLE[i-1],0)
    return np.array(mask)>0


def edge(mask):
    a = mask.astype(np.uint8)
    return (a-cv.erode(a,np.ones((3,3),np.uint8)))>0


def score(x,y):
    a, b = edge(x), edge(y)
    def dist(first, second):
        return cv.distanceTransform((~second).astype(np.uint8),cv.DIST_L2,cv.DIST_MASK_PRECISE)[first].mean()
    return dict(iou=float((x&y).sum()/(x|y).sum()),
                boundary_px=float((dist(a,b)+dist(b,a))/2) if a.any() and b.any() else None,
                extra_px=int((y&~x).sum()), missing_px=int((x&~y).sum()))


def overlay(pic, target, estimate):
    out = np.asarray(pic).astype(float)*.78
    for sel, color in [(estimate & ~target, (255,90,77)),(target & ~estimate, (74,150,255))]:
        out[sel]=out[sel]*.20+np.array(color)*.80
    for mask,color in [(target,(255,237,177)),(estimate,(40,255,199))]:
        sel=cv.dilate(edge(mask).astype(np.uint8),np.ones((3,3),np.uint8))>0
        out[sel]=color
    return Image.fromarray(out.astype(np.uint8))


def arm_mask(replay, renderer, i):
    m = replay.model
    renderer.enable_segmentation_rendering()
    renderer.update_scene(replay.data,camera=f"Cam{i}")
    idx, typ = renderer.render()[165:715,:800].transpose(2,0,1)
    renderer.disable_segmentation_rendering()
    ids=[j for j in range(m.ngeom) if m.body(m.geom_bodyid[j]).name in
         ("Link4_L","Link5_L","Link6_L","Link7_L","TCP_Link_L")]
    mask=np.isin(idx,ids)&(typ==int(mj.mjtObj.mjOBJ_GEOM))
    # Discard subpixel flecks of mounting hardware visible through the knit mesh.
    _,cc,stats,_=cv.connectedComponentsWithStats(mask.astype(np.uint8))
    return (cc>0)&(stats[cc,cv.CC_STAT_AREA]>=100)


def draw_fit(page, pic, box):
    x,y,w,h = box
    scale=min(w/pic.width,h/pic.height)
    width,height=round(pic.width*scale),round(pic.height*scale)
    page.paste(pic.resize((width,height),Image.Resampling.LANCZOS),(x+(w-width)//2,y+(h-height)//2))


def board(replay, renderer, dev, index):
    left=dev=="D2"
    frame=replay.meta["times"][index][dev]
    measured=("A" in frame["used"]) if left else ("B" in frame["used"] and "right" in frame["used"])
    title="左臂  /  前臂与腕部" if left else "右手  /  指尖与虎口"
    detail = ("只替换左臂 7 轴，左手 20 个关节保持不变" if measured else "未取得 A 臂反馈，显示估计姿态与现场的偏差") if left else "右臂 7 轴和右手 20 轴共同更新"
    if not left and not measured:
        raise ValueError("No complete right feedback at reference frame")
    page = Image.new("RGB",(1920,1080),INK)
    d=ImageDraw.Draw(page)
    label(d,(32,49),title,35,WHITE,True)
    label(d,(1885,48),detail,25,GREY,anchor="rm")
    labels=["现场画面","估计姿态叠加","反馈姿态叠加"] if measured else ["现场画面","仿真估计","估计姿态叠加"]
    for x, name, color in zip((30,490,950,1440),labels+["轮廓交并比  /  IoU"],[GOLD,GREY,MINT,WHITE]):
        label(d,(x,116),name,24,color,True)
    results={}
    for row,(i,raw) in enumerate(replay.real(dev,index)):
        y=150+405*row
        box=BOX[i]
        real=raw.crop(box)
        ref=wrist(i) if left else np.asarray(real.convert("L"))<80
        pairs=[]
        for t in (None,index) if measured else (None,):
            replay.apply(dev,t)
            sim=replay.sim(renderer,i).crop(box)
            candidate=arm_mask(replay,renderer,i) if left else np.asarray(sim.convert("L"))<80
            pairs.append((sim,overlay(real,ref,candidate),score(ref,candidate)))
        if left:
            crop=(0,157,484,547) if i==1 else (0,196,421,535)
        else:
            crop=(0,0,*real.size)
        pics=[real,pairs[0][1] if measured else pairs[0][0],pairs[-1][1]]
        for col,pic in enumerate(pics):
            draw_fit(page,pic.crop(crop),(26+460*col,y,443,384))
        d.rounded_rectangle((1420,y+6,1890,y+378),radius=15,fill="#17313d")
        label(d,(1445,y+49),f"CAM  0{i}",25,GOLD,True)
        metrics=dict(crop=box,prior=pairs[0][2])
        if left:
            original = OUTPUTS/"wuji2_vendor_750_01/full_bend"/f"left{i}.png"
            old = np.asarray(Image.open(original).convert("L"), float)
            band = cv.dilate(edge(ref).astype("uint8"), np.ones((15,15),"uint8"))>0
            diff = np.abs(old-np.asarray(real.convert("L")))[band]
            metrics["reference_edge_band_mae"] = float(diff.mean())
            metrics["reference_edge_band_p95"] = float(np.percentile(diff,95))
            if metrics["reference_edge_band_p95"] > 35:
                raise ValueError("Left arm or lighting changed. Check manual contours against this capture.")
        for k, (_,_,s) in enumerate(pairs):
            ry=y+110+k*78
            color=MINT if k else GREY
            label(d,(1445,ry),"估计" if k==0 else "反馈",23,color)
            d.rounded_rectangle((1520,ry-8,1715,ry+8),radius=8,fill=INK)
            length=int(195*s["iou"])
            if length:
                d.rounded_rectangle((1520,ry-8,1520+length,ry+8),radius=8,fill=color)
            label(d,(1865,ry),f"{s['iou']*100:.1f}%",33,color,True,"rm")
        a,b=pairs[0][2],pairs[-1][2]
        if measured:
            metrics["feedback"]=b
            delta=100*(b["iou"]-a["iou"])
            msg=f"{delta:+.1f} 个百分点"
            label(d,(1445,y+266),msg,30,LIME if delta>=0 else RED,True)
        else:
            label(d,(1445,y+199),"无左臂实测对照",25,GREY)
        def fmt(s):
            return "—" if s["boundary_px"] is None else f"{s['boundary_px']:.1f}"
        label(d,(1445,y+332),"平均边界偏差    "+(fmt(a)+"  →  " if measured else "")+fmt(b)+" px",23,WHITE)
        results[i]=metrics
    for x,color,name in [(32,RED,"仿真多出"),(232,BLUE,"仿真缺少"),(434,"#ffedb1","现场边界"),(636,MINT,"仿真边界")]:
        d.rounded_rectangle((x,1003,x+22,1025),radius=5,fill=color)
        label(d,(x+34,1014),name,22,WHITE)
    note="沿用人工标注，局部放大显示" if left else "固定裁剪区域，灰度阈值 80"
    label(d,(1886,1014),note+"    ·    原图 1920 × 1080",22,GREY,anchor="rm")
    return page,dict(index=index,host_ns=frame["ns"],measured=measured,cameras=results)


def separate(replay,renderer,index):
    page=Image.new("RGB",(1920,1080),INK)
    d=ImageDraw.Draw(page)
    label(d,(28,46),"右手轮廓  /  分开看臂和手的影响",35,WHITE,True)
    label(d,(1890,46),"同一帧实拍    ·    同一套相机参数    ·    局部轮廓交并比",24,GREY,anchor="rm")
    rows={}
    for row,(i,pic) in enumerate(replay.real("D1",index)):
        box=BOX[i]
        raw=pic.crop(box)
        ref=np.asarray(raw.convert("L"))<80
        rows[i]={}
        for j,(name,keys) in enumerate([("原估计",()),("只更新右臂",("B",)),("只更新右手",("right",)),("臂和手同时更新",("B","right"))]):
            replay.apply("D1",None)
            for k in keys:
                ids=replay.meta["bindings"][k]
                replay.data.qpos[ids]=replay.rad[index,replay.devices.index("D1"),ids]
            mj.mj_forward(replay.model,replay.data)
            mask=np.asarray(replay.sim(renderer,i).crop(box).convert("L"))<80
            s=score(ref,mask)
            rows[i]["+".join(keys) or "prior"]=s
            x=105+j*452
            y=146+row*430
            c=MINT if j==3 else WHITE
            if row==0:
                label(d,(x+215,108),name,26,c,True,"mm")
            if j==0:
                label(d,(55,y+142),"CAM",20,GREY,True,"mm")
                label(d,(55,y+185),f"0{i}",32,GOLD,True,"mm")
            draw_fit(page,overlay(raw,ref,mask),(x,y,428,342))
            label(d,(x+215,y+378),f"{s['iou']*100:.1f}%",34,c,True,"mm")
    label(d,(34,1035),"红色表示仿真多出的区域，蓝色表示仿真缺少的区域。",24,WHITE)
    label(d,(1884,1035),"只替换指定关节角，其余保持原估计",23,GREY,anchor="rm")
    return page,rows


def generate(folder):
    cv.setNumThreads(2)
    a = Replay(folder)
    if not np.all(a.rad[:,:,34:54]==a.model.key_qpos[0,34:54]):
        raise ValueError("Left hand posture changed")
    result={}
    with mj.Renderer(a.model,1080,1920) as r:
        for dev,name in [("D2","left"),("D1","right")]:
            need={"A"} if dev=="D2" else {"B","right"}
            choices=[k for k,row in enumerate(a.meta["times"]) if need.issubset(row[dev]["used"])]
            index=min(choices,key=lambda j: abs(j-len(a.rad)//2)) if choices else len(a.rad)//2
            page,result[name]=board(a,r,dev,index)
            page.save(folder/f"{name}_metrics.png")
            page.resize((1056,594),Image.Resampling.LANCZOS).save(folder/f"{name}_small.jpg",quality=94)
        page,result["right_combinations"]=separate(a,r,result["right"]["index"])
        page.save(folder/"joint_effect.png")
        page.resize((1056,594),Image.Resampling.LANCZOS).save(folder/"effect_small.jpg",quality=94)
    (folder/"metrics.json").write_text(json.dumps(result,indent=2))


if __name__=="__main__":
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument("folder",type=Path)
    generate(cli.parse_args().folder)
