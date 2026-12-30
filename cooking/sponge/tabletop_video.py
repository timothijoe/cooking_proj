"""Render the five calibrated cameras from one tabletop transfer trajectory."""

import argparse
from contextlib import ExitStack, contextmanager
import json
import os
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET

os.environ.setdefault("MUJOCO_GL", "egl")

import mujoco as mj
import numpy as np
from PIL import Image, ImageDraw

from ..fastcut.retarget import NativeHand
from ..glove_visuals import write_skin
from . import LOCAL
from .visualize import label

FPS = 24
ORDER = (3, 4, 1, 2, 5)
CAPTIONS = ("Cam3   D1 左", "Cam4   D1 右", "Cam1   D2 左", "Cam2   D2 右", "Cam5   D455")
ACCENTS = ("#69e5ce", "#ffc076", "#bca5ff")
MUTED = "#a4bbca"


def apply_glove_mesh(root, assets):
    """Use fitted cloth and rubber dots on a Wuji 2 right glove MJCF."""
    skins = {s.get("name"): s for s in root.iter("skin")}
    if not {"Wuji2_knit", "Wuji2_grip"} <= skins.keys():
        raise ValueError("Expected the two Wuji 2 right glove skins")
    files = {n: (assets / n).resolve() for n in ("knit.png", "Wuji2_knit.skn", "Wuji2_grip.skn")}
    for path in files.values():
        if not path.is_file():
            raise FileNotFoundError(path)
    asset = root.find("asset")
    ET.SubElement(asset, "texture", name="wuji_weave", type="2d", file=str(files["knit.png"]))
    ET.SubElement(asset, "material", name="wuji_textile", texture="wuji_weave",
                  specular=".035", shininess=".15")
    ET.SubElement(asset, "material", name="wuji_dots", rgba=".105 .12 .115 1",
                  specular=".11", shininess=".35")
    for name, mat in (("Wuji2_knit", "wuji_textile"), ("Wuji2_grip", "wuji_dots")):
        skins[name].attrib.pop("rgba", None)
        skins[name].attrib.update(file=str(files[name + ".skn"]), material=mat)


def glove(folder, glove_assets=None):
    """Bind the original black glove to simulated body poses for playback."""
    payload = {}
    hand = NativeHand(True,payload)
    prefix = hand.key+"_"
    bones = payload[prefix+"bones"]
    root = ET.parse(folder/"model.xml").getroot()
    phys = mj.MjModel.from_xml_path(str(folder/"model.xml"))
    for geom in root.find(".//body[@name='r_mount']").iter("geom"):
        if geom.get("group")=="1":
            geom.set("rgba","0 0 0 0")
    deform = ET.SubElement(root,"deformable")
    for part in payload[prefix+"parts"]:
        if glove_assets is not None and part in ("Wuji2_knit", "Wuji2_grip"):
            ET.SubElement(deform, "skin", name=part, group="1")
            continue
        p = prefix+part+"_"
        vertices = payload[p+"v"]
        weights = np.zeros((len(vertices),len(bones)),np.float32)
        np.put_along_axis(weights,payload[p+"ids"],payload[p+"weights"],axis=1)
        path = folder/(part+".skn")
        write_skin(path,vertices,payload.get(p+"uv",np.empty((0,2))),
                   payload[p+"f"].reshape(-1,3),bones,weights,hand.m,hand.d)
        tint = ".13 .15 .17 1" if part.startswith("Wuji") else (
            ".12 .13 .14 1" if part=="r_mount" else ".49 .52 .53 1")
        ET.SubElement(deform,"skin",name=part,file=path.name,rgba=tint,group="1")
    if glove_assets is not None:
        apply_glove_mesh(root, glove_assets)
    ET.indent(root)
    ET.ElementTree(root).write(folder/"display.xml")
    m = mj.MjModel.from_xml_path(str(folder/"display.xml"))
    for attr in ("body_mass","body_inertia","geom_contype","geom_conaffinity","jnt_range",
                 "actuator_gainprm","flex_elem"):
        np.testing.assert_array_equal(getattr(phys,attr),getattr(m,attr))
    return m


@contextmanager
def video(path, width, height):
    cmd = [str(LOCAL/"runtime/bin/ffmpeg"),"-loglevel","error","-n","-f","rawvideo",
           "-pix_fmt","rgb24","-s",f"{width}x{height}","-r",str(FPS),"-i","-",
           "-an","-c:v","libx264","-threads","3","-preset","fast","-crf","16",
           "-pix_fmt","yuv420p","-movflags","+faststart",str(path)]
    with subprocess.Popen(cmd,stdin=subprocess.PIPE) as proc:
        try:
            yield proc.stdin
        finally:
            proc.stdin.close()
    if proc.returncode:
        raise RuntimeError(f"Could not encode {path}")


def project_tips(cam,pose,tips):
    scale = 540/(cam.frustum_top-cam.frustum_bottom)
    focal = cam.frustum_near*scale
    xyz = (tips-pose.xpos)@pose.xmat.reshape(3,3)
    center = np.array([480-cam.frustum_center*scale,cam.frustum_top*scale])
    return np.rint(center+xyz[:,:2]*[focal,-focal]/-xyz[:,2:]).astype(int)


def montage(views,points,a,i):
    plate = Image.new("RGB",(1920,1140),"#0d1721")
    draw = ImageDraw.Draw(plate)
    t = a["time"][i]
    step = int(a["step"][i])
    if a["phase"][i]=="move":
        moving = ("食指后退","中指、无名指后退")[step%2]
        status = f"第 {step//2+1} 轮   ·   {moving}"
    elif step==0:
        status = "三指下探"
    elif i==len(a["time"])-1:
        status = "两轮完成"
    else:
        status = "三指落稳"
    label(draw,(24,37),"右手倒手",33,bold=True)
    label(draw,(193,39),"Wuji 2.2    /    MuJoCo    /    桌面 V2",21,MUTED)
    label(draw,(960,37),status,29,bold=True,anchor="mm")
    label(draw,(1893,39),f"仿真时间  {t:.2f} s     ·     0.5×",23,MUTED,anchor="rm")
    for j,(cam,cap) in enumerate(zip(ORDER,CAPTIONS)):
        im = views[cam]
        if j<2:
            x,y = j*960,76
        else:
            x,y = (j-2)*640,620
            im = im.resize((640,360),Image.Resampling.LANCZOS)
        plate.paste(im,(x,y))
        draw.rounded_rectangle((x+12,y+12,x+171,y+51),6,fill="#11202e")
        label(draw,(x+25,y+31),cap,20,bold=True)
        if j<2:
            for k,(u,v) in enumerate(points[cam]):
                px,py = x+int(u),y+int(v)
                down = a["normal"][i,k]>.05
                draw.ellipse((px-10,py-10,px+10,py+10),fill="#102030")
                draw.ellipse((px-8,py-8,px+8,py+8),outline=ACCENTS[k],width=3,
                             fill=ACCENTS[k] if down else None)
    draw.rectangle((958,76,961,615),fill="#0d1721")
    for x in (638,1278):
        draw.rectangle((x,620,x+3,979),fill="#0d1721")
    label(draw,(26,1015),"指尖接触",24,bold=True)
    label(draw,(26,1060),"法向力  /  N",21,MUTED)
    label(draw,(26,1102),"实心接触  空心离开",18,MUTED)
    for j,name in enumerate(("食指","中指","无名指")):
        x = 231+555*j
        color = ACCENTS[j]
        forces = a["normal"][:,j]
        down = forces[i]>.05
        label(draw,(x,1020),name,23,color,True)
        label(draw,(x+127,1020),"接触" if down else "离开",22,color if down else MUTED)
        label(draw,(x+521,1020),f"{forces[i]:.2f} N",22,anchor="rm")
        draw.rectangle((x,1058,x+521,1081),fill="#314150")
        for start,end in a["bands"][j]:
            draw.rectangle((x+start,1058,x+end,1081),fill=color)
        cursor = round(x+i*521/(len(forces)-1))
        draw.line((cursor,1049,cursor,1090),fill="white",width=4)
        label(draw,(x,1110),"0 s",17,MUTED)
        label(draw,(x+521,1110),f'{a["time"][-1]:.2f} s',17,MUTED,anchor="rm")
    return plate


def record(folder,out,preview=False,glove_assets=None):
    a = dict(np.load(folder/"trajectory.npz"))
    assert json.loads((folder/"report.json").read_text())["passed"]
    a["normal"] = a["forces"].mean(axis=1)
    a["bands"] = []
    for forces in a["normal"].T:
        change = np.flatnonzero(np.diff(np.r_[False,forces>.05,False]))
        a["bands"].append(np.rint(change*521/len(forces)).astype(int).reshape(-1,2))
    m = glove(folder, glove_assets)
    d = mj.MjData(m)
    t = a["time"]
    idx = np.searchsorted(t,np.arange(0,t[-1],.5/FPS)).clip(0,len(t)-1)
    idx = np.r_[idx,np.full(FPS,len(t)-1)]
    if preview:
        idx = np.searchsorted(t,[.6,1.08,2.23,4.94])
    else:
        out.mkdir(parents=True,exist_ok=False)
    with ExitStack() as stack:
        ren = stack.enter_context(mj.Renderer(m,540,960))
        if not preview:
            full = stack.enter_context(video(out/"five_views.mp4",1920,1140))
            movies = {c:stack.enter_context(video(out/f"Cam{c}.mp4",960,540)) for c in ORDER}
        last = None
        for frame,i in enumerate(idx):
            if i!=last:
                d.qpos[:] = a["qpos"][i]
                mj.mj_forward(m,d)
                np.testing.assert_allclose(d.body("r_mount").xpos,a["wrist"][i],atol=1e-8)
                views = {}
                points = {}
                for c in ORDER:
                    ren.update_scene(d,camera=f"Cam{c}")
                    views[c] = Image.fromarray(ren.render())
                    if c in ORDER[:2]:
                        points[c] = project_tips(ren.scene.camera[0],d.cam(f"Cam{c}"),a["tips"][i])
                image = montage(views,points,a,i)
                last = i
            if preview:
                image.save(folder/f"preview_{frame}.jpg",quality=94)
            else:
                for c in ORDER:
                    movies[c].write(views[c].tobytes())
                full.write(image.tobytes())
                if frame%30==0:
                    print(frame,len(idx),flush=True)
        if not preview:
            np.savetxt(folder/"video_times.csv",np.c_[np.arange(len(idx)),idx,t[idx]],
                       delimiter=",",header="frame,trajectory_row,time_s",fmt=["%d","%d","%.4f"])


if __name__=="__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("folder",type=Path)
    cli.add_argument("out",type=Path)
    cli.add_argument("--preview",action="store_true")
    cli.add_argument("--glove-assets", type=Path, help="Folder with fitted Wuji2 knit/grip skins and knit.png")
    args = cli.parse_args()
    record(args.folder,args.out,args.preview,args.glove_assets)
