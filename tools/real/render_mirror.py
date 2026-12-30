"""Offline calibrated comparison of recorded frames against live MuJoCo states."""
import argparse
from datetime import datetime
import json
from pathlib import Path

import cv2 as cv
import mujoco as mj
import numpy as np
from PIL import Image, ImageDraw

from cooking.assets import OUTPUTS
from cooking.sponge.tabletop_video import label, video, FPS
from tools.real2sim_tabletop import optics


def projection(i):
    cal = json.loads((OUTPUTS / "real2sim_tabletop_v2/metrics.json").read_text())["cameras"]
    fn = cv.fisheye.initUndistortRectifyMap if i < 3 else cv.initUndistortRectifyMap
    k = np.diag([2, 2, 1]) @ np.array(cal[f"Cam{i}"]["pinhole"])
    return fn(*optics(i-1), np.eye(3), k, (1920, 1080), cv.CV_16SC2)


class Replay:
    def __init__(self, folder):
        self.folder = folder
        self.meta = json.loads((folder/"capture.json").read_text())
        self.model = mj.MjModel.from_xml_path(self.meta["scene"])
        self.data = mj.MjData(self.model)
        self.maps = {i: projection(i) for i in range(1, 5)}
        with np.load(folder/"live.npz") as states:
            self.rad = states["rad"]
            self.devices = list(states["devices"])
            assert list(states["names"]) == [self.model.joint(i).name for i in range(54)]

    def apply(self, dev, index):
        mj.mj_resetDataKeyframe(self.model, self.data, 0)
        if index is not None:
            self.data.qpos[:54] = self.rad[index, self.devices.index(dev)]
        mj.mj_forward(self.model, self.data)

    def real(self, dev, index):
        pair = cv.imread(str(self.folder/f"{dev}_{index:03d}.jpg"))
        for i, raw in enumerate(np.hsplit(pair, 2), 1 if dev == "D2" else 3):
            rgb = cv.cvtColor(cv.remap(raw, *self.maps[i], cv.INTER_LINEAR), cv.COLOR_BGR2RGB)
            yield i, Image.fromarray(rgb)

    def sim(self, renderer, i):
        renderer.update_scene(self.data, camera=f"Cam{i}")
        return Image.fromarray(renderer.render())


INK, GOLD, MINT, WHITE, GREY = "#0c1e29", "#ffc58a", "#76e3c5", "#f0f5f8", "#b2c8d3"


def status(frame):
    return "    ".join(name + ("实测" if key in frame["used"] else "估计")
                       for name, key in (("右臂", "B"), ("右手", "right"), ("左臂", "A"), ("左手", "left")))


def panel(replay, renderer, dev, index, close_left=False):
    frame = replay.meta["times"][index][dev]
    replay.apply(dev, index)
    img = Image.new("RGB", (1920, 1080), INK)
    draw = ImageDraw.Draw(img)
    stamp = datetime.fromtimestamp(frame["ns"]/1e9).strftime("%Y.%m.%d   %H:%M:%S.%f")[:-3]
    label(draw, (24, 44), "现场录像", 34, GOLD, True)
    label(draw, (200, 45), stamp, 24, GREY)
    label(draw, (972, 44), "同机位仿真", 34, MINT, True)
    label(draw, (1190, 45), status(frame), 24, WHITE)
    for row, (i, real) in enumerate(replay.real(dev, index)):
        y = 89 + 461*row
        box = {1: (0, 60, 1920, 980), 2: (0, 105, 1920, 1025),
               3: (390, 0, 1920, 733), 4: (226, 74, 1756, 807)}[i]
        if close_left:
            box = (0,205,915,644) if i==1 else (0,270,915,709)
        for x, pic in [(24, real), (972, replay.sim(renderer, i))]:
            img.paste(pic.crop(box).resize((924, 443), Image.Resampling.LANCZOS), (x, y))
            draw.rounded_rectangle((x+12, y+12, x+125, y+52), radius=7, fill=INK)
            label(draw, (x+22, y+31), f"CAM  0{i}", 21, WHITE, True)
    caption = "左臂与握刀姿态" if close_left else ("工作台全景" if dev=="D2" else "右手与腕部")
    label(draw, (24, 1035), caption, 27, MINT, True)
    ages = "     ".join(f"{name}  {frame['used'][key]['age_ms']:.1f} ms"
                        for key, name in (("B", "右臂"), ("right", "右手"), ("A", "左臂"), ("left", "左手"))
                        if key in frame["used"])
    label(draw, (1896, 1035), "取帧与反馈的主机时间差     " + ages, 23, GREY, anchor="rm")
    return img


def detail(replay, renderer):
    dev, index = "D1", len(replay.rad)//2
    frame = replay.meta["times"][index][dev]
    img = Image.new("RGB", (1920, 1080), INK)
    draw = ImageDraw.Draw(img)
    for j, (title, color) in enumerate([("现场静帧", GOLD), ("上一版估计姿态", GREY), ("接入反馈后", MINT)]):
        label(draw, (24+j*630, 48), title, 32, color, True)
    for row, (i, pic) in enumerate(replay.real(dev, index)):
        box = [(850, 0, 1875, 720), (590, 80, 1615, 800)][row]
        pics = [pic]
        for t in (None, index):
            replay.apply(dev, t)
            pics.append(replay.sim(renderer, i))
        y = 94 + row*450
        for j, view in enumerate(pics):
            x = 24+630*j
            img.paste(view.crop(box).resize((612, 430), Image.Resampling.LANCZOS), (x, y))
            draw.rounded_rectangle((x+10, y+380, x+117, y+420), radius=6, fill=INK)
            label(draw, (x+19, y+399), f"CAM  0{i}", 20, WHITE, True)
    label(draw, (24, 1028), "03   /   右手定格对照", 27, MINT, True)
    label(draw, (1896, 1028), "同一模型、机位与裁剪范围      ·      " + status(frame), 23, WHITE, anchor="rm")
    return img


def render(folder, metrics=False):
    cv.setNumThreads(3)
    replay = Replay(folder)
    movie = "workcell_metrics.mp4" if metrics else "workcell_feedback.mp4"
    with mj.Renderer(replay.model, 1080, 1920) as renderer, video(folder/movie, 1920, 1080) as enc:
        def hold(name, seconds):
            with Image.open(folder/name) as im:
                if im.size != (1920,1080):
                    raise ValueError("Wrong board resolution")
                pixels = im.convert("RGB").tobytes()
            for _ in range(seconds*FPS):
                enc.write(pixels)
        for stage,dev in enumerate(("D2","D2","D1") if metrics else ("D2","D1")):
            close_left = stage==1 and metrics
            stamps = np.array([f[dev]["ns"] for f in replay.meta["times"]])
            if np.any(np.diff(stamps) <= 0):
                raise ValueError("Nonmonotonic camera timestamp")
            ts = (stamps-stamps[0])/1e9
            previous = None
            for tick in range(round(ts[-1]*FPS)+1):
                index = int(np.argmin(np.abs(ts-tick/FPS)))
                if index != previous:
                    im = panel(replay, renderer, dev, index, close_left)
                    if previous is None:
                        im.save(folder / ("knife.jpg" if close_left else ("overview.jpg" if dev == "D2" else "wrist.jpg")), quality=96)
                    pixels, previous = im.tobytes(), index
                enc.write(pixels)
            if close_left:
                hold("left_metrics.png",6)
        if metrics:
            hold("joint_effect.png",6)
            hold("right_metrics.png",6)
            return
        im = detail(replay, renderer)
        im.save(folder/"detail.jpg", quality=96)
        pixels = im.tobytes()
        for _ in range(5*FPS):
            enc.write(pixels)


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("folder", type=Path)
    cli.add_argument("--metrics",action="store_true")
    args=cli.parse_args()
    render(args.folder,args.metrics)
