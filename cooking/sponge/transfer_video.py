"""Render saved rollouts with synchronized contact and displacement traces."""

import argparse
import json
import os
import shutil
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

os.environ.setdefault("MUJOCO_GL", "egl")
import mujoco as mj
import numpy as np
from PIL import Image, ImageDraw

from . import LOCAL
from .visualize import label

NAMES = ("腕部", "食指", "中指", "无名指")
COLORS = ("#cadaef", "#37e0c1", "#ffb253", "#b79bff")
MUTED = "#9fbbce"
BASE = "#0c1621"
WIDTH, HEIGHT = 1600, 900
FPS = 30


def camera(az, el, distance, target):
    cam = mj.MjvCamera()
    cam.azimuth, cam.elevation, cam.distance = az, el, distance
    cam.lookat[:] = target
    return cam


def playback(folder, filename):
    a = dict(np.load(folder / "trajectory.npz"))
    report = json.loads((folder / "report.json").read_text())
    root = ET.parse(folder / "model.xml").getroot()
    ET.SubElement(
        root.find("asset"),
        "texture",
        type="skybox",
        builtin="gradient",
        rgb1=".05 .09 .14",
        rgb2=".17 .23 .29",
        width="256",
        height="1536",
    )
    m = mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
    d = mj.MjData(m)
    m.vis.rgba.haze[:] = [0.11, 0.16, 0.215, 1]
    m.vis.global_.fovy = 28
    m.vis.map.zfar = 60
    m.vis.map.znear = 0.025
    m.vis.map.shadowscale = 1.9
    m.vis.headlight.ambient[:] = [0.41, 0.43, 0.47]
    m.vis.headlight.diffuse[:] = [0.30, 0.30, 0.30]
    m.light_diffuse[0] = [0.45, 0.43, 0.40]
    m.geom_rgba[0, :3] = [0.13, 0.19, 0.25]
    m.geom_size[0, :2] = 0.0
    m.light_dir[0] = [0.36, 0.38, -1.0]
    front = camera(-60, -14, 0.371, [0, -0.053, 0.04])
    side = camera(-23, -6, 0.35, [0, -0.055, 0.051])
    t = a["time"]
    contact = a["forces"].mean(axis=1) > 0.05
    origin = np.argmax(a["phase"] == "move") - 1
    y = np.column_stack([a["wrist"][:, 1], a["tips"][:, :, 1]])
    distance = (y[origin] - y) * 1000
    distance[:origin] = 0.0

    def axis(i):
        return round(233 + 1321 * i / (len(t) - 1))

    plate = Image.new("RGB", (WIDTH, HEIGHT), BASE)
    b = ImageDraw.Draw(plate)
    label(b, (32, 42), "右手倒手", 36, bold=True)
    label(b, (219, 45), "WUJI 2     /     M6Lite-750     /     海绵 V1", 22, MUTED)
    mode = {"coupled": "协同抬腕", "endpoint": "A 点连续后退", "level": "等高退腕", "long": "大步等高"}[
        report["profile"]
    ]
    label(b, (1562, 43), mode + "   /   仿真 0.5×", 23, MUTED, anchor="rm")
    b.rectangle((1076, 396, 1583, 681), fill="#132435")
    label(b, (1103, 434), "相对桌面的累计后退", 24, bold=True)
    label(b, (1554, 434), "mm", 20, MUTED, anchor="rm")
    label(b, (34, 720), "指尖接触", 24, bold=True)
    label(b, (153, 721), "色带表示接触海绵，空白表示离开", 19, MUTED)
    for j in range(3):
        cy = 768 + 43 * j
        color = COLORS[j + 1]
        label(b, (35, cy), NAMES[j + 1], 22, color, True)
        b.rectangle((axis(0), cy - 7, axis(len(t) - 1), cy + 7), fill="#223341")
        changes = np.flatnonzero(np.diff(np.r_[False, contact[:, j], False]))
        for start, stop in changes.reshape(-1, 2):
            b.rounded_rectangle((axis(start), cy - 7, axis(stop - 1), cy + 7), radius=4, fill=color)
    for step in report["steps"]:
        x = axis(np.searchsorted(t, step["start_s"] - 0.001))
        b.line((x, 747, x, 875), fill="#567084", width=1)

    def draw(i):
        frame = plate.copy()
        d.qpos[:] = a["qpos"][i]
        mj.mj_forward(m, d)
        if not np.allclose(d.body("r_mount").xpos, a["wrist"][i], atol=1e-8):
            raise ValueError("Inconsistent replay")
        for view, cam, xy in ((main, front, (16, 86)), (detail, side, (1076, 86))):
            # Average a small area light over identical simulation states.
            rgb = 0
            for x, z in ((0.32, 0.31), (0.47, 0.33), (0.35, 0.46), (0.49, 0.47)):
                m.light_dir[0] = [x, z, -1]
                mj.mj_camlight(m, d)
                view.update_scene(d, camera=cam)
                rgb = rgb + view.render().astype(np.uint16)
            frame.paste(Image.fromarray((rgb // 4).astype(np.uint8)), xy)
        b = ImageDraw.Draw(frame)
        step = a["step"][i]
        if a["phase"][i] == "move":
            msg = ("食指单独后退", "中指与无名指一起后退")[step % 2]
            msg = f"第 {step // 2 + 1} 轮    /    {msg}"
        elif step == 0:
            msg = "三指下探，建立支撑"
        elif i == len(t) - 1:
            msg = "两轮完成，三指支撑"
        else:
            msg = "落指，恢复三指支撑"
        label(b, (972, 42), msg, 28, bold=True, anchor="mm")
        label(b, (1100, 117), "侧视", 19, bold=True)
        dz = 1000 * (a["wrist"][i, 2] - a["wrist"][origin, 2])
        label(
            b, (1562, 357), f"腕高变化  {dz if abs(dz) > 0.05 else 0.0:+.1f} mm", 20, bold=True, anchor="rm"
        )
        label(b, (1558, 721), f"仿真时间   {t[i]:.2f}  /  {t[-1]:.2f} s", 20, MUTED, anchor="rm")
        for j, value in enumerate(distance[i]):
            cy = 489 + 49 * j
            label(b, (1104, cy), NAMES[j], 22, COLORS[j], True)
            b.rounded_rectangle((1200, cy - 6, 1468, cy + 6), radius=6, fill="#293c51")
            end = 1200 + round(268 * np.clip(value / round(report["wrist_total_mm"]), 0, 1))
            if end > 1200:
                b.rounded_rectangle((1200, cy - 6, end, cy + 6), radius=6, fill=COLORS[j])
            label(b, (1554, cy), f"{value if abs(value) > 0.05 else 0.0:.1f}", 23, bold=True, anchor="rm")
        for j, down in enumerate(contact[i]):
            label(b, (131, 768 + 43 * j), "接触" if down else "离开", 20, COLORS[j + 1] if down else MUTED)
        x = axis(i)
        b.line((x, 749, x, 873), fill="white", width=3)
        b.polygon(((x - 7, 741), (x + 7, 741), (x, 751)), fill="white")
        return frame

    filename.parent.mkdir(parents=True, exist_ok=True)
    exe = shutil.which("ffmpeg") or LOCAL / "runtime/bin/ffmpeg"
    cmd = [
        exe,
        "-loglevel",
        "error",
        "-n",
        "-f",
        "rawvideo",
        "-pix_fmt",
        "rgb24",
        "-s",
        "1600x900",
        "-r",
        str(FPS),
        "-i",
        "-",
        "-an",
        "-c:v",
        "libx264",
        "-crf",
        "16",
        "-pix_fmt",
        "yuv420p",
        "-movflags",
        "+faststart",
        filename,
    ]
    with (
        mj.Renderer(m, 596, 1048) as main,
        mj.Renderer(m, 298, 508) as detail,
        subprocess.Popen(cmd, stdin=subprocess.PIPE) as enc,
    ):
        for ts in np.arange(0, t[-1], 0.5 / FPS):
            frame = draw(min(len(t) - 1, np.searchsorted(t, ts)))
            enc.stdin.write(frame.tobytes())
        last = draw(len(t) - 1).tobytes()
        for _ in range(FPS):
            enc.stdin.write(last)
    if enc.returncode:
        raise RuntimeError("Video encoding failed")


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("folder", type=Path)
    cli.add_argument("filename", type=Path)
    args = cli.parse_args()
    playback(args.folder, args.filename)
