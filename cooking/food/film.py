"""Render a saved food experiment. Requires Pillow, ffmpeg and a CJK font."""

import argparse
import json
import subprocess
from functools import lru_cache
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

from ..assets import OUTPUTS

FPS = 25
W, H = 1600, 900
BG = "#0e1c24"
PANEL = "#162a35"
WHITE = "#f2f7f6"
MUTED = "#abc1cb"
GOLD = "#ffd398"
MINT = "#6be3c1"


@lru_cache(None)
def font(size, bold):
    weight = "Bold" if bold else "Regular"
    return ImageFont.truetype(
        f"/usr/share/fonts/opentype/noto/NotoSansCJK-{weight}.ttc", size, index=2
    )


def label(draw, x, y, msg, size=26, color=WHITE, bold=False, anchor="lm"):
    draw.text((x, y), msg, font=font(size, bold), anchor=anchor, fill=color)


def header(title, subtitle, tag):
    im = Image.new("RGB", (W, H), BG)
    g = ImageDraw.Draw(im)
    g.rectangle([32, 23, 38, 59], MINT)
    label(g, 55, 39, title, 34, WHITE, True)
    label(g, W - 34, 40, tag, 25, MINT, True, "rm")
    label(g, 33, 854, subtitle, 24, MUTED)
    return im


def encode(out, frames):
    with subprocess.Popen(
        [
            "ffmpeg",
            "-n",
            "-loglevel",
            "error",
            "-f",
            "rawvideo",
            "-pix_fmt",
            "rgb24",
            "-s",
            f"{W}x{H}",
            "-r",
            str(FPS),
            "-i",
            "-",
            "-an",
            "-c:v",
            "libx264",
            "-preset",
            "fast",
            "-threads",
            "6",
            "-crf",
            "17",
            "-pix_fmt",
            "yuv420p",
            "-movflags",
            "+faststart",
            str(out),
        ],
        stdin=subprocess.PIPE,
    ) as ff:
        for im in frames:
            ff.stdin.write(im.tobytes())
    if ff.returncode:
        raise RuntimeError("Video encoding failed")


def arm_frames(folder, preview):
    import mujoco as mj

    from ..cutting.film750 import camera
    from ..cutting.run import load

    model, trace = load(folder)
    data = mj.MjData(model)
    report = json.loads((folder / "report.json").read_text())
    events = report["events"]
    stamps = np.array([e["time_s"] for e in events])
    times = trace["time_s"]
    phases = {
        "APPROACH": "左手靠近",
        "ESTABLISH_SUPPORT": "三指压稳",
        "SUPPORT_RETREAT": "退腕保持支撑",
        "FOLLOW": "右刀就位",
        "CUT_DOWN": "下刀",
        "SPLIT": "分离",
        "CUT_UP": "提刀",
        "RELEASE_MOVE": "抬指换位",
        "RESEAT": "重新落指",
        "SETTLE": "恢复支撑",
        "HOLD": "保持支撑",
    }
    template = header(
        "平底土豆    /    双臂连续切片",
        "左手  WUJI 2.2  ·  护指器      右手  WUJI 1  ·  固定握刀",
        "M6Lite 750     /     MuJoCo    ×    MCUT",
    )
    tw, th = 1024, 730
    model.vis.global_.offwidth = max(tw, model.vis.global_.offwidth)
    model.vis.global_.offheight = max(th, model.vis.global_.offheight)
    cam = mj.MjvCamera()
    g = ImageDraw.Draw(template)
    g.rectangle((1028, 490, W, 809), fill=PANEL)
    label(g, 1056, 528, "每刀峰值阻力", 26, WHITE, True)
    label(g, 1570, 529, "仿真值  /  N", 22, MUTED, False, "rm")
    peakmax = max(e["peak_drag_n"] for e in events) * 1.15
    xs = np.linspace(1080, 1546, len(stamps))
    for j, x in enumerate(xs):
        label(g, x, 776, str(j + 1), 21, MUTED, False, "mm")
        g.rounded_rectangle((x - 12, 594, x + 12, 742), 5, fill="#233e49")
    N = round(times[-1] * FPS)
    indices = [0, 146, 502, 875, 951] if preview else range(N)
    with mj.Renderer(model, th, tw) as renderer:
        for k in indices:
            t = k / FPS
            i = max(0, np.searchsorted(times, t + 1e-8, side="right") - 1)
            data.time = times[i]
            data.qpos[:] = trace["qpos"][i]
            data.qvel[:] = trace["qvel"][i]
            data.mocap_pos[:] = trace["poses"][i, :, :3]
            data.mocap_quat[:] = trace["poses"][i, :, 3:]
            mj.mj_forward(model, data)
            frame = template.copy()
            cam.lookat[:] = [0.432, -0.011, 0.302]
            cam.azimuth, cam.elevation, cam.distance = 159, -28, 0.355
            renderer.update_scene(data, camera=cam)
            frame.paste(Image.fromarray(renderer.render()), (0, 80))
            camera(cam)
            cam.distance = 1.32
            renderer.update_scene(data, camera=cam)
            full = Image.fromarray(renderer.render()).resize((572, 406), Image.Resampling.LANCZOS)
            frame.paste(full, (1028, 80))
            g = ImageDraw.Draw(frame)
            n = int(np.searchsorted(stamps, t + 1e-8, side="right"))
            g.rounded_rectangle((22, 102, 300, 162), 10, fill=BG)
            label(g, 42, 130, phases[trace["phase"][i]], 27, MINT, True)
            label(g, 278, 131, f"{t:05.2f} s", 21, WHITE, False, "rm")
            for j, x in enumerate(xs[:n]):
                peak = events[j]["peak_drag_n"]
                y = 742 - 148 * peak / peakmax
                color = GOLD if j == n - 1 else MINT
                g.rounded_rectangle((x - 12, y, x + 12, 742), 5, fill=color)
                label(g, x, y - 20, f"{peak:.2f}", 19, color, False, "mm")
            label(
                g,
                W - 33,
                854,
                f"已切  {n} / {len(events)}  刀      共  {n + 1}  块",
                28,
                GOLD,
                True,
                "rm",
            )
            g.rectangle((0, H - 6, W * (k + 1) / N, H), fill=MINT)
            yield frame


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("mode", choices=["arm", "foods"])
    p.add_argument("--root", type=Path, default=OUTPUTS / "food_physics_v1")
    p.add_argument("--preview", action="store_true")
    a = p.parse_args()
    out = a.root / "films"
    out.mkdir(exist_ok=True)
    if a.mode == "arm":
        frames = arm_frames(a.root / "arm", a.preview)
    else:
        from .food_render import food_frames

        frames = food_frames(a.root / "foods", a.preview)
    if a.preview:
        for i, frame in enumerate(frames):
            frame.save(out / f"{a.mode}_preview_{i:02}.jpg", quality=93)
    else:
        encode(out / (a.mode + ".mp4"), frames)


if __name__ == "__main__":
    main()
