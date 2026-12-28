"""Matched four-way playback of measured finger/guard height variants."""

import argparse
import json
import os
import subprocess
from pathlib import Path

os.environ.setdefault("MUJOCO_GL", "egl")
import mujoco as mj
import numpy as np
from PIL import Image, ImageDraw

from . import LOCAL
from .transfer import DT
from .transfer_video import BASE, MUTED, camera
from .visualize import label

COLORS = ("#47e4c8", "#ffad55", "#c1a0ff", "#ffdf65")
LABELS = ("食指", "中指", "无名指", "A 点")
W, H = 488, 302


class Record:
    def __init__(self, path):
        self.r = json.loads((path / "report.json").read_text())
        with np.load(path / "trajectory.npz") as a:
            start, split, end = [
                np.flatnonzero((a["phase"] == "move") & (a["step"] == k))[0] - 1 for k in range(3)
            ]
            self.q = a["qpos"][start : end + 1]
            self.split = split - start
            self.points = np.concatenate(
                [a["tips"][start : end + 1], a["guard_end_xyz"][start : end + 1, None, :]], axis=1
            )
            self.z = 1000 * (self.points[:, :, 2] - self.points[0, :, 2])
            self.z[self.split :, 1:3] -= self.z[self.split, 1:3].copy()
            self.peak = np.r_[
                [h for s in self.r["steps"][:2] for h in s["tip_lift_mm"]],
                1000 * (a["guard_xyz"][start + 1 : end + 1, :, 2].max() - self.points[0, 3, 2]),
            ]
        self.targets = self.r["target_lift_mm"]


def video(folder, out, mode, still):
    if mode == "grid":
        cases = [folder / "grid" / f"{i}_{i}_{i}" for i in range(4, 8)]
        title = "三指等高指令"
    elif mode == "mixed":
        cases = [folder / "grid" / v for v in ("8.5_8.5_8.5", "7_7_7", "6_7_6")] + [
            folder / "fine" / "6_6.5_6"
        ]
        title = "独立调整三指抬升"
    else:
        cases = sorted([p for p in (folder / mode).iterdir() if (p / "report.json").exists()])
        title = "A 点实测抬升" if mode == "a_target" else "三指实测抬升"
    records = [Record(p) for p in cases]
    assert len(records) == 4 and len({(len(r.q), r.split) for r in records}) == 1
    n = len(records[0].q)
    split = records[0].split
    m = mj.MjModel.from_xml_path(str(cases[0] / "model.xml"))
    d = mj.MjData(m)
    m.vis.global_.orthographic = True
    m.vis.global_.fovy = 0.089
    m.vis.map.znear = 0.01
    m.vis.map.zfar = 60
    m.geom_rgba[0, :3] = [0.11, 0.15, 0.20]
    m.geom_size[0, :2] = 0
    m.vis.headlight.ambient[:] = [0.45, 0.45, 0.45]
    m.vis.headlight.diffuse[:] = [0.3, 0.3, 0.3]
    m.light_diffuse[0] = [0.45, 0.43, 0.4]
    m.light_dir[0] = [0.36, 0.38, -1]
    side = mode == "a_target"
    cam = camera(0 if side else -62, 0, 0.32, [0, 0.003, 0.064])
    bg = Image.new("RGB", (1600, 1000), BASE)
    b = ImageDraw.Draw(bg)
    label(b, (25, 39), title, 32, bold=True)
    label(b, (405, 43), "右手 Wuji 2   /   护具碰撞开启   /   0.3×", 21, MUTED)
    for j, rec in enumerate(records):
        x = 24 + (j % 2) * 786
        y = 85 + (j // 2) * 428
        b.rectangle((x, y, x + 764, y + 409), fill="#132436")
        caption = f"{j + 4} mm" if mode != "mixed" else ("原基线" if j == 0 else "方案 " + str(j))
        label(b, (x + 16, y + 30), caption, 25, bold=True)
        target = " / ".join(f"{v:.2f}".rstrip("0").rstrip(".") for v in rec.targets)
        label(b, (x + 748, y + 30), "指尖目标    " + target + " mm", 19, MUTED, anchor="rm")
        label(b, (x + 584, y + 88), "当前", 17, MUTED, anchor="mm")
        label(b, (x + 716, y + 88), "峰值", 17, MUTED, anchor="mm")
        for k, (name, col) in enumerate(zip(LABELS, COLORS)):
            cy = y + 125 + k * 63
            label(b, (x + 508, cy), name, 18, col, True)
            label(b, (x + 737, cy), f"{rec.peak[k]:.2f}", 22, col, True, "rm")
            b.rectangle((x + 509, cy + 21, x + 736, cy + 27), fill="#354c60")
        back = rec.r["endpoint"]["max_reverse_mm"]
        label(b, (x + 15, y + 386), f"护具间隙  {rec.r['index_min_gap_mm']:.2f} mm", 18, MUTED)
        label(
            b,
            (x + 746, y + 386),
            f"A 点水平回摆  {back:.4f} mm",
            19,
            "#ff9b82" if back > 0 else COLORS[0],
            True,
            "rm",
        )
    label(
        b,
        (24, 964),
        "指尖目标按食指、中指、无名指排列    /    高度单位 mm    /    A 点从起步计，指尖从各自换位前计",
        19,
        MUTED,
    )

    def draw(i, r):
        img = bg.copy()
        b = ImageDraw.Draw(img)
        phase = "食指单独后退" if i < split else "中指与无名指一起后退"
        label(b, (1570, 40), f"{phase}      {i * DT:.3f} s", 23, anchor="rm")
        for j, rec in enumerate(records):
            x = 24 + (j % 2) * 786
            y = 85 + (j // 2) * 428
            d.qpos[:] = rec.q[i]
            mj.mj_forward(m, d)
            r.update_scene(d, cam)
            view = Image.fromarray(r.render())
            pen = ImageDraw.Draw(view)
            c = mj.mjv_averageCamera(*r.scene.camera)
            scale = H / (c.frustum_top - c.frustum_bottom)
            uv = rec.points - c.pos
            xx = W / 2 + uv @ np.cross(c.forward, c.up) * scale
            yy = H / 2 - uv @ c.up * scale
            for k in [3] if side else [0, 1, 2, 3]:
                u, v = xx[i, k], yy[i, k]
                rr = 8 if k == 3 else 5
                if k == 3:
                    track = list(zip(xx[: i + 1, k], yy[: i + 1, k]))
                    if i > 0:
                        pen.line(track, fill=BASE, width=5)
                        pen.line(track, fill=COLORS[3], width=2)
                    pen.line((u, v, u - 32, v - 21, u - 62, v - 21), fill=COLORS[3], width=2)
                    label(pen, (u - 74, v - 21), "A", 18, COLORS[3], True, "mm")
                pen.ellipse((u - rr, v - rr, u + rr, v + rr), fill=BASE, outline=COLORS[k], width=2)
                pen.ellipse((u - 2, v - 2, u + 2, v + 2), fill=COLORS[k])
            img.paste(view, (x + 8, y + 57))
            for k, col in enumerate(COLORS):
                cy = y + 125 + k * 63
                height = rec.z[i, k]
                label(
                    b,
                    (x + 638, cy),
                    f"{height:.2f}" if height >= 0.005 or height < -0.005 else "0.00",
                    19,
                    anchor="rm",
                )
                bar = round(227 * max(0, height) / 9)
                if bar:
                    b.rectangle((x + 509, cy + 21, x + 509 + bar, cy + 27), fill=col)
        return img

    out.mkdir(exist_ok=True, parents=True)
    with mj.Renderer(m, H, W) as r:
        draw(split + 91, r).save(out / (mode + ".png"))
        if still:
            return
        cmd = [
            str(LOCAL / "runtime/bin/ffmpeg"),
            "-loglevel",
            "error",
            "-n",
            "-f",
            "rawvideo",
            "-pix_fmt",
            "rgb24",
            "-s",
            "1600x1000",
            "-r",
            "30",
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
            str(out / (mode + ".mp4")),
        ]
        with subprocess.Popen(cmd, stdin=subprocess.PIPE) as proc:
            for i in [*range(0, n - 1, 2), n - 1]:
                proc.stdin.write(draw(i, r).tobytes() * (18 if i == 0 else 45 if i == n - 1 else 1))
        if proc.returncode:
            raise RuntimeError("Video encoding failed")


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("folder", type=Path)
    cli.add_argument("out", type=Path)
    cli.add_argument("mode", choices=["grid", "mixed", "a_target", "tip_target"])
    cli.add_argument("--still", action="store_true")
    args = cli.parse_args()
    video(args.folder, args.out, args.mode, args.still)
