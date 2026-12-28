"""Synchronized before/after comparison for the first two placements."""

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
from .endpoint import BODY, point
from .transfer import DT
from .transfer_video import BASE, MUTED, camera
from .visualize import label

W, H = 764, 384
BEFORE, AFTER, GOLD = "#ff8880", "#53e5c5", "#ffce66"


class Replay:
    def __init__(self, folder):
        self.m = m = mj.MjModel.from_xml_path(str(folder / "model.xml"))
        self.d = mj.MjData(m)
        report = json.loads((folder / "report.json").read_text())
        if not report["passed"]:
            raise ValueError("Incomplete run")
        with np.load(folder / "trajectory.npz") as a:
            start, mid, end = [
                np.flatnonzero((a["phase"] == "move") & (a["step"] == k))[0] - 1 for k in range(3)
            ]
            self.q = a["qpos"][start : end + 1]
            self.split = mid - start
            self.wrist = (a["wrist"][start, 1] - a["wrist"][start : end + 1, 1]) * 1000
            self.tip = (a["tips"][start, 1, 1] - a["tips"][start : end + 1, 1, 1]) * 1000
            y = a["a_end_y"][start : end + 1]
            self.travel = (y[0] - y) * 1000
            self.y = y
            self.reverse = np.maximum.accumulate(self.travel) - self.travel
            self.worst = report["endpoint"]["round_max_reverse_mm"][0]
        m.vis.global_.fovy = 28
        m.vis.map.zfar = 60
        m.vis.map.znear = 0.025
        m.vis.rgba.haze[:] = [0.11, 0.16, 0.215, 1]
        m.geom_size[0, :2] = 0
        m.geom_rgba[0, :3] = [0.13, 0.19, 0.25]
        m.vis.headlight.ambient[:] = [0.44, 0.46, 0.5]
        m.vis.headlight.diffuse[:] = [0.32, 0.32, 0.32]
        m.light_diffuse[0] = [0.42, 0.4, 0.38]
        m.light_dir[0] = [0.4, 0.39, -1]
        self.cam = camera(-40, -13, 0.265, [-0.004, -0.022, 0.06])
        self.r = mj.Renderer(m, H, W)

    def render(self, im, x, i, title, color):
        m, d, r = self.m, self.d, self.r
        d.qpos[:] = self.q[i]
        mj.mj_forward(m, d)
        r.update_scene(d, self.cam)
        view = Image.fromarray(r.render())
        f = d.body(BODY)
        a = point(f)
        if abs(a[1] - self.y[i]) > 1e-9:
            raise ValueError("A does not match trajectory")
        cam = mj.mjv_averageCamera(*r.scene.camera)

        def project(p):
            delta = p - cam.pos
            scale = H * cam.frustum_near / ((cam.frustum_top - cam.frustum_bottom) * (delta @ cam.forward))
            return np.array(
                [W / 2 + delta @ np.cross(cam.forward, cam.up) * scale, H / 2 - delta @ cam.up * scale]
            )

        uv = project(a)
        joint = project(f.xpos)
        b = ImageDraw.Draw(view)
        for t in np.arange(0, 1, 0.12):
            b.line((tuple(uv + t * (joint - uv)), tuple(uv + (t + 0.06) * (joint - uv))), fill=GOLD, width=2)
        px, py = uv
        b.line((px, py, px - 65, py + 48, px - 126, py + 48), fill=GOLD, width=2)
        b.ellipse((px - 12, py - 12, px + 12, py + 12), fill=BASE, outline=GOLD, width=3)
        b.ellipse((px - 4, py - 4, px + 4, py + 4), fill=GOLD)
        b.rounded_rectangle((px - 159, py + 30, px - 119, py + 66), radius=9, fill=BASE)
        label(b, (px - 139, py + 48), "A", 24, GOLD, True, "mm")
        im.paste(view, (x, 126))
        b = ImageDraw.Draw(im)
        label(b, (x + 3, 96), title, 25, color, True)
        label(b, (x + W - 6, 96), f"最大回摆  {self.worst:.2f} mm", 24, color, True, "rm")
        b.rectangle((x, 510, x + W - 1, 605), fill="#132435")
        label(b, (x + 20, 535), f"A 点已退  {self.travel[i]:.2f} mm", 23, GOLD, True)
        label(
            b,
            (x + W - 18, 535),
            f"腕  {self.wrist[i]:.2f}     中指尖  {self.tip[i]:.2f} mm",
            20,
            MUTED,
            anchor="rm",
        )
        # Magnify the horizontal component independently of the perspective view.
        origin = x + 34
        u = origin + 84 * self.travel[i]
        high = u + 84 * self.reverse[i]
        b.line((origin, 576, x + W - 35, 576), fill="#44596b", width=4)
        for k in (0, 2, 4, 6, 8):
            p = origin + 84 * k
            b.line((p, 568, p, 585), fill="#819bad", width=2)
        b.line((origin, 576, u, 576), fill=color, width=5)
        if high - u > 2:
            b.line((u, 576, high, 576), fill=GOLD, width=5)
            b.line((high, 563, high, 589), fill=GOLD, width=3)
        b.ellipse((u - 8, 568, u + 8, 584), fill="white")


def playback(folder, out, still):
    out.mkdir(parents=True, exist_ok=True)
    left, right = [Replay(folder / p) for p in ("coupled", "endpoint")]
    try:
        assert len(left.q) == len(right.q) and left.split == right.split
        n = len(left.q)
        split = left.split
        peak = int(left.reverse.argmax())
        top = int(left.travel[:peak].argmax())

        def tx(i):
            return 106 + round(1432 * i / (n - 1))

        def ty(x):
            return 895 - round(x * 27)

        bg = Image.new("RGB", (1600, 1000), BASE)
        b = ImageDraw.Draw(bg)
        label(b, (25, 36), "A 点连续后退", 32, bold=True)
        label(b, (274, 39), "Wuji 2 右手    /    海绵 V1    /    虚拟护具末端 · 无刀具接触", 21, MUTED)
        b.line((24, 67, 1576, 67), fill="#33495c")
        label(b, (30, 645), "A 点累计后退  /  mm", 21, MUTED)
        for name, x, col in [("原轨迹", 339, BEFORE), ("优化后", 510, AFTER)]:
            b.line((x, 645, x + 44, 645), fill=col, width=4)
            label(b, (x + 57, 645), name, 21, col)
        label(b, (1550, 645), "横条放大水平位移，向右为后退", 20, MUTED, anchor="rm")
        for j in range(0, 9, 2):
            y = ty(j)
            b.line((tx(0), y, tx(n - 1), y), fill="#30465a")
            label(b, (80, y), str(j), 18, MUTED, anchor="rm")
        b.line((tx(split), 673, tx(split), 901), fill="#7896ad", width=2)
        for k in [0, split, n - 1]:
            label(b, (tx(k), 922), f"{k * DT:g} s", 18, MUTED, anchor="mm")
        label(b, ((tx(0) + tx(split)) / 2, 956), "①    食指单独后退", 23, anchor="mm")
        label(b, ((tx(split) + tx(n - 1)) / 2, 956), "②    中指和无名指一起后退", 23, anchor="mm")
        for data, col in ((left, BEFORE), (right, AFTER)):
            b.line([(tx(k), ty(v)) for k, v in enumerate(data.travel)], fill=col, width=4)
        hi = ty(left.travel[top])
        lo = ty(left.travel[peak])
        b.line((tx(top), hi, tx(peak), hi, tx(peak), lo), fill=BEFORE, width=2)
        b.line((tx(peak), lo, tx(peak) + 50, lo + 32), fill=BEFORE, width=2)
        label(b, (tx(peak) + 60, lo + 32), f"回摆 {left.worst:.2f} mm", 22, BEFORE, True)

        def frame(i):
            im = bg.copy()
            left.render(im, 24, i, "原轨迹", BEFORE)
            right.render(im, 812, i, "优化后", AFTER)
            draw = ImageDraw.Draw(im)
            phase = "食指后退" if i < split else "中指与无名指后退"
            label(draw, (1570, 37), f"{phase}     /     0.3×     {i * DT:.3f} s", 24, anchor="rm")
            draw.line((tx(i), 674, tx(i), 901), fill="white", width=2)
            for rec, col in ((left, BEFORE), (right, AFTER)):
                x, y = tx(i), ty(rec.travel[i])
                draw.ellipse((x - 8, y - 8, x + 8, y + 8), fill=col, outline="white", width=2)
            return im

        frame(peak).save(out / "comparison.png")
        series = np.column_stack(
            [np.arange(n) * DT, left.travel, right.travel, left.wrist, right.wrist, left.tip, right.tip]
        )
        np.savetxt(
            out / "comparison.csv",
            series,
            delimiter=",",
            fmt="%.6f",
            comments="",
            header="time_s,original_A_mm,optimized_A_mm,original_wrist_mm,optimized_wrist_mm,original_middle_tip_mm,optimized_middle_tip_mm",
        )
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
            str(out / "comparison.mp4"),
        ]
        with subprocess.Popen(cmd, stdin=subprocess.PIPE) as proc:
            for i in [*range(0, n - 1, 2), n - 1]:
                raw = frame(i).tobytes()
                proc.stdin.write(raw * (15 if i == 0 else 36 if i == n - 1 else 1))
        if proc.returncode:
            raise RuntimeError("Video encoding failed")
    finally:
        left.r.close()
        right.r.close()


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("folder", type=Path)
    cli.add_argument("out", type=Path)
    cli.add_argument("--still", action="store_true")
    args = cli.parse_args()
    playback(args.folder, args.out, args.still)
