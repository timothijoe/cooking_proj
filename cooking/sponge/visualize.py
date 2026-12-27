"""Render the simulated MuJoCo trajectories, paired with the true mid-plane node slice."""

import os

os.environ.setdefault("MUJOCO_GL", "egl")
import csv
import json
import subprocess
from functools import lru_cache

import mujoco as mj
import numpy as np
from PIL import Image, ImageDraw, ImageFont


@lru_cache(None)
def font(n, bold=False):
    return ImageFont.truetype(
        "/usr/share/fonts/opentype/noto/NotoSansCJK-" + ("Bold" if bold else "Regular") + ".ttc", n, index=2
    )


def label(d, xy, msg, n, color="#e7edf2", bold=False, anchor="lm"):
    d.text(xy, msg, font=font(n, bold), fill=color, anchor=anchor)


class Record:
    def __init__(self, folder, local):
        self.local = local
        self.m = mj.MjModel.from_xml_path(str(folder / "model.xml"))
        self.d = mj.MjData(self.m)
        self.a = dict(np.load(folder / "trajectory.npz"))
        self.trace = list(csv.DictReader((folder / "trace.csv").read_text().splitlines()))
        self.rest = json.loads((folder / "summary.json").read_text())["states"][0]["center_mm"]
        self.renderer = mj.Renderer(self.m, 336, 624)

    def draw(self, image, d, i):
        ox = 648 if self.local else 8
        a = self.a
        frame = int(a["step"][i])
        row = self.trace[frame]
        self.d.qpos[:] = a["qpos"][i]
        mj.mj_forward(self.m, self.d)
        assert np.allclose(self.d.flexvert_xpos, a["xyz"][i], atol=1e-9)
        self.renderer.update_scene(self.d, camera="profile")
        image.paste(Image.fromarray(self.renderer.render()), (ox, 144))
        teal = "#6be0d6"
        yellow = "#ffcb81"
        label(d, (ox + 24, 108), "圆头局部按压" if self.local else "整面均布压力", 26, bold=True)
        force = (
            "接触力  {:.2f} N".format(max(0, float(row["normal_N"])))
            if self.local
            else "压力  {:.2f} kPa".format(float(row["nominal_kPa"]))
        )
        label(d, (ox + 598, 108), force, 24, teal, True, "rm")
        drop = self.rest - float(row["center_mm"])
        label(d, (ox + 24, 516), "中心纵剖面", 21)
        label(d, (ox + 597, 516), f"中心压缩  {max(0, drop):.2f} mm", 24, yellow, True, "rm")
        # Exact material section through y=0 in the undeformed grid. Horizontal and vertical scales match.
        mid = np.flatnonzero(np.isclose(a["xyz0"][:, 1], 0))
        pts = a["xyz"][i, mid].reshape(9, 4, 3)[:, :, [0, 2]] * 1000
        px = pts * np.array([4.7, -4.7]) + np.array([ox + 312, 729])

        def path(p):
            return [tuple(t) for t in p]

        d.polygon(path(np.concatenate([px[:, -1], px[::-1, 0]])), fill="#224750")
        for k in range(4):
            d.line(path(px[:, k]), fill="#437480", width=2)
        for line in px:
            d.line(path(line), fill="#437480", width=2)
        d.line(path(px[:, -1]), fill=teal, width=4)
        base = 729 - 4.7 * (self.rest - 0.4)
        for x in range(ox + 61, ox + 568, 13):
            d.line((x, base, x + 7, base), fill="#cfdae0", width=2)
        for x, y in px[:, -1]:
            d.ellipse((x - 4, y - 4, x + 4, y + 4), fill=teal)
        if drop > 0.1:
            x, y = px[4, -1]
            d.line((x, base, x, y), fill=yellow, width=3)
            d.ellipse((x - 5, y - 5, x + 5, y + 5), fill=yellow)
        magnitude = max(0, float(row["normal_N"])) / 2.25 if self.local else float(row["nominal_kPa"]) / 1.5
        if magnitude > 0.03:
            for k in [4] if self.local else range(9):
                x, y = px[k, -1]
                y -= 10
                d.line((x, y - 9 - 22 * magnitude, x, y), fill=yellow, width=3)
                d.polygon([(x - 6, y - 8), (x + 6, y - 8), (x, y)], fill=yellow)
        d.line((ox + 45, 733, ox + 579, 733), fill="#69808e", width=2)
        return row


def render(folder, out):
    out.mkdir(exist_ok=False, parents=True)
    records = [Record(folder / "uniform", False), Record(folder / "local", True)]
    n = len(records[0].a["step"])
    assert np.array_equal(records[0].a["step"], records[1].a["step"])
    fps = 25
    pipe = subprocess.Popen(
        [
            "ffmpeg",
            "-hide_banner",
            "-loglevel",
            "error",
            "-n",
            "-f",
            "rawvideo",
            "-pix_fmt",
            "rgb24",
            "-s",
            "1280x820",
            "-r",
            str(fps),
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
            str(out / "pressure.mp4"),
        ],
        stdin=subprocess.PIPE,
    )
    try:
        for i in range(n):
            im = Image.new("RGB", (1280, 820), "#101e29")
            d = ImageDraw.Draw(im)
            label(d, (32, 38), "海绵受压与回弹", 31, bold=True)
            label(d, (317, 40), "MuJoCo   /   试设材料参数", 20, "#a6bbc9")
            for r in records:
                row = r.draw(im, d, i)
            stage = {"rest": "静置", "load": "加压", "release": "卸载", "recovered": "回弹"}.get(
                row["phase"], "保压"
            )
            label(
                d,
                (1247, 40),
                "{}    {:.3f} s    ·    8 倍慢放".format(stage, float(row["s"])),
                21,
                "#c6d6df",
                False,
                "rm",
            )
            d.line((30, 72, 1250, 72), fill="#354b5a", width=2)
            d.line((30, 72, 30 + 1220 * i / (n - 1), 72), fill="#67ddd1", width=3)
            d.line((640, 92, 640, 744), fill="#354b5a", width=1)
            label(
                d,
                (38, 781),
                "虚线  初始顶面节点      青线  当前顶面节点      黄箭头  受力方向",
                20,
                "#c1d4df",
            )
            label(d, (1245, 781), "仿真预测，未用实物标定", 20, "#ffcb81", False, "rm")
            if i == 125:
                im.save(out / "pressure.png")
            pipe.stdin.write(im.tobytes())
    finally:
        for r in records:
            r.renderer.close()
        pipe.stdin.close()
        if pipe.wait():
            raise RuntimeError("ffmpeg failed")
