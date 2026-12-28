"""Compare two unguarded knife runs, synchronised to the first index swing."""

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
from .knife_follow import DT, Monitor, blade_points
from .right_hand import FINGERS
from .transfer_video import BASE, MUTED, camera
from .visualize import label

W, H = 764, 426
RED, TEAL, GOLD, BLUE = "#ff6268", "#56ead3", "#ffbb57", "#80caff"


def project(scene, points):
    c = mj.mjv_averageCamera(*scene.camera)
    delta = points - c.pos
    scale = H * c.frustum_near / (c.frustum_top - c.frustum_bottom) / (delta @ c.forward)
    return list(zip(W / 2 + (delta @ np.cross(c.forward, c.up)) * scale, H / 2 - (delta @ c.up) * scale))


class View:
    def __init__(self, folder):
        self.info = json.loads((folder / "report.json").read_text())
        self.m = m = mj.MjModel.from_xml_path(str(folder / "model.xml"))
        self.d = mj.MjData(m)
        self.cam = camera(-58, -13, 0.256, [-0.006, -0.007, 0.061])
        self.edge = blade_points()[1].copy()
        self.edge[:, 2] = 0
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
        for g in np.flatnonzero((m.geom_bodyid == m.body("knife").id) & (m.geom_matid >= 0)):
            if m.geom_size[g, 0] < 0.003:
                m.geom_matid[g] = -1
                m.geom_rgba[g] = [0.55, 0.74, 0.85, 0.24]
        self.r = mj.Renderer(m, H, W)
        s = self.info["start_sample"]
        with np.load(folder / "trajectory.npz") as a:
            self.q = a["qpos"][s - 1 :]
            self.sub = a["subs"][s:]
            self.wrist = (a["wrist"][s - 1, 1] - a["wrist"][s - 1 :, 1]) * 1000
        self.travel = (self.q[:, 27] - self.q[0, 27]) * 1000

    def image(self, i):
        m, d, r = self.m, self.d, self.r
        d.qpos[:] = self.q[i]
        mj.mj_forward(m, d)
        r.update_scene(d, self.cam)
        im = Image.fromarray(r.render())
        draw = ImageDraw.Draw(im)
        body = d.body("knife")
        edge = project(r.scene, self.edge @ body.xmat.reshape(3, 3).T + body.xpos)
        draw.line(edge, fill="#c3ecff", width=3)
        # Force-weighted location at the strongest sample within this 5 ms interval.
        block = self.sub[min(i, len(self.sub) - 1)]
        for j, color in enumerate((RED, GOLD)):
            row = block[block[:, 7 + j].argmax()]
            if row[7 + j] > 0:
                x, y = project(r.scene, row[None, 20 + 3 * j : 23 + 3 * j])[0]
                draw.ellipse((x - 13, y - 13, x + 13, y + 13), outline=BASE, width=6)
                draw.ellipse((x - 12, y - 12, x + 12, y + 12), outline=color, width=4)
                draw.ellipse((x - 4, y - 4, x + 4, y + 4), fill=color)
        return im

    def panel(self, img, x, i):
        draw = ImageDraw.Draw(img)
        h = self.info["height_mm"]
        good = self.info["face_only_follow"]
        color = TEAL if good else RED
        status = "中指全程贴平刀面" if good else "中指脱离，食指碰刀"
        label(
            draw,
            (x + 3, 105),
            f"{'斜置' if self.info['tilt_deg'] else '竖直'}   /   刃高 {h} mm",
            26,
            bold=True,
        )
        label(draw, (x + W - 5, 105), status, 25, color, True, "rm")
        img.paste(self.image(i), (x, 136))
        draw.rectangle((x, 562, x + W - 1, 898), fill="#122334")
        block = self.sub[min(i, len(self.sub) - 1)]
        hit = block[:, 7].max() > 0
        gap = block[:, 13].min() * 1000
        msg = "食指碰刀" if hit else f"食指间隙   {max(0, gap):.2f} mm"
        label(draw, (x + 20, 594), msg, 23, RED if hit else TEAL, True)
        label(draw, (x + W - 20, 594), f"刀后退   {self.travel[i]:.2f} mm", 23, BLUE, True, "rm")
        origin = x + 127
        span = W - 160

        def axis(k):
            return origin + round(k * span / len(self.sub))

        def ordinate(y):
            return 742 - round(25 * y)

        for v in (0, 2, 4):
            y = ordinate(v)
            draw.line((origin, y, axis(len(self.sub)), y), fill="#33495c")
            label(draw, (origin - 13, y), str(v), 17, MUTED, anchor="rm")
        for j, (title, series, ink) in enumerate([("腕", self.wrist, "#b6c3d2"), ("刀", self.travel, BLUE)]):
            y = 657 + j * 40
            label(draw, (x + 18, y), title, 20, ink)
            draw.line((x + 45, y, x + 74, y), ink, width=3)
            points = [(axis(k), ordinate(v)) for k, v in enumerate(series)]
            draw.line(points, ink, width=3 if j else 2)
            px, py = points[i]
            draw.ellipse((px - 5, py - 5, px + 5, py + 5), fill=ink)
        label(draw, (x + 18, 738), "mm", 16, MUTED)
        for j, (title, col, ink) in enumerate([("中指贴刀", 8, GOLD), ("食指碰刀", 7, RED)]):
            y = 783 + 37 * j
            label(draw, (x + 18, y), title, 20, ink)
            draw.rectangle((origin, y - 10, origin + span, y + 10), fill="#2a4154")
            for k, fraction in enumerate((self.sub[:, :, col] > 0).mean(axis=1)):
                if fraction:
                    draw.rectangle(
                        (axis(k), y + 10 - round(fraction * 20), axis(k + 1) - 1, y + 10), fill=ink
                    )
        draw.line((axis(i), 627, axis(i), 838), fill="white", width=2)
        for t in [0, 0.3, 0.6, 0.9, len(self.sub) * DT]:
            label(draw, (axis(t / DT), 855), f"{t:g} s", 17, MUTED, anchor="mm")
        msg = (
            f"食指最近 {self.info['index_min_gap_mm']:.2f} mm"
            if not self.info["index_contact_steps"]
            else f"食指累计碰刀 {self.info['index_loaded_ms']:g} ms"
        )
        label(
            draw,
            (x + W // 2, 915),
            f"全程    {msg}     /     刀净后退 {self.info['knife_net_mm']:.2f} mm",
            22,
            color,
            True,
            "mm",
        )


def section(m, d, g, axis, origin):
    """Plane section of the convex collision hull perpendicular to the blade length."""
    i = m.geom_dataid[g]
    vertices = m.mesh_vert[m.mesh_vertadr[i] : m.mesh_vertadr[i] + m.mesh_vertnum[i]]
    # MuJoCo mesh_graph packs vertex indices, adjacency and then hull triangles.
    graph = m.mesh_graph[m.mesh_graphadr[i] :]
    nv, nf = graph[:2]
    start = 2 + 3 * nv + 3 * nf
    triangles = graph[start : start + 3 * nf].reshape(-1, 3)
    points = (vertices @ d.geom_xmat[g].reshape(3, 3).T + d.geom_xpos[g] - origin) @ axis
    a = points[triangles.ravel()]
    b = points[np.roll(triangles, 1, axis=1).ravel()]
    cross = (a[:, 0] <= 0) & (b[:, 0] > 0)
    if not cross.any():
        return []
    a, b = a[cross], b[cross]
    p = (a + (b - a) * (a[:, :1] / (a[:, :1] - b[:, :1])))[:, 1:] * 1000
    return p[np.argsort(np.arctan2(*(p - p.mean(axis=0)).T[::-1]))]


def sections(view, out):
    m, d = view.m, view.d
    i = round(view.info["index_closest_s"] / DT)
    d.qpos[:] = view.q[i]
    mj.mj_forward(m, d)
    monitor = Monitor(m)
    tool = d.body("knife")
    along = tool.xmat.reshape(3, 3)[:, 0]
    axis = np.column_stack([along, np.cross(along, [0, 0, 1]), [0, 0, 1]])
    im = Image.new("RGB", (1520, 880), BASE)
    draw = ImageDraw.Draw(im)
    label(draw, (36, 44), "食指最接近刀身的时刻", 34, bold=True)
    label(
        draw,
        (1480, 44),
        f"斜置 39 mm    /    {i * DT:.3f} s    /    垂直于刀长的两个剖面",
        23,
        MUTED,
        anchor="rm",
    )
    for j, (name, ink) in enumerate([("食指", TEAL), ("中指", GOLD)]):
        ids = monitor.ids[j + 1]
        gap = np.inf
        for g in ids:
            pair = np.empty(6)
            dist = mj.mj_geomDistance(m, d, g, monitor.blade, 0.1, pair)
            if dist < gap:
                gap = dist
                closest = pair.reshape(2, 3)
        origin = closest.mean(axis=0)
        origin[2] = 0
        x = 30 + j * 750
        panel = Image.new("RGB", (710, 562), "#112434")
        pen = ImageDraw.Draw(panel)

        def pixel(h, z):
            return (240 + 10 * h, 550 - 10 * (z - 30))

        for z in range(30, 90, 10):
            y = pixel(0, z)[1]
            pen.line((0, y, 710, y), fill="#233d52")
            label(pen, (14, y - 12), str(z), 16, MUTED)
        for g in [monitor.blade, *ids]:
            poly = section(m, d, g, axis, origin)
            if len(poly):
                blade = g == monitor.blade
                pen.polygon(
                    [pixel(*p) for p in poly],
                    fill="#456781" if blade else "#175358" if not j else "#704829",
                    outline=BLUE if blade else ink,
                    width=2,
                )
                if blade:
                    ex, ey = pixel(*poly[poly[:, 1].argmin()])
                    pen.line((ex, ey, ex - 60, ey + 19, ex - 109, ey + 19), fill=BLUE, width=2)
                    label(pen, (ex - 85, ey + 40), "刃口", 18, BLUE, anchor="mm")
        a, b = [pixel(*p) for p in ((closest - origin) @ axis)[:, 1:] * 1000]
        px, py = (a[0] + b[0]) / 2, (a[1] + b[1]) / 2
        pen.line((*a, *b), fill="white", width=4)
        for u, v in (a, b):
            pen.ellipse((u - 4, v - 4, u + 4, v + 4), fill="white")
        pen.line((px, py, px - 93, py - 54, 52, py - 54), fill="white", width=2)
        label(pen, (55, py - 76), f"{gap * 1000:.2f} mm" if j == 0 else "贴合", 22, bold=True)
        label(pen, (580, 518), "10 mm", 16, MUTED, anchor="mm")
        pen.line((530, 540, 630, 540), fill=MUTED, width=3)
        label(draw, (x, 112), name + "  /  " + ("未碰刀" if j == 0 else "贴住平刀面"), 27, ink, True)
        lip = view.info["min_lip_gap_mm_5ms"][FINGERS[j]]
        label(draw, (x + 710, 112), f"全程距刃口最近 {lip:.2f} mm", 21, MUTED, anchor="rm")
        im.paste(panel, (x, 150))
    label(
        draw,
        (36, 760),
        "白点标出此刻指节与刀身的最近位置。两张图分别沿各自的最近点剖开，纵轴为距桌面高度（mm）。",
        22,
    )
    label(
        draw,
        (36, 814),
        "刃口间隙单独按三维距离计算，每 5 ms 取样。图中使用仿真碰撞凸包，无护指器，无下切动作。",
        21,
        MUTED,
    )
    im.save(out / "sections.png")


def playback(folder, out, still=False):
    out.mkdir(parents=True, exist_ok=True)
    left, right = [View(folder / name) for name in ("oblique39", "vertical53")]
    try:
        n = len(left.sub)
        assert n == len(right.sub) and left.info["face_only_follow"] and right.info["index_loaded_ms"] > 0

        def frame(i):
            im = Image.new("RGB", (1600, 960), BASE)
            draw = ImageDraw.Draw(im)
            label(draw, (28, 39), "食指单独后退", 33, bold=True)
            label(draw, (290, 42), "Wuji 2 右手   /   水平滑轨仿真   /   不下切 · 无护指器", 21, MUTED)
            label(draw, (932, 42), "● 中指接触", 20, GOLD)
            label(draw, (1084, 42), "● 食指碰刀", 20, RED)
            label(draw, (1570, 41), f"0.15×     {i * DT:.3f} s", 25, anchor="rm")
            draw.line((24, 74, 1576, 74), fill="#33495c")
            left.panel(im, 24, i)
            right.panel(im, 812, i)
            return im

        frame(round(left.info["index_closest_s"] / DT)).save(out / "closest.png")
        sections(left, out)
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
            "1600x960",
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
            str(out / "compare.mp4"),
        ]
        with subprocess.Popen(cmd, stdin=subprocess.PIPE) as proc:
            for i in range(n + 1):
                raw = frame(i).tobytes()
                proc.stdin.write(raw * (20 if i == 0 else 42 if i == n else 1))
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
