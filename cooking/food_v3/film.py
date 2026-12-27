"""Render V3 from saved servo trajectories and FEM state, including failed controls."""

import argparse
import json
from pathlib import Path

import mujoco as mj
import numpy as np
from OpenGL import GL as gl
from PIL import Image, ImageDraw
from scipy.ndimage import map_coordinates

from ..assets import OUTPUTS
from ..food.catalog import MESH_ROOT, load_catalog, load_mesh
from ..food.film import BG, FPS, GOLD, MINT, MUTED, PANEL, WHITE, encode, header, label
from ..food.food_render import HEIGHT, WIDTH, Stage, geometry, pose, smooth, upload
from ..scene import TABLE
from .contact import Contact
from .hand import Hand

NAMES = ["食指", "中指", "无名指"]
RED = "#ff9782"
COLORS = [MINT, GOLD, "#a5caff"]
PHASE = {
    "approach": "左手靠近",
    "press": "三指轻压",
    "retreat1": "指尖留在原位  ·  退腕 1 / 3",
    "retreat2": "指尖留在原位  ·  退腕 2 / 3",
    "retreat3": "指尖留在原位  ·  退腕 3 / 3",
    "hold": "三指重新压稳",
    "release": "松手，豆腐回弹",
}
for j, name in enumerate(NAMES):
    PHASE["lift" + str(j)] = name + "换位  ·  另外两指支撑"
    PHASE["seat" + str(j)] = name + "重新落下"


class View:
    def __init__(self, folder):
        self.fine = None
        fine = folder / "fine/gentle/report.json"
        if fine.exists():
            self.fine = json.loads(fine.read_text())
        self.motion = {}
        self.report = {}
        for name in ["gentle", "hard", "push"]:
            self.report[name] = json.loads((folder / name / "report.json").read_text())
            with np.load(folder / name / "motion.npz") as a:
                self.motion[name] = dict(a)
        self.cfg = self.report["gentle"]["config"]
        self.stage = Stage()
        self.robot = Hand()
        m = self.robot.m
        self.geoms = []
        for g in range(m.ngeom):
            i = m.geom_dataid[g]
            if i < 0 or m.geom_rgba[g, 3] < 0.1 or m.geom_type[g] != mj.mjtGeom.mjGEOM_MESH:
                continue
            s = m.mesh_vertadr[i]
            v = m.mesh_vert[s : s + m.mesh_vertnum[i]].astype(float) * 1e3
            s = m.mesh_faceadr[i]
            f = m.mesh_face[s : s + m.mesh_facenum[i]]
            buf = upload(geometry(v, f, m.geom_rgba[g, :3], 0))
            self.geoms.append((g, buf))
        self.origin = np.r_[self.cfg["origin_m"], TABLE]
        self.tofu = load_mesh("tofu_block")
        self.v = self.tofu.vertices[:, [1, 0, 2]] * [-1.0, 1.0, 1.0]
        size = np.ptp(self.v, axis=0)
        self.b = Contact(size, load_catalog()["tofu_block"], self.cfg)
        self.grid = (self.v - self.v.min(0)) / size * self.b.grid
        raw = (MESH_ROOT / "tofu_block/tofu_block_m.ply").read_bytes().partition(b"end_header\n")[2]
        self.rgb = (
            np.frombuffer(raw, "u1", count=len(self.v) * 16).reshape(-1, 16)[:, 12:15] / 255.0
        )
        self.size = size * 1e3

    def scene(self, mode, i, az, el, scale, center):
        r = self.robot
        a = self.motion[mode]
        r.d.qpos[:] = a["qpos"][i]
        mj.mj_forward(r.m, r.d)
        items = []
        for g, buf in self.geoms:
            model = pose(*((r.d.geom_xpos[g] - self.origin) * 1000))
            model[:3, :3] = r.d.geom_xmat[g].reshape(3, 3)
            items.append((buf, model))
        b = self.b
        field = (b.G @ a["equivalent"][i]).reshape(*(b.grid + 1), 3)
        u = np.column_stack(
            [map_coordinates(field[..., j], self.grid.T, order=1, mode="nearest") for j in range(3)]
        )
        obj = upload(geometry(1e3 * (self.v + u), self.tofu.triangles, self.rgb, 0))
        dx, dy, yaw = a["block"][i]
        items.append((obj, pose(1e3 * dx, 1e3 * dy, yaw=yaw)))
        pic = self.stage.render(items, az, el, scale, center)
        gl.glDeleteBuffers(1, [obj[0]])
        return pic, field[:, :, -1, 2]

    def frame(self, i):
        t = (i + 1) / 100
        a = self.motion["gentle"]
        phase = a["phase"][i]
        s = smooth(np.clip((t - 0.2) / 1.65, 0, 1))
        close = smooth(np.clip((t - 4.5) / 0.95, 0, 1))
        az = -31 + 15 * s + 35 * smooth(np.clip((t - 4) / 6, 0, 1))
        pic, top = self.scene(
            "gentle",
            i,
            az,
            15 + 7 * s + 11 * close,
            237 - 127 * s - 18 * close,
            [0, 22 * (1 - s), 62 - 32 * s - 7 * close],
        )
        frame = header(
            "左手三指倒手    /    豆腐块",
            "M6Lite 750    ·    WUJI 2.2 左手    ·    无刀、无护具    ·    0.75 倍速",
            "食材物理   V3     /     接触仿真",
        )
        frame.paste(pic, (0, 80))
        g = ImageDraw.Draw(frame)
        g.rectangle((1104, 80, 1599, 809), fill=PANEL)
        g.rounded_rectangle((23, 102, 432, 163), 10, fill=BG)
        label(g, 45, 131, PHASE[phase], 26, MINT, True)
        label(g, 1138, 124, "指尖载荷", 28, WHITE, True)
        label(g, 1563, 125, f"{a['support'][i]} 指支撑", 24, MINT, True, "rm")
        for j, name in enumerate(NAMES):
            y = 186 + j * 54
            f = a["load"][i, j]
            label(g, 1138, y, name, 23, COLORS[j])
            g.rounded_rectangle((1230, y - 7, 1445, y + 7), 7, "#304855")
            if f > 0.0001:
                g.rounded_rectangle(
                    (1230, y - 7, 1230 + min(215, 215 * f / 0.035), y + 7), 6, COLORS[j]
                )
            label(g, 1563, y, f"{f * 1000:.1f} mN", 22, WHITE, False, "rm")
        g.line((1138, 338, 1563, 338), "#39525e", 2)
        label(g, 1138, 381, "顶面凹陷", 26, WHITE, True)
        label(g, 1563, 382, f"{a['depth_mm'][i]:.2f} mm", 24, GOLD, True, "rm")
        heat = np.clip(-top.T[::-1] * 1e3 / 0.6, 0, 1)[:, :, None]
        color = np.array([39, 73, 86]) * (1 - heat) + np.array([255, 187, 87]) * heat
        frame.paste(
            Image.fromarray(color.astype("uint8")).resize((310, 226), Image.Resampling.BICUBIC),
            (1197, 418),
        )
        for j in range(3):
            x, y = (a["tips"][i, j, :2] - self.origin[:2]) * 1000
            x = 1352 + 310 * x / self.size[0]
            y = 531 - 226 * y / self.size[1]
            g.ellipse((x - 14, y - 14, x + 14, y + 14), outline=COLORS[j], width=3)
            if a["load"][i, j] >= self.cfg["support_n"]:
                g.ellipse((x - 6, y - 6, x + 6, y + 6), fill=COLORS[j])
        label(g, 1352, 673, "俯视    ·    亮色表示下移较多", 20, MUTED, False, "mm")
        label(g, 1138, 716, "局部压缩", 22, MUTED)
        label(
            g,
            1564,
            716,
            f"{max(0.0, a['strain'][i]) * 100:.1f}%   /   12% 阈值",
            22,
            WHITE,
            False,
            "rm",
        )
        label(g, 1138, 768, "豆腐滑移", 22, MUTED)
        label(g, 1564, 768, f"{a['slip_mm'][i]:.2f} mm", 24, WHITE, True, "rm")
        if a["push"][i] > 0:
            g.rounded_rectangle((23, 730, 371, 789), 10, fill=BG)
            label(g, 45, 758, f"施加水平扰动   {a['push'][i]:.3f} N", 25, GOLD, True)
        label(g, 1563, 854, f"仿真时间    {t:.2f} s", 24, MUTED, False, "rm")
        g.rectangle((0, 894, 1600 * t / 11.95, 900), MINT)
        return frame


def profile(view, i):
    a = view.motion["gentle"]
    base = 260
    pic, _ = view.scene("gentle", i, 78, 8, 209, [0, 41, 55])
    frame = header(
        "固定侧视    /    三指压稳后退腕",
        "三段退腕    ·    0.5 倍速    ·    虚线表示腕部起始位置",
        "V3     /     动作复看",
    )
    frame.paste(pic, (0, 80))
    g = ImageDraw.Draw(frame)
    g.rectangle((1104, 80, 1599, 809), PANEL)
    from ..food.food_render import basis

    az, el = np.radians([78, 8])
    mat, _ = basis(
        [np.sin(az) * np.cos(el), -np.cos(az) * np.cos(el), np.sin(el)],
        [0, 41, 55],
        209,
        209 * HEIGHT / WIDTH,
        2300,
    )

    def screen(p):
        x, y = (mat @ np.r_[(p - view.origin) * 1000, 1])[:2]
        return WIDTH * (x + 1) / 2, 80 + HEIGHT * (1 - y) / 2

    x0, _ = screen(a["wrist"][base])
    x, y = screen(a["wrist"][i])
    for yy in range(96, 504, 16):
        g.line((x0, yy, x0, yy + 9), WHITE, 2)
    g.ellipse((x - 10, y - 10, x + 10, y + 10), fill=GOLD, outline=BG, width=2)
    label(g, 1140, 142, "手腕后移", 27, MUTED)
    label(g, 1140, 205, f"{(a['wrist'][i, 1] - a['wrist'][base, 1]) * 1000:.2f} mm", 46, GOLD, True)
    label(g, 1140, 321, "各指水平偏移", 27, WHITE, True)
    drift = np.linalg.norm(a["tips"][i, :, :2] - a["tips"][base, :, :2], axis=1) * 1000
    for j, (n, delta) in enumerate(zip(NAMES, drift)):
        label(g, 1140, 400 + j * 72, n, 25, COLORS[j])
        label(g, 1563, 400 + j * 72, f"{delta:.3f} mm", 27, WHITE, False, "rm")
    g.line((1140, 615, 1563, 615), "#37505d", 2)
    label(g, 1140, 681, "三指均保持支撑" if a["support"][i] == 3 else "支撑不足", 28, MINT, True)
    label(g, 1140, 749, f"豆腐整体滑移    {a['slip_mm'][i]:.2f} mm", 24, WHITE)
    label(g, 1563, 854, "黄点为手腕参考点", 24, GOLD, False, "rm")
    return frame


def summary(view):
    frame = header(
        "三组对照    /    按压力和侧推力",
        (
            f"轻压组加密网格复核    ·    最大局部压缩 {view.fine['peak_vertical_compression']:.1%}    ·    假设阈值 12%"
            if view.fine
            else "同一块豆腐    ·    画面取无名指换位时刻    ·    数据为每组全程统计"
        ),
        "V3     /     仿真结果",
    )
    g = ImageDraw.Draw(frame)
    for k, (key, name) in enumerate(
        [
            ("gentle", "轻压"),
            ("hard", "增大按压力"),
            ("push", "增大侧推力"),
        ]
    ):
        r = view.report[key]
        cfg = r["config"]
        x = 20 + 526 * k
        result = (
            "通过本次检查"
            if r["passed"]
            else "局部压缩超限"
            if not r["checks"]["compression"]
            else "换指时失去支撑"
            if not r["checks"]["transfer_two"]
            else "未通过检查"
        )
        color = MINT if r["passed"] else RED
        g.rectangle((x, 90, x + 507, 805), PANEL)
        label(g, x + 23, 134, name, 30, WHITE, True)
        label(
            g,
            x + 23,
            189,
            f"每指目标 {cfg['target_n'] * 1000:.0f} mN    ·    侧推 {cfg['push_n'] * 1000:.0f} mN",
            23,
            MUTED,
        )
        im, _ = view.scene(key, 710, -22, 22, 74, [0, 0, 23])
        frame.paste(im.resize((508, 337), Image.Resampling.LANCZOS), (x, 228))
        for j, (text, val, fail) in enumerate(
            [
                (
                    "最大局部压缩",
                    f"{r['peak_vertical_compression']:.1%}",
                    not r["checks"]["compression"],
                ),
                ("豆腐最大滑移", f"{r['peak_slip_mm']:.2f} mm", not r["checks"]["drift"]),
                ("换指最少支撑", f"{r['transfer_min_count']} 指", not r["checks"]["transfer_two"]),
            ]
        ):
            label(g, x + 24, 601 + j * 51, text, 24, MUTED)
            label(g, x + 483, 601 + j * 51, val, 25, RED if fail else WHITE, True, "rm")
        label(g, x + 254, 766, result, 28, color, True, "mm")
    label(g, 1563, 854, "材料与接触参数未经实测标定", 24, GOLD, False, "rm")
    return frame


def movie(view):
    n = len(view.motion["gentle"]["qpos"])
    for i in range(0, n, 3):
        yield view.frame(i)
    for i in range(260, 500, 2):
        yield profile(view, i)
    last = summary(view)
    for _ in range(FPS * 6):
        yield last


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=OUTPUTS / "food_physics_v3" / "selected")
    parser.add_argument("--preview", action="store_true")
    args = parser.parse_args()
    ctx = mj.GLContext(WIDTH * 2, HEIGHT * 2)
    ctx.make_current()
    try:
        view = View(args.root)
        out = args.root / "films"
        out.mkdir(exist_ok=True)
        if args.preview:
            profile(view, 490).save(out / "side.jpg", quality=94)
            summary(view).save(out / "compare.jpg", quality=94)
            for i in [0, 215, 380, 548, 709, 884, 1010, 1180]:
                view.frame(i).save(out / f"frame_{i:04}.jpg", quality=94)
        else:
            encode(out / "tofu_regrasp_v3.mp4", movie(view))
    finally:
        ctx.free()


if __name__ == "__main__":
    main()
