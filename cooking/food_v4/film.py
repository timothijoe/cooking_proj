"""Read-only rendering of saved V4 arm, guard, force and topology states."""

import argparse
import json
from pathlib import Path

import mujoco as mj
import numpy as np
from OpenGL import GL as gl
from PIL import Image, ImageDraw
from scipy.ndimage import map_coordinates
from scipy.spatial import cKDTree

from ..assets import OUTPUTS
from ..cutting.geometry import MCut, cutter_quad
from ..cutting.stock import split
from ..food.catalog import MESH_ROOT
from ..food.film import BG, FPS, GOLD, MINT, MUTED, PANEL, WHITE, encode, header, label
from ..food.food_render import (
    HEIGHT,
    WIDTH,
    Stage,
    basis,
    geometry,
    pose,
    smooth,
    upload,
)
from ..scene import TABLE
from .robot import Arms
from .trial import tofu

ROOT = OUTPUTS / "food_physics_v4" / "tapered" / "nominal"


class Studio:
    def __init__(self, cfg, events, frames, tool):
        self.stage = Stage()
        self.cfg = cfg
        self.r = Arms(cfg)
        self.frames = frames
        self.tool = tool
        self.events = events
        self.ends = [e["tick"] for e in events]
        self.ref = np.r_[cfg["origin_m"], TABLE]
        m = self.r.m
        self.geoms = []
        finishes = [
            [0.77, 0.83, 0.89],
            [0.94, 0.96, 0.97],
            [0.59, 0.61, 0.64],
            [0.58, 0.28, 0.11],
            [0.86, 0.84, 0.7],
            [0.30, 0.30, 0.32],
            [0.15, 0.1, 0.08],
        ]
        for g in range(m.ngeom):
            i = m.geom_dataid[g]
            if i < 0 or m.geom_rgba[g, 3] < 0.1 or m.geom_type[g] != mj.mjtGeom.mjGEOM_MESH:
                continue
            s = m.mesh_vertadr[i]
            v = m.mesh_vert[s : s + m.mesh_vertnum[i]].astype(float) * 1e3
            s = m.mesh_faceadr[i]
            f = m.mesh_face[s : s + m.mesh_facenum[i]]
            material = m.geom_matid[g]
            col = m.geom_rgba[g, :3]
            kind = 0
            if material >= 0:
                col = finishes[material - 1]
                kind = [4, 6, 4, 5, 6, 4, 5][material - 1]
            if g == self.r.guard:
                col = [0.09, 0.84, 0.72]
            self.geoms.append((g, upload(geometry(v, f, col, kind))))
        raw = (MESH_ROOT / "tofu_block/tofu_block_m.ply").read_bytes().partition(b"end_header\n")[2]
        stock, _ = tofu(cfg)
        rgb = (
            np.frombuffer(raw, "u1", count=len(stock.vertices) * 16).reshape(-1, 16)[:, 12:15]
            / 255.0
        )
        tree = cKDTree(stock.vertices)
        self.stocks = []
        self.slices = []

        def layer(mesh):
            return (
                mesh.vertices * 1000,
                mesh.triangles,
                mesh.materials != 0,
                rgb[tree.query(mesh.vertices)[1]],
            )

        self.stocks.append(layer(stock))
        cutter = MCut()
        for e in events:
            (stock, p), _err = split(
                cutter, stock, cutter_quad([0, 1, 0], e["offset_mm"] / 1000), 1
            )
            self.stocks.append(layer(stock))
            self.slices.append(self.food(layer(p), None))
        self.disp = None

    def food(self, layer, field):
        v, f, cut, col = layer
        if field is not None:
            grid = (v - v.min(0)) / np.ptp(v, axis=0) * (np.array(field.shape[:3]) - 1)
            v = v + np.column_stack(
                [map_coordinates(field[..., i], grid.T, order=1, mode="nearest") for i in range(3)]
            )
        data = geometry(v, f[~cut], col, 0)
        if cut.any():
            data = np.vstack([data, geometry(v, f[cut], [0.97, 0.845, 0.57], 2)])
        return upload(data)

    def scene(self, i, az, el, scale, center, mark=True):
        r = self.r
        r.d.qpos[:] = self.frames[i]
        mj.mj_forward(r.m, r.d)
        items = []
        for g, buf in self.geoms:
            model = pose(*((r.d.geom_xpos[g] - self.ref) * 1000))
            model[:3, :3] = r.d.geom_xmat[g].reshape(3, 3)
            items.append((buf, model))
        k = sum(t <= i for t in self.ends)
        obj = self.food(self.stocks[k], self.disp(i, k) if self.disp else None)
        items.append((obj, pose()))
        for j in range(k):
            shift = sum(8 * smooth(np.clip((i - t) / 76, 0, 1)) for t in self.ends[j:k])
            items.append((self.slices[j], pose(y=-shift)))
        pic = self.stage.render(items, az, el, scale, center)
        gl.glDeleteBuffers(1, [obj[0]])
        if mark and self.tool[i, 0] > 0:
            a, e = np.radians([az, el])
            mat, _ = basis(
                [np.sin(a) * np.cos(e), -np.cos(a) * np.cos(e), np.sin(e)],
                center,
                scale,
                scale * HEIGHT / WIDTH,
                2300,
            )
            x, y = (mat @ np.r_[(self.tool[i, 6:9] - self.ref) * 1e3, 1])[:2]
            x = WIDTH * (1 + x) / 2
            y = HEIGHT * (1 - y) / 2
            g = ImageDraw.Draw(pic)
            g.ellipse((x - 16, y - 16, x + 16, y + 16), outline=BG, width=8)
            g.ellipse((x - 15, y - 15, x + 15, y + 15), outline=GOLD, width=5)
        return pic


def load_studio(folder):
    from .fields import cache

    report = json.loads((folder / "report.json").read_text())
    with np.load(folder / "trial.npz") as data:
        q = data["qpos"]
        phase = data["phase"]
        tool = data["tool"]
        state = data["records"][:, :22]
        compression = data["strain"]
    cache(folder)
    arrays = [np.load(folder / f"field_{j}.npy", mmap_mode="r") for j in range(4)]
    s = Studio(report["config"], report["events"], q, tool[4::5])
    bounds = [0] + s.ends

    def displacements(i, k):
        return arrays[k][(i - bounds[k]) // 4]

    s.disp = displacements
    s.phase = phase
    s.state = state[4::5]
    s.loads = state[:, 1:4].reshape(len(q), 5, 3).mean(1)
    s.strain = compression.reshape(len(q), 5).max(1)
    s.report = report
    return s


WORDS = {
    "approach": "三指靠近豆腐",
    "press": "建立三指支撑",
    "align": "右刀靠近护具",
    "settle": "确认护具贴刀",
    "feed1": "退腕进给  1",
    "feed2": "退腕进给  2",
    "feed3": "退腕进给  3",
    "ready": "稳住切位",
    "down": "下刀",
    "up": "提刀",
    "hold": "完成三刀",
    "index": "食指后退",
    "ring": "无名指后退",
    "reseat": "重新压稳",
}


def frame(s, i):
    t = (i + 1) / 100
    k = sum(e <= i + 1 for e in s.ends)
    phase = s.phase[i]
    first = t < 2.5
    if first:
        main = s.scene(i, 27, 16, 1210, [-304, 155, 183], False)
        second = s.scene(i, 102, 17, 198, [0, -3, 56], False)
    else:
        main = s.scene(i, 90, 3, 157, [0, -4, 43])
        if phase in ("index", "ring", "reseat"):
            second = s.scene(i, 125, 38, 132, [0, 0, 31], False)
        else:
            second = s.scene(i, 58, 26, 201, [0, -10, 42], False)
    base = header(
        "中指护具贴刀    /    豆腐连续三刀",
        "青绿   中指护具       金圈   接触点投影       切片移开为展示动作",
        "V4    /    M6Lite 750    ×    WUJI",
    )
    # Keep both views synchronized. Main camera remains fixed from engagement.
    base.paste(main.crop((70, 0, 1030, 730)), (0, 80))
    base.paste(second.resize((636, 422), Image.Resampling.LANCZOS), (964, 80))
    g = ImageDraw.Draw(base)
    g.rectangle((964, 506, 1599, 809), fill=PANEL)
    g.rounded_rectangle((21, 100, 345, 158), 10, fill=BG)
    word = WORDS[phase]
    if phase == "down":
        word = f"第 {min(k + 1, 3)} 刀  ·  下刀" if i + 1 not in s.ends else "切片分离"
    if phase == "up":
        word = f"第 {k} 刀  ·  提刀"
    label(g, 42, 127, word, 26, MINT, True)
    label(g, 325, 129, f"{t:.2f} s", 21, WHITE, False, "rm")
    guard = s.tool[i, 0]
    label(g, 993, 546, "刀面与护具", 25, WHITE, True)
    label(
        g,
        1567,
        546,
        f"贴合    {guard:.3f} N" if guard > 0 else "尚未接触",
        26,
        GOLD if guard > 0 else MUTED,
        True,
        "rm",
    )
    g.line((992, 584, 1568, 584), "#38535e", 2)
    for j, (name, x) in enumerate(zip(["食指", "中指", "无名指"], [1080, 1280, 1480])):
        f = s.loads[i, j]
        label(g, x, 621, name, 23, MUTED, False, "mm")
        label(
            g,
            x,
            667,
            f"{f * 1000:.1f} mN",
            28,
            MINT if f >= s.cfg["support_n"] else WHITE,
            True,
            "mm",
        )
    g.line((992, 708, 1568, 708), "#38535e", 2)
    label(g, 993, 756, f"局部压缩   {max(0.0, s.strain[i]):.1%}", 24, WHITE)
    label(g, 1568, 756, f"已切   {k}  /  3  片", 25, GOLD, True, "rm")
    if k:
        widths = "   /   ".join(f"{e['thickness_mm']:.2f}" for e in s.events[:k])
        label(g, 1566, 853, "片厚    " + widths + " mm", 25, GOLD, True, "rm")
    else:
        label(g, 1566, 853, "仿真参数尚未实测标定", 22, MUTED, False, "rm")
    g.rectangle((0, 894, 1600 * (i + 1) / len(s.frames), 900), MINT)
    return base


def results(s, folder):
    r = s.report
    im = header(
        "三刀结果    /    切片与支撑",
        "片厚按切面间距计算    ·    局部压缩采用 12% 假设阈值",
        "V4    /    仿真记录",
    )
    last = s.scene(len(s.frames) - 1, 53, 23, 174, [0, -17, 25], False)
    im.paste(last.crop((60, 0, 985, 730)), (0, 80))
    g = ImageDraw.Draw(im)
    g.rectangle((929, 80, 1599, 809), fill=PANEL)
    label(g, 966, 143, "从首次贴刀到结束", 28, MINT, True)
    count = r["continuous"]["lost"]
    fine = folder.parent / "fine/report.json"
    rows = [
        ("护具失去接触", f"{count} / {r['continuous']['samples']} 步"),
        ("中指指腹最大水平偏移", f"{r['middle_drift_mm']:.3f} mm"),
        ("换指最少支撑", f"{min(z['min_support'] for z in r['transfer'].values())} 指"),
        ("豆腐整体滑移", f"{r['max_slip_mm']:.2f} mm"),
        ("最大局部压缩", f"{r['peak_compression']:.1%}"),
    ]
    if fine.exists():
        alt = json.loads(fine.read_text())
        if {k: v for k, v in alt["config"].items() if k != "grid"} == {
            k: v for k, v in s.cfg.items() if k != "grid"
        }:
            rows.append(("加密网格最大局部压缩", f"{alt['peak_compression']:.1%}"))
    for j, (key, val) in enumerate(rows):
        label(g, 966, 230 + 70 * j, key, 25, MUTED)
        label(g, 1565, 230 + 70 * j, val, 27, WHITE, True, "rm")
    g.line((966, 655, 1564, 655), "#38535e", 2)
    label(g, 966, 728, "片厚", 28, WHITE, True)
    label(
        g,
        1564,
        728,
        "   /   ".join(f"{e['thickness_mm']:.2f}" for e in s.events) + " mm",
        30,
        GOLD,
        True,
        "rm",
    )
    label(g, 1564, 853, "切片移开为展示动作", 23, MUTED, False, "rm")
    return im


def movie(s, folder):
    for i in range(0, len(s.frames), 4):
        yield frame(s, i)
    end = results(s, folder)
    for _ in range(4 * FPS):
        yield end


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=ROOT)
    parser.add_argument("--preview", action="store_true")
    args = parser.parse_args()
    ctx = mj.GLContext(2 * WIDTH, 2 * HEIGHT)
    ctx.make_current()
    try:
        s = load_studio(args.root)
        out = args.root / "films"
        out.mkdir(exist_ok=True)
        if args.preview:
            for j, i in enumerate([140, 427, 705, 952, s.ends[1] + 216, s.ends[-1] - 30]):
                frame(s, i).save(out / f"v4_{j}.jpg", quality=93)
            results(s, args.root).save(out / "v4_6.jpg", quality=94)
        else:
            encode(out / "tofu_guard_v4.mp4", movie(s, args.root))
    finally:
        ctx.free()


if __name__ == "__main__":
    main()
