"""Render V2 from the saved shell meshes, FEM states and force records."""

import argparse
import itertools
import json
from pathlib import Path

import mujoco as mj
import numpy as np
from OpenGL import GL as gl
from PIL import ImageDraw

from ..assets import OUTPUTS
from ..food.film import BG, FPS, GOLD, MINT, MUTED, PANEL, WHITE, encode, header, label
from ..food.food_render import (
    HEIGHT,
    WIDTH,
    Stage,
    cleaver,
    geometry,
    pose,
    smooth,
    upload,
)


def canvas(title, foot):
    im = header(title, foot, "食材物理  V2     /     3D  仿真")
    g = ImageDraw.Draw(im)
    g.rectangle((1104, 80, 1599, 809), fill=PANEL)
    label(g, 1564, 854, "参数尚未实测标定", 23, MUTED, False, "rm")
    return im


def finish(frame, picture, phase, frac):
    frame.paste(picture, (0, 80))
    g = ImageDraw.Draw(frame)
    g.rounded_rectangle((23, 102, 205, 162), 9, fill=BG)
    label(g, 114, 131, phase, 25, MINT, True, "mm")
    g.rectangle((0, 895, round(1600 * frac), 900), MINT)
    return frame


def section(g, data, x, y, scale, color):
    for lateral, bottom, top in data:
        px = x + lateral * scale
        g.line((px, y - bottom * scale, px, y - top * scale), color, 2)


def pepper_frames(stage, knife, folder, row, preview):
    with np.load(folder / (row["name"] + ".npz")) as z:
        arrays = dict(z)

    def build(key):
        v = arrays["v" + key][:, [1, 0, 2]] * [1, -1, 1]
        f = arrays["f" + key]
        tag = arrays["tags" + key]
        col = arrays["rgb" + key] / 255.0
        layers = []
        for material in np.unique(tag):
            if key == "" and material == 2:
                continue
            layers.append(geometry(v, f[tag == material], col, [0, 2, 3][material]))
        return upload(np.vstack(layers))

    full = build("")
    pieces = [build("0"), build("1")]
    width, _, height = np.ptp(arrays["v"], axis=0)
    solid, hollow = (row["sections"][1][k] for k in ("solid", "hollow"))
    base = canvas(
        row["material"]["label"] + "    /    空腔试切",
        f"中心纵切    ·    目标壁厚 {row['wall_mm']:g} mm    ·    50 mm/s    ·    切后移开为展示动作",
    )
    g = ImageDraw.Draw(base)
    label(g, 1136, 130, "切面材料分布", 29, WHITE, True)
    label(g, 1564, 130, "同一切位", 21, MUTED, False, "rm")
    sc = min(175 / width, 175 / height)
    section(g, arrays["solid"], 1237, 346, sc, "#91a1ac")
    section(g, arrays["hollow"], 1467, 346, sc, MINT)
    for x, txt, cut, c in [(1237, "V1  实心", solid, MUTED), (1467, "V2  空腔", hollow, MINT)]:
        label(g, x, 380, txt, 23, c, True, "mm")
        label(g, x, 417, f"{cut['area_mm2']:.0f} mm²", 23, WHITE, False, "mm")
    g.line((1137, 453, 1564, 453), "#37515d", 2)
    label(g, 1136, 496, "下刀阻力", 26, WHITE, True)
    label(g, 1564, 496, "N", 23, MUTED, False, "rm")
    ymax = max(solid["peak_n"], hollow["peak_n"])
    lines = []
    for cut, c in [(solid, "#8499a7"), (hollow, "#2c635d")]:
        trace = np.asarray(cut["trace"])
        pts = np.column_stack(
            [1142 + 413 * trace[:, 0] / trace[-1, 0], 667 - 122 * trace[:, 1] / ymax]
        )
        lines.append(pts)
        g.line([tuple(p) for p in pts], c, 3)
    label(g, 1140, 532, f"{ymax:.2f}", 17, MUTED)
    g.line((1140, 670, 1557, 670), "#78939f", 1)
    label(g, 1142, 693, "0", 18, MUTED)
    label(g, 1557, 693, f"深度  {trace[-1, 0]:.1f} mm", 19, MUTED, False, "rm")
    label(g, 1136, 755, "切割功", 24, WHITE, True)
    label(
        g, 1563, 755, f"{solid['work_mj']:.2f}  →  {hollow['work_mj']:.2f} mJ", 26, GOLD, True, "rm"
    )
    top = arrays["hollow"][:, 2].max()
    start = max(width * 1.87, height * 1.99)
    end = max(width * 2.42, height * 1.94)
    n = 7 * FPS
    for i in [5, 69, 105, 146] if preview else range(n):
        t = i / FPS
        depth = min(1, max(0, (t - 0.87) / 2.46))
        opening = smooth((t - 3.33) / 1.85)
        lift = smooth((t - 3.33) / 1.1)
        inspect = smooth((t - 5.18) / 1.82)
        edge = (
            top
            - depth * trace[-1, 0]
            + 0.47 * start * (1 - smooth(t / 0.87))
            + lift * (height + start)
        )
        items = (
            [(full, pose())]
            if depth < 1
            else [
                (piece, pose(x=sign * width * 0.55 * opening, yaw=sign * np.radians(66) * opening))
                for sign, piece in zip([-1, 1], pieces)
            ]
        )
        if lift < 1:
            items.append((knife, pose(z=edge)))
        im = stage.render(
            items,
            24 - 30 * opening + 13 * inspect,
            32 - 19 * opening,
            start + (end - start) * opening,
            [0, 0, height * (0.54 - 0.09 * opening)],
        )
        frame = base.copy()
        g = ImageDraw.Draw(frame)
        j = round(depth * (len(trace) - 1))
        if j:
            g.line([tuple(pt) for pt in lines[1][: j + 1]], MINT, 4)
        x, y = lines[1][j]
        g.ellipse((x - 6, y - 6, x + 6, y + 6), fill=GOLD)
        if 0 < depth < 1:
            y = 346 - (top - depth * trace[-1, 0]) * sc
            g.line((1375, y, 1559, y), GOLD, 3)
        yield finish(
            frame,
            im,
            "对准切面" if t < 0.87 else "中心下刀" if depth < 1 else "查看内壁",
            (i + 1) / n,
        )
    gl.glDeleteBuffers(3, [full[0]] + [p[0] for p in pieces])


def cutaway(a):
    """Clip the display only. Interpolate every new vertex from the full 3D field."""
    from scipy.ndimage import map_coordinates
    from scipy.spatial import cKDTree

    from ..cutting.geometry import Mesh
    from .pepper import ShellCutter

    source = a["positions_mm"][0].astype(float)
    vertices = source[:, [1, 0, 2]] * [-1, 1, 1]
    m = Mesh(vertices, a["faces"], np.zeros(len(a["faces"]), np.int32))
    back = ShellCutter().cut(m, np.zeros((4, 3)))[0][1]
    outside = back.triangles[back.materials == 0]
    shade = a["rgb"][cKDTree(vertices).query(back.vertices)[1]] / 255.0
    # Subdivide the planar cap so even its interior follows the elastic field.
    flat = back.vertices[back.triangles[back.materials == 1]]
    pieces = []
    while len(flat):
        lengths = np.linalg.norm(np.roll(flat, -1, axis=1) - flat, axis=2)
        done = lengths.max(1) < 1.3
        pieces.append(flat[done])
        flat = flat[~done]
        j = lengths[~done].argmax(1)
        first, second, third = [flat[np.arange(len(j)), (j + k) % 3] for k in range(3)]
        mid = (first + second) / 2
        flat = np.concatenate([np.stack([first, mid, third], 1), np.stack([mid, second, third], 1)])
    coords, ids = np.unique(np.concatenate(pieces).reshape(-1, 3), axis=0, return_inverse=True)
    faces = ids.reshape(-1, 3)
    all_points = np.vstack([back.vertices, coords])
    indices = (
        (all_points[:, [1, 0, 2]] * [1, -1, 1] - source.min(0))
        / np.ptp(source, axis=0)
        * (a["shape"] - 1)
    )

    def frame(i):
        u = a["disp_mm"][i].reshape(*a["shape"], 3)
        shift = np.column_stack(
            [map_coordinates(u[..., j], indices.T, order=1, mode="nearest") for j in [1, 0, 2]]
        ) * [-1, 1, 1]
        pts = all_points + shift
        surface = geometry(pts[: len(back.vertices)], outside, shade, 0)
        down = np.clip(-shift[len(back.vertices) :, 2:] / 3, 0, 1)
        tint = np.array([0.96, 0.83, 0.57]) * (1 - down) + np.array([1, 0.32, 0.07]) * down
        cap = geometry(pts[len(back.vertices) :], faces, tint, 2)
        return upload(np.vstack([surface, cap]))

    return frame


def tool(radius, half=False):
    # Revolve the same rounded contact profile used in the FEM.
    theta = np.linspace(0, np.pi, 41) if half else np.arange(80) * 2 * np.pi / 80
    pieces = []
    profile = [(radius * s, s * s) for s in np.linspace(0.001, 1, 16)] + [
        (radius, 3.6),
        (radius * 0.93, 4.2),
        (radius * 0.58, 4.2),
        (radius * 0.58, 20),
    ]
    for i, ((r1, h1), (r2, h2)) in enumerate(itertools.pairwise(profile)):
        v = np.vstack(
            [
                np.column_stack([r * np.cos(theta), r * np.sin(theta), np.full(len(theta), h)])
                for r, h in [(r1, h1), (r2, h2)]
            ]
        )
        a = np.arange(len(theta) - int(half))
        b = (a + 1) % len(theta)
        f = np.vstack(
            [
                np.column_stack([a, b, b + len(theta)]),
                np.column_stack([a, b + len(theta), a + len(theta)]),
            ]
        )
        color = [0.15, 0.66, 0.61] if i < 17 else [0.65, 0.74, 0.79]
        pieces.append(geometry(v, f, color, 0))
    if half:
        edge = np.array([[r, 0, h] for r, h in profile])
        xyz = np.vstack([edge, edge * [-1, 1, 1]])
        f = []
        for j in range(len(edge) - 1):
            a, b, c, d = j, j + 1, j + len(edge), j + len(edge) + 1
            if edge[j, 2] != edge[j + 1, 2]:
                f.extend([[a, b, d], [a, d, c]])
        pieces.append(
            geometry(
                xyz, np.array(f), [0.26, 0.64, 0.67], 0, np.tile([0.0, -1.0, 0.0], (len(xyz), 1))
            )
        )
    return upload(np.vstack(pieces))


def tofu_frames(stage, folder, row, preview):
    with np.load(folder / "tofu.npz") as z:
        a = dict(z)
    v = a["positions_mm"]
    h = v[0, :, 2].max()
    trace = a["trace"]
    punch = tool(row["config"]["probe_radius_mm"])
    half = tool(row["config"]["probe_radius_mm"], True)
    section_body = cutaway(a)
    base = canvas(
        "豆腐块    /    局部压入与回弹",
        "三维有限元    ·    底面固定    ·    两次按压    ·    虚线标记初始高度",
    )
    g = ImageDraw.Draw(base)
    label(g, 1136, 130, "中心剖面", 28, WHITE, True)
    label(g, 1565, 130, "实际比例", 21, MUTED, False, "rm")
    label(g, 1136, 608, "中心凹陷", 24, MUTED)
    label(g, 1136, 672, "压头反力", 24, MUTED)
    g.line((1136, 719, 1564, 719), "#37515d", 2)
    label(g, 1136, 762, "峰值反力", 24, WHITE, True)
    label(g, 1565, 762, f"{row['peak_force_n']:.3f} N", 27, GOLD, True, "rm")
    field = a["nodes_mm"].reshape(*a["shape"], 3)
    mid = a["shape"][0] // 2
    scale = 10.5
    cx = 1352
    floor = 536
    for i in [0, 45, 87, 160, 190, 232] if preview else range(len(trace)):
        t, travel, force, depth = trace[i]
        if t < 4:
            body = upload(geometry(v[i].astype(float), a["faces"], a["rgb"] / 255.0, 0))
            im = stage.render([(body, pose()), (punch, pose(z=h - travel))], 17, 25, 73, [0, 0, 14])
        else:
            body = section_body(i)
            im = stage.render([(body, pose()), (half, pose(z=h - travel))], -17, 14, 58, [0, 3, 14])

        gl.glDeleteBuffers(1, [body[0]])
        frame = base.copy()
        g = ImageDraw.Draw(frame)
        if t >= 4:
            g.rectangle((18, 814, 1085, 888), BG)
            label(
                g,
                33,
                854,
                "中心剖视    ·    橙色越深，向下位移越大    ·    虚线标记初始高度",
                24,
                MUTED,
            )
        section_nodes = (field + a["disp_mm"][i].reshape(*a["shape"], 3))[mid]
        screen = section_nodes[:, :, [1, 2]] * [scale, -scale] + [cx, floor]
        for u in range(len(screen) - 1):
            for w in range(screen.shape[1] - 1):
                ids = ([u, u + 1, u + 1, u], [w, w, w + 1, w + 1])
                dz = np.mean((field[mid, :, :, 2] - section_nodes[:, :, 2])[ids])
                col = np.clip(dz / row["depth_mm"], 0, 1)
                tint = np.array([59, 140, 133]) * (1 - col) + np.array([255, 178, 82]) * col
                g.polygon(
                    [tuple(pt) for pt in screen[ids]],
                    fill=tuple(tint.astype(int)),
                    outline="#193c47",
                )
        for x in range(1140, 1565, 16):
            g.line((x, floor - h * scale, x + 8, floor - h * scale), "#ffdd96", 2)
        y = floor - (h - travel) * scale
        radius = row["config"]["probe_radius_mm"] * scale
        g.rectangle((cx - 0.58 * radius, 164, cx + 0.58 * radius, y - 30), "#a2b7bd")
        g.polygon(
            [(cx - radius, y - 43), (cx + radius, y - 43)]
            + [(cx + s * radius, y - scale * s * s) for s in np.linspace(1, -1, 41)],
            fill=MINT,
        )
        label(g, 1564, 608, f"{max(0.0, depth):.2f} mm", 30, MINT, True, "rm")
        label(g, 1564, 672, f"{force:.3f} N", 30, WHITE, True, "rm")
        if t < 0.6:
            phase = "准备按压"
        elif t < 1.8:
            phase = "轻压"
        elif t < 2.45 or 6.3 <= t < 7.25:
            phase = "保持深度"
        elif 4 <= t < 6.3:
            phase = "再次下压"
        else:
            phase = "卸载回弹"
        yield finish(frame, im, phase, (i + 1) / len(trace))
    gl.glDeleteBuffers(2, [punch[0], half[0]])


def render(folder, preview):
    data = json.loads((folder / "report.json").read_text())
    ctx = mj.GLContext(WIDTH * 2, HEIGHT * 2)
    ctx.make_current()
    try:
        stage = Stage()
        knife = cleaver()
        for p in data["peppers"]:
            yield from pepper_frames(stage, knife, folder, p, preview)
        yield from tofu_frames(stage, folder, data["tofu"], preview)
    finally:
        ctx.free()


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--root", type=Path, default=OUTPUTS / "food_physics_v2")
    p.add_argument("--preview", action="store_true")
    a = p.parse_args()
    out = a.root / "films"
    out.mkdir(exist_ok=True)
    if a.preview:
        for j, im in enumerate(render(a.root, True)):
            im.save(out / f"frame_{j:02}.jpg", quality=93)
    else:
        encode(out / "food_physics_v2.mp4", render(a.root, False))


if __name__ == "__main__":
    main()
