"""Offline side-by-side rendering of wrist_sync_sim samples. No device I/O."""

import argparse
import subprocess
from pathlib import Path

import mujoco as mj
import numpy as np
from PIL import Image, ImageDraw

from cooking.sponge.transfer_video import camera
from cooking.sponge.visualize import label
from .wrist_sync_sim import setup, DT
from .wrist_sync_review import surface_slip

W, H = 1600, 1000
PW, PH = 758, 428
BG, CARD, DIM, WHITE = "#091522", "#122538", "#aabdce", "#f2f7fb"
RED, GREEN, BLUE, TAN = "#ff9572", "#4de1c2", "#84beff", "#ffce77"
DIGITS = ["食指", "中指", "无名指"]


def dot(b, x, y, r, c, outline=None):
    b.ellipse((x - r, y - r, x + r, y + r), fill=c, outline=outline, width=2)


def project(view, point):
    cam = mj.mjv_averageCamera(*view.scene.camera)
    rel = point * 0.001 - cam.pos
    scale = PH * cam.frustum_near / ((cam.frustum_top - cam.frustum_bottom) * (rel @ cam.forward))
    return np.rint(
        [PW / 2 + scale * rel @ np.cross(cam.forward, cam.up), PH / 2 - scale * rel @ cam.up]
    ).astype(int)


def graph(b, x, y, w, h, data, i, span, col, limit, full):
    # A common time axis and vertical scale on both sides.
    def px(k):
        return round(x + w * k / full)

    def py(v):
        return round(y + h * (1 - v / limit))

    def line(a, shade, width):
        xy = [(px(k), py(v)) for k, v in enumerate(a[: i + 1])]
        if len(xy) > 1:
            b.line(xy, fill=shade, width=width, joint="curve")
        dot(b, *xy[-1], 5, shade)

    for k in np.flatnonzero(np.diff(np.r_[False, data["stall"]].astype(int)) == 1):
        length = int(data["stall_ms"]) // 10
        b.rectangle([px(k), y, px(k + length), y + h], fill="#493a32")
    for v in [0, limit / 2, limit]:
        b.line([x, py(v), x + w, py(v)], fill="#34485a", width=1)
        label(b, (x - 13, py(v)), f"{v:g}", 17, DIM, anchor="rm")
    for k in range(0, full, 200):
        label(b, (px(k), y + h + 19), f"{k/100:g}s", 16, DIM, anchor="mm")
    change = np.flatnonzero(data["half"])
    if change.size:
        u = px(change[0])
        for v in range(y, y + h, 10):
            b.line((u, v, u, v + 4), fill=DIM, width=1)
    line(span, col, 3)
    b.line((px(i), y, px(i), y + h), fill=WHITE, width=1)


def panel(img, b, model, d, view, data, index, side, full, limit):
    x, y = 30 + 782 * side, 155
    col = (RED, GREEN)[side]
    n = len(data["half"])
    i = min(index, n - 1)
    sup = data["support"][i]
    span = np.max(data["err"] * data["support"], axis=1)
    stage = ["抬指", "横移 / 等待", "落指", "稳定"][data["phase"][i]]
    if index >= n:
        stage = "回放结束 · 末帧"
    if data["stall"][i]:
        stage = "腕部指令卡顿"
    b.rounded_rectangle([x, 91, x + PW - 1, 944], 14, CARD)
    label(b, (x + 20, 122), ("A    按时间执行", "B    前馈 + 双向反馈")[side], 27, col, True)
    label(b, (x + PW - 20, 122), stage, 23, TAN if data["stall"][i] else WHITE, True, "rm")
    d.qpos[:] = data["qpos"][i]
    mj.mj_forward(model, d)
    view.update_scene(d, camera=camera(-21, -13, 0.151, [-0.066, -0.007, 0.113]))
    img.paste(Image.fromarray(view.render()), (x, y))
    # Inset in real millimetres removes perspective foreshortening.
    u = x + PW - 16
    b.rounded_rectangle((u - 166, y + 15, u, y + 93), 10, BG)
    label(b, (u - 83, y + 37), "相对海绵水平偏移", 17, DIM, anchor="mm")
    label(b, (u - 83, y + 70), f"{data['slip'][i].max():.3f} mm", 23, WHITE, True, "mm")
    cx, cy = x + 108, y + 131
    b.rounded_rectangle((cx - 93, cy - 116, cx + 93, cy + 92), 12, BG)
    label(b, (cx, cy - 94), "支撑点俯视放大", 18, WHITE, True, "mm")
    for r in [30, 60]:
        dot(b, cx, cy, r, None, "#365269")
    b.line((cx - 76, cy, cx + 76, cy), fill="#365269")
    b.line((cx, cy - 68, cx, cy + 68), fill="#365269")
    dot(b, cx, cy, 7, None, WHITE)
    label(b, (cx, cy + 76), "每圈 1 mm", 16, DIM, anchor="mm")
    for j in np.flatnonzero(sup):
        pick = data["half"][: i + 1] == data["half"][i]
        delta = (data["tip"][: i + 1, j] - data["anchor"][i, j])[pick, :2]
        line = np.rint([cx, cy] + [30, -30] * delta).astype(int)
        if len(line) > 1:
            b.line(list(map(tuple, line)), fill=col, width=3)
        dot(b, *line[-1], 4, col)
    for j in range(3):
        u, v = project(view, data["tip"][i, j]) + [x, y]
        a, c = project(view, data["anchor"][i, j]) + [x, y]
        color = col if sup[j] else BLUE
        if sup[j]:
            dot(b, a, c, 11, None, WHITE)
        dot(b, u, v, 6, color, BG)
        cy = y + PH - 30
        tx = x + [556, 405, 254][j]
        b.line((u, v + 12, tx, cy - 20), fill=WHITE, width=2)
        b.rounded_rectangle((tx - 60, cy - 19, tx + 60, cy + 19), 6, BG)
        label(b, (tx, cy), DIGITS[j] + (" 支撑" if sup[j] else " 换位"), 18, color, True, "mm")
    label(b, (x + 22, 615), "腕部实退", 20, DIM)
    label(b, (x + 22, 653), f"{data['measured'][i]:.2f} mm", 28, WHITE, True)
    label(b, (x + 242, 615), "最小支撑力", 20, DIM)
    label(b, (x + 242, 653), f"{data['load'][i,sup].min():.3f} N", 28, WHITE, True)
    label(b, (x + 493, 615), "当前支撑指偏移", 20, DIM)
    label(b, (x + 493, 653), f"{span[i]:.3f} mm", 30, col, True)
    b.line((x + 20, 689, x + PW - 20, 689), fill="#33495d")
    label(b, (x + 22, 720), "支撑指三维偏移   /   mm", 21, WHITE, True)
    label(b, (x + PW - 24, 720), f"峰值   {span[:i+1].max():.3f} mm", 22, col, True, "rm")
    graph(b, x + 62, 766, PW - 90, 128, data, i, span, col, limit, full)


def live_frame(m, d, view, a, i):
    img = Image.new("RGB", (W, H), BG)
    b = ImageDraw.Draw(img)
    label(b, (30, 48), "腕指协同    /    实时回放", 34, WHITE, True)
    label(b, (1570, 48), f"MuJoCo     ·     1 倍速     /     {(i+1)*DT:.2f} s", 23, DIM, True, "rm")
    d.qpos[:] = a["qpos"][i]
    mj.mj_forward(m, d)
    for x, title, cam in [
        (30, "腕部与手掌", camera(34, -21, 0.392, [0.008, -0.025, 0.145])),
        (812, "指腹与海绵", camera(-15, -10, 0.128, [-0.069, -0.008, 0.107])),
    ]:
        view.update_scene(d, camera=cam)
        img.paste(Image.fromarray(view.render()), (x, 100))
        b.rounded_rectangle((x + 16, 116, x + 176, 159), 9, BG)
        label(b, (x + 96, 137), title, 21, WHITE, True, "mm")
    active = (
        "食指换位    /    中指和无名指支撑" if a["half"][i] == 0 else "中指和无名指换位    /    食指支撑"
    )
    if a["stall"][i]:
        phase = "腕部指令卡顿"
    elif a["phase"][i] == 1 and a["speed"][i] < 0.1:
        phase = "暂停推进"
    else:
        phase = ["抬指", "横移与到位复核", "落指", "稳定"][a["phase"][i]]
    label(b, (32, 575), active, 29, GREEN, True)
    label(b, (1568, 575), phase, 27, TAN, True, "rm")
    for c, (name, series, limit, color) in enumerate(
        [
            ("腕部实退", a["measured"], 5.0, BLUE),
            ("支撑指三维偏移", (a["err"] * a["support"]).max(axis=1), 0.08, GREEN),
        ]
    ):
        x = 30 + c * 782
        b.rounded_rectangle((x, 620, x + PW, 937), 13, CARD)
        label(b, (x + 23, 662), name, 24, WHITE, True)
        label(b, (x + PW - 24, 662), f"{series[i]:.3f} mm", 28, color, True, "rm")
        graph(b, x + 80, 717, PW - 110, 166, a, i, series, color, limit, len(series))
    label(
        b,
        (32, 970),
        "橙色阴影为指令卡顿    ·    虚线为换组    ·    手腕目标退距 5 mm    ·    反馈周期 10 ms",
        19,
        DIM,
    )
    return img


def render(folder, out, preview=False, live=False):
    data = [dict(np.load(folder / f"{m}.npz")) for m in ("clock", "coupled")]
    assert all(a["dt"] == DT for a in data)
    full = max(len(a["arm"]) for a in data)
    limit = np.ceil(2 * max(np.max(a["err"] * a["support"]) for a in data)) / 2
    m, d, *_ = setup()
    for a in data:
        a["slip"] = surface_slip(m, a)
    m.flex_rgba[0] = [0.99, 0.67, 0.20, 1.0]
    m.vis.quality.shadowsize = 1024
    m.vis.quality.offsamples = 2
    m.vis.headlight.diffuse[:] = [0.32, 0.32, 0.32]
    m.vis.headlight.ambient[:] = [0.47, 0.48, 0.5]
    out.mkdir(exist_ok=True, parents=True)
    with mj.Renderer(m, PH, PW) as view:

        def frame(index):
            if live:
                return live_frame(m, d, view, data[1], index)
            img = Image.new("RGB", (W, H), BG)
            b = ImageDraw.Draw(img)
            label(b, (30, 44), "腕指协同    /    海绵倒手", 35, WHITE, True)
            label(
                b,
                (555, 44),
                f"指令延迟  {int(data[1]['delay'])} ms      每半步卡顿  {int(data[1]['stall_ms'])} ms",
                22,
                DIM,
            )
            label(b, (1567, 44), f"{min(index+1,full)*DT:.2f} s     /     0.5 倍速", 22, WHITE, True, "rm")
            for side, a in enumerate(data):
                panel(img, b, m, d, view, a, index, side, full, limit)
            label(
                b,
                (32, 971),
                "白圈为支撑起点    ·    彩点为指腹跟踪点    ·    蓝色为换位指    ·    阴影为卡顿    ·    虚线为换组",
                19,
                DIM,
            )
            label(b, (1568, 971), "MuJoCo    /    M6Lite 750 + Wuji 2", 19, DIM, anchor="rm")
            return img

        peak = int((data[0]["err"] * data[0]["support"]).max(axis=1).argmax())
        if live:
            full = len(data[1]["arm"])
            frame(peak).save(out / "live.png")
        else:
            frame(peak).save(out / "peak.png")
            frame(full - 1).save(out / "summary.png")
        if preview:
            return
        cmd = [
            "ffmpeg",
            "-v",
            "error",
            "-y",
            "-f",
            "rawvideo",
            "-pix_fmt",
            "rgb24",
            "-s",
            f"{W}x{H}",
            "-r",
            "25",
            "-i",
            "-",
            "-an",
            "-c:v",
            "libx264",
            "-threads",
            "4",
            "-crf",
            "16",
            "-pix_fmt",
            "yuv420p",
            "-movflags",
            "+faststart",
            str(out / ("wrist_live.mp4" if live else "wrist_sync.mp4")),
        ]
        with subprocess.Popen(cmd, stdin=subprocess.PIPE) as pipe:
            for k in range(0, full, 4 if live else 2):
                pipe.stdin.write(frame(k).tobytes())
            for _ in range(0 if live else 45):
                pipe.stdin.write(Image.open(out / "summary.png").tobytes())
            pipe.stdin.close()
            if pipe.wait():
                raise RuntimeError("encoding failed")


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("folder", type=Path)
    p.add_argument("out", type=Path)
    p.add_argument("--preview", action="store_true")
    p.add_argument("--live", action="store_true")
    render(**vars(p.parse_args()))
