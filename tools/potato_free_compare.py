"""Summarize matched free-stock cases and show the motion of one material origin."""

import argparse
import csv
import json
from pathlib import Path
import subprocess
import numpy as np
from PIL import Image, ImageDraw
from .potato_cut import SUPPORT, STEP
from .potato_cut_video import PHASES, font

GROUPS = ("outer", "index")
COLORS = ("#ffb56b", "#53dfcc")
BG = "#101c2b"
TEXT = "#f2f5fa"
GRAY = "#afc2d6"


def metrics(path):
    a = dict(np.load(path / "trace.npz"))
    report = json.loads((path / "report.json").read_text())
    f = a["force"][:, :, :3]
    mask = np.ones((len(f), 3), bool)
    for name, ids in SUPPORT.items():
        mask[a["phase"] == name] = np.isin(np.arange(3), ids)
    mask[a["phase"] == "approach"] = False
    lost = ((f < 0.08) & mask[:, None, :]).any(axis=2)
    weak = lost.any(axis=1)
    pitch = np.abs(np.asarray(report["pitch_mm"]) - 5)
    return dict(
        shift_mm=report["peak_shift_mm"],
        yaw_deg=report["peak_yaw_deg"],
        tilt_deg=report["peak_tilt_deg"],
        max_pitch_error_mm=float(pitch.max()),
        weak_ms=float(lost.sum() * STEP * 1000 / f.shape[1]),
        no_support_ms=float(
            ((f.max(axis=2) < 0.001) & mask.any(1)[:, None]).sum() * STEP * 1000 / f.shape[1]
        ),
        first_weak_s=(float((np.flatnonzero(weak)[0] + 1) * STEP) if weak.any() else None),
        peak_finger_n=float(f.max()),
        peak_guide_n=float(a["force"][:, :, 3].max()),
        timestep_ms=STEP * 1000 / f.shape[1],
        volume_error=report["volume_relative_error"],
    )


def summarize(src):
    rows = []
    for case in sorted(src.iterdir()):
        if not case.is_dir() or case.name == "strict":
            continue
        for g in GROUPS:
            rows.append(dict(case=case.name, group=g, **metrics(case / g)))
    with (src / "summary.csv").open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def compose(src, out):
    import cv2

    a, b = [dict(np.load(src / "nominal" / g / "trace.npz")) for g in GROUPS]
    mt = [dict(np.load(src / "nominal" / g / "motion.npz")) for g in GROUPS]
    xys = np.array([np.linalg.norm(v["xy"], axis=1) for v in mt])
    yaws = np.array([abs(v["yaw"]) for v in mt])
    cut = np.flatnonzero((a["phase"] == "down") & (a["u"] == 1))
    assert np.array_equal(a["round"], b["round"]) and np.array_equal(a["knife"][:, 1], b["knife"][:, 1])
    srcs = [cv2.VideoCapture(str(out / g / "potato-5.mp4")) for g in GROUPS]
    assert all(cap.get(cv2.CAP_PROP_FPS) == 50 for cap in srcs)
    cv2.setNumThreads(1)
    n = len(a["phase"])
    cmd = [
        "ffmpeg",
        "-v",
        "error",
        "-n",
        "-f",
        "rawvideo",
        "-s",
        "1600x1000",
        "-pix_fmt",
        "rgb24",
        "-r",
        "50",
        "-i",
        "-",
        "-an",
        "-c:v",
        "libx264",
        "-threads",
        "4",
        "-crf",
        "15",
        "-pix_fmt",
        "yuv420p",
        "-movflags",
        "+faststart",
        str(out / "free-ab.mp4"),
    ]
    with subprocess.Popen(cmd, stdin=subprocess.PIPE) as proc:
        for k in range(3, n, 4):
            im = Image.new("RGB", (1600, 1000), BG)
            d = ImageDraw.Draw(im)

            def label(x, y, text, size=22, fill=TEXT, bold=False, anchor="lm"):
                d.text((x, y), text, font=font(size, bold), anchor=anchor, fill=fill)

            label(24, 40, "土豆自由移动时，哪种倒手更稳？", 33, TEXT, True)
            label(722, 40, "同一初始摆放    /    目标刀距 5 mm    /    每刀 1.40 s", 22, GRAY)
            label(1572, 40, f'第 {a["round"][k]+1} 刀    {(k+1)*STEP:.2f} s    1×', 24, TEXT, True, "rm")
            for i, (cap, tr, title) in enumerate(
                zip(srcs, [a, b], ["A   食指与无名指先退", "B   食指先退"])
            ):
                ok, frame = cap.read()
                if not ok:
                    raise ValueError("Incomplete movie")
                x = 24 + i * 788
                phase = tr["phase"][k]
                label(x, 101, title, 27, COLORS[i], True)
                label(x + 759, 101, PHASES[phase], 24, COLORS[i], False, "rm")
                close = Image.fromarray(cv2.cvtColor(frame[158:540, 992:1584], cv2.COLOR_BGR2RGB))
                im.paste(close.resize((764, 493), Image.Resampling.LANCZOS), (x, 134))
                label(
                    x,
                    661,
                    f"滑移  {xys[i,k]:.3f} mm      偏航  {yaws[i,k]:.2f}°      倾斜  {mt[i]['tilt'][k]:.2f}°",
                    24,
                    COLORS[i],
                    True,
                )
            for x, title, values, top in [
                (24, "水平滑移  /  mm", xys, 0.8),
                (812, "偏航角绝对值  /  °", yaws, 1.5),
            ]:
                label(x, 720, title, 22, TEXT, True)
                label(x + 757, 720, "竖线为切断时刻", 19, GRAY, False, "rm")

                def px(j):
                    return x + 58 + int(695 * j / (n - 1))

                def py(v):
                    return 913 - round(v / top * 155)

                for v in [0, top / 2, top]:
                    d.line((px(0), py(v), px(n), py(v)), fill="#35475e")
                    label(x + 48, py(v), f"{v:g}", 18, GRAY, False, "rm")
                for j in cut:
                    d.line((px(j), 758, px(j), 913), fill="#42536a")
                d.line((px(k), 758, px(k), 913), fill="#aabed3")
                for z, color in zip(values, COLORS):
                    pts = [(px(idx), py(z[idx])) for idx in range(0, k + 1, 2)]
                    d.line(pts, fill=color, width=4)
                    p, q = px(k), py(z[k])
                    d.ellipse((p - 5, q - 5, p + 5, q + 5), fill=color)
            label(
                24,
                961,
                "MuJoCo  /  自由刚体    ·    橙色指甲表示换位组，换指时隐藏护板    ·    诊断回放保留低支撑帧",
                21,
                GRAY,
            )
            label(1570, 961, "参考点固定在余料上", 21, GRAY, False, "rm")
            if k == n - 1:
                im.save(out / "summary.png")
            proc.stdin.write(im.tobytes())
        proc.stdin.close()
        if proc.wait():
            raise RuntimeError("ffmpeg error")
    for cap in srcs:
        cap.release()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("src", type=Path)
    parser.add_argument("out", type=Path)
    parser.add_argument("--stats-only", action="store_true")
    args = parser.parse_args()
    summarize(args.src)
    if not args.stats_only:
        compose(args.src, args.out)
