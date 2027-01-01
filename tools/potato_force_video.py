"""Synchronized close-ups and measured pad forces at three starting positions."""

import argparse
import json
from pathlib import Path
import subprocess
import numpy as np
from PIL import Image, ImageDraw
from .potato_cut import STEP
from .potato_cut_video import font, PHASES

CASES = (("left", "-2,0,0", "左移 2 mm"), ("center", "0,0,0", "居中"), ("right", "2,0,0", "右移 2 mm"))
COLORS = ("#ffc572", "#53dfcc", "#93bfff")
FG = "#edf3fc"
GRAY = "#aec2d5"


def render(src, out):
    import cv2

    cv2.setNumThreads(1)
    pairs = []
    for folder, case, _ in CASES:
        p = src / case
        report = json.loads((p / "report.json").read_text())
        if report["audit"] or not report["passed_support_checks"]:
            raise ValueError("Strict traces required")
        a = dict(np.load(p / "trace.npz"))
        a.update(dict(np.load(p / "motion.npz")))
        cap = cv2.VideoCapture(str(out / folder / "potato-5.mp4"))
        if cap.get(cv2.CAP_PROP_FPS) != 50:
            raise ValueError("Expected 50 fps")
        pairs.append((a, cap))
    ref = pairs[1][0]
    for a, cap in pairs:
        if not np.array_equal(a["phase"], ref["phase"]):
            raise ValueError("Different time bases")
    cmd = [
        "ffmpeg",
        "-v",
        "error",
        "-n",
        "-f",
        "rawvideo",
        "-s",
        "1664x960",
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
        "-movflags",
        "+faststart",
        "-preset",
        "fast",
        "-pix_fmt",
        "yuv420p",
        str(out / "force-b.mp4"),
    ]
    with subprocess.Popen(cmd, stdin=subprocess.PIPE) as proc:
        for k in range(3, len(ref["phase"]), 4):
            im = Image.new("RGB", (1664, 960), "#101c2b")
            d = ImageDraw.Draw(im)

            def label(x, y, s, size=22, color=FG, bold=False, anchor="lm"):
                d.text((x, y), s, font=font(size, bold), fill=color, anchor=anchor)

            label(22, 42, "B 方案    /    三指动态调力", 34, FG, True)
            label(594, 42, "同一控制器    ·    土豆横向移动    ·    目标刀距 5 mm", 24, GRAY)
            label(
                1640,
                42,
                f"第 {ref['round'][k]+1} 刀   {PHASES[ref['phase'][k]]}    {(k+1)*STEP:.2f} s",
                24,
                "#5ce1cf",
                True,
                "rm",
            )
            for j, (a, cap) in enumerate(pairs):
                ok, frame = cap.read()
                if not ok:
                    raise ValueError("Unexpected end of clip")
                x = 18 + 546 * j
                label(x, 110, CASES[j][2], 26, FG, True)
                label(x + 524, 110, f"滑移 {np.linalg.norm(a['xy'][k]):.2f} mm", 21, GRAY, False, "rm")
                crop = Image.fromarray(cv2.cvtColor(frame[158:540, 992:1584], cv2.COLOR_BGR2RGB))
                im.paste(crop.resize((534, 345), Image.Resampling.LANCZOS), (x, 145))
                label(x + 5, 531, "模拟接触力  /  N", 21, GRAY)
                label(x + 519, 531, "调力偏置  /  mm", 21, GRAY, False, "rm")
                loads = a["force"][k, :, :3].mean(0)
                for digit, name in enumerate(("食指", "中指", "无名指")):
                    y = 585 + digit * 58
                    val = loads[digit]
                    color = COLORS[digit]
                    label(x + 6, y, name, 22, color, True)
                    d.rounded_rectangle((x + 89, y - 6, x + 197, y + 6), 5, fill="#2a4058")
                    if val > 0.001:
                        d.rectangle((x + 89, y - 6, x + 89 + min(108, 100 * val), y + 6), fill=color)
                    label(x + 269, y, f"{val:.2f}", 21, FG, False, "rm")
                    adj = a["regulator"][k, 3 + digit]
                    d.rectangle((x + 304, y - 6, x + 447, y + 6), fill="#2a4058")
                    d.line((x + 360, y - 12, x + 360, y + 12), fill=GRAY, width=2)
                    l, r = sorted([x + 360, x + 360 + round(30 * adj)])
                    d.rectangle((l, y - 6, r, y + 6), fill=color)
                    label(x + 520, y, f"{adj:+.2f}", 21, FG, False, "rm")
                d.rectangle((x, 751, x + 534, 884), fill="#182b41")
                d.line((x, 832, x + 534, 832), fill="#455a70", width=2)
                for i, col in enumerate(COLORS):
                    curve = [
                        (x + int(534 * t / (len(ref["phase"]) - 1)), 832 - int(26 * v))
                        for t, v in enumerate(a["regulator"][: k + 1, 3 + i])
                    ]
                    d.line(curve, fill=col, width=3)
                    l, y = curve[-1]
                    d.ellipse((l - 4, y - 4, l + 4, y + 4), fill=col)
            label(
                22,
                922,
                "偏置曲线    /    正值增加下压，负值回收    ·    橙色指甲标记换位组，换指近景隐藏护板",
                21,
                GRAY,
            )
            label(1640, 922, "MuJoCo   /   严格检查   /   1×", 21, GRAY, False, "rm")
            if k == 259:
                im.save(out / "force-b.jpg", quality=95)
            proc.stdin.write(im.tobytes())
        proc.stdin.close()
        if proc.wait():
            raise RuntimeError("ffmpeg")
    for a, cap in pairs:
        cap.release()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("src", type=Path)
    parser.add_argument("out", type=Path)
    args = parser.parse_args()
    render(args.src, args.out)
