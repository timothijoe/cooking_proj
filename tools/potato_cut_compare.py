"""Show two recorded handovers on the same clock with a blade/finger timeline."""

import argparse
import json
from pathlib import Path
import subprocess

import numpy as np
from PIL import Image, ImageDraw

from .potato_cut_video import font, PHASES
from .potato_cut import STEP

INK = "#101c2b"
TEXT = "#eff5ff"
GRAY = "#aabdd5"
MINT = "#5ce1cf"
GOLD = "#ffbf68"
GROUPS = ("outer", "index")


def compose(src, out):
    import cv2

    recordings = [dict(np.load(src / g / "trace.npz")) for g in GROUPS]
    info = [json.loads((src / g / "report.json").read_text()) for g in GROUPS]
    if any(r["groups"][0] != g or r["overlap_ms"] != [120] * 4 for g, r in zip(GROUPS, info)):
        raise ValueError("Expected the 120 ms matched pair")
    a, b = recordings
    if not np.array_equal(a["lift"], b["lift"]) or not np.allclose(a["knife"][:, 1], b["knife"][:, 1]):
        raise ValueError("Different lift timing")
    events = np.flatnonzero((a["phase"] == "down") & (a["u"] == 1)) + 1
    if not np.all(np.diff(events) == 280):
        raise ValueError("Expected 1.40 s per cut")
    sources = [cv2.VideoCapture(str(out / g / "potato-5.mp4")) for g in GROUPS]
    for video in sources:
        if video.get(cv2.CAP_PROP_FPS) != 50:
            raise ValueError("Expected 50 fps")
    first, last = events[0] // 4, events[2] // 4
    for _ in range(first):
        for video in sources:
            video.grab()
    cmd = [
        "ffmpeg",
        "-v",
        "error",
        "-n",
        "-f",
        "rawvideo",
        "-pix_fmt",
        "rgb24",
        "-s",
        "1856x984",
        "-r",
        "25/2",
        "-i",
        "-",
        "-r",
        "25",
        "-an",
        "-c:v",
        "libx264",
        "-threads",
        "4",
        "-crf",
        "15",
        "-preset",
        "fast",
        "-pix_fmt",
        "yuv420p",
        "-movflags",
        "+faststart",
        str(out / "compare.mp4"),
    ]
    with subprocess.Popen(cmd, stdin=subprocess.PIPE) as proc:
        for i in range(first, last):
            k = (i + 1) * 4 - 1
            cycle = (i - first) // 70
            elapsed = (k + 1 - events[cycle]) * 5
            frames = []
            for video in sources:
                ok, frame = video.read()
                if not ok:
                    raise ValueError("Incomplete input video")
                frames.append(Image.fromarray(cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)))
            im = Image.new("RGB", (1856, 984), INK)
            dr = ImageDraw.Draw(im)

            def label(x, y, s, sz=25, color=TEXT, bold=False, anchor="lm"):
                dr.text((x, y), s, font=font(sz, bold), fill=color, anchor=anchor)

            label(24, 43, "提刀时，哪根手指先退？", 36, bold=True)
            label(520, 46, "固定余料仿真    /    橙色指甲表示换位组    /    换指近景隐藏护板", 24, GRAY)
            label(1820, 44, f"第 {cycle+2} 刀    ·    0.25× 慢放", 29, GOLD, True, "rm")
            im.paste(
                frames[0].crop((16, 96, 976, 816)).resize((592, 444), Image.Resampling.LANCZOS),
                (24, 146),
            )
            label(24, 111, "左手刀路与右手护板  ·  A", 26, MINT, True)
            label(24, 633, f"刃高   {a['knife'][k,1]:.1f} mm", 26)
            label(
                24,
                688,
                "提刀和换指同步" if a["lift"][k] > 0 else "上一刀切断后",
                24,
                GOLD if a["lift"][k] > 0 else GRAY,
            )
            label(603, 687, f"{elapsed} ms", 30, TEXT, True, "rm")
            for j, (rec, x, title) in enumerate(
                zip(recordings, (632, 1240), ("A    食指＋无名指先退", "B    食指先退"))
            ):
                im.paste(frames[j].crop((992, 96, 1584, 540)), (x, 146))
                label(x, 111, title, 26, MINT, True)
                label(x + 580, 111, PHASES[rec["phase"][k]], 22, GOLD, False, "rm")
                for h, (name, v) in enumerate(
                    zip(("食指", "中指", "无名指"), rec["force"][k, :, :3].mean(0))
                ):
                    left = x + 197 * h
                    label(left, 632, name, 21, GRAY)
                    label(left + 172, 632, f"{v:.2f} N", 21, TEXT, False, "rm")
                    dr.rectangle((left, 668, left + 172, 680), fill="#2c4259")
                    if v > 0.001:
                        dr.rectangle((left, 668, left + min(172, 105 * v), 680), fill=MINT)

            def pos(t):
                return 156 + round(1664 * t / 1400)

            def lane(y, t0, t1, title, color):
                l, r = pos(t0), pos(t1)
                dr.rounded_rectangle((l, y, r - 3, y + 55), 7, fill=color)
                label((l + r) // 2, y + 26, title, 22, INK, True, "mm")

            label(24, 781, "刀具", 24, GRAY)
            label(24, 851, "右手", 24, GRAY)
            lane(754, 0, 360, "提刀  360 ms", "#97c6fc")
            lane(754, 360, 760, "高位等待", "#7f9bb9")
            lane(754, 760, 990, "对齐护板", "#97c6fc")
            lane(754, 990, 1400, "下刀  410 ms", "#97c6fc")
            lane(824, 0, 240, "三指支撑", "#7f9bb9")
            lane(824, 240, 460, "第一组  220 ms", MINT)
            lane(824, 460, 680, "第二组  220 ms", MINT)
            lane(824, 680, 1400, "落稳确认、保持支撑", "#7f9bb9")
            dr.rectangle((pos(240), 746, pos(360), 887), outline=GOLD, width=4)
            dr.line((pos(elapsed), 735, pos(elapsed), 895), fill="white", width=5)
            label(pos(300), 924, "重叠 120 ms", 23, GOLD, True, "mm")
            label(1818, 924, "刀间隔  1.52 s → 1.40 s", 25, TEXT, True, "rm")
            if elapsed == 320 and cycle == 0:
                im.save(out / "comparison.jpg", quality=95)
            proc.stdin.write(im.tobytes())
        proc.stdin.close()
        if proc.wait():
            raise RuntimeError("ffmpeg")
    for video in sources:
        video.release()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("src", type=Path)
    parser.add_argument("out", type=Path)
    args = parser.parse_args()
    compose(args.src, args.out)
