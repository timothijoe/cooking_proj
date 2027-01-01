"""Named cameras and synchronized video layouts for B force-feedback playback."""

from dataclasses import dataclass
from contextlib import ExitStack
import subprocess

import mujoco as mj
from PIL import Image, ImageDraw

BG = "#101c2b"
MINT = "#5ce1cf"
FG = "#edf3fc"
GRAY = "#adc3db"
GOLD = "#ffc675"


@dataclass(frozen=True)
class Camera:
    name: str
    az: float
    el: float
    distance: float
    center: tuple[float, float, float]
    height: float | None = None

    def shoot(self, renderer, model, data):
        cam = mj.MjvCamera()
        mj.mjv_defaultFreeCamera(model, cam)
        cam.azimuth = self.az
        cam.elevation = self.el
        cam.distance = self.distance
        cam.lookat[:] = self.center
        renderer.update_scene(data, camera=cam)
        if self.height is not None:
            # Set the vertical span directly in metres; the renderer derives width.
            for eye in renderer.scene.camera:
                eye.orthographic = 1
                eye.frustum_bottom = -self.height / 2
                eye.frustum_top = self.height / 2
                eye.frustum_center = 0
            if self.el == -90:
                # A direct overhead view catches both lamps on the board.
                for light in renderer.scene.lights[: renderer.scene.nlight]:
                    light.diffuse[:] *= 0.78 if light.headlight else 0.42
                    light.specular[:] *= 0.35
        return Image.fromarray(renderer.render())


OVERVIEW = Camera("双手协同全景", 125, -24, 0.555, (-0.055, 0.002, 0.105))
DETAIL = "动作特写"
PEEL = Camera("表皮近景", 128, -12, 0.168, (0, 0, 0.039))
SWAP = Camera("换指近景", 104, -9, 0.165, (0, -0.005, 0.061))
CONTACT = Camera("刀板侧视", 180, -9, 0.257, (0, -0.01, 0.062))
PROFILE = Camera("刀与护板正侧视", 180, 0, 0.45, (0, -0.007, 0.09), 0.210)
TOP = Camera("刀路俯视", 180, -90, 0.45, (0, -0.014, 0.065), 0.180)


def caption(im, x, y, text, font, size=22):
    d = ImageDraw.Draw(im)
    face = font(size, True)
    w = d.textlength(text, font=face)
    d.rounded_rectangle((x, y, x + w + 26, y + 42), 7, fill=BG)
    d.text((x + 13, y + 20), text, anchor="lm", font=face, fill=FG)


def fit(im, size):
    w, h = im.size
    ratio = min(w / size[0], h / size[1])
    dw, dh = round(ratio * size[0]), round(ratio * size[1])
    x, y = (w - dw) // 2, (h - dh) // 2
    return im.crop((x, y, x + dw, y + dh)).resize(size, Image.Resampling.LANCZOS)


def compose(
    wide, detail, top, profile, *, current, action, seconds, cut, force, edge, events, knife, k, font
):
    """Make a retained overview + switching close-up layout and a fixed-camera one."""
    images = {}
    for classic in (False, True):
        im = Image.new("RGB", (1600, 1060), BG)
        d = ImageDraw.Draw(im)

        def label(x, y, text, size=22, fill=FG, bold=False, anchor="lm"):
            d.text((x, y), text, font=font(size, bold), anchor=anchor, fill=fill)

        label(20, 34, "固定三视角" if classic else "动态三视角", 30, FG, True)
        label(244, 35, "B 方案   /   食指先退   /   三指动态调力", 23, GRAY)
        label(946, 35, f"第 {cut} 刀    {action}", 24, MINT, True)
        label(1578, 35, f"{seconds:.2f} s     1×", 23, FG, False, "rm")
        if classic:
            im.paste(fit(profile, (776, 864)), (16, 70))
            caption(im, 28, 82, PROFILE.name, font)
            im.paste(wide.resize((568, 426), Image.Resampling.LANCZOS), (804, 70))
            caption(im, 816, 82, OVERVIEW.name, font)
            label(1476, 108, "模拟力 / N", 21, GRAY, True, "mm")
            for i, name in enumerate(("食指", "中指", "无名指", "刀与护板")):
                y = 170 + 82 * i
                label(1392, y, name, 20)
                label(1572, y, f"{force[i]:.2f}", 20, GOLD if i == 3 else MINT, True, "rm")
                d.rounded_rectangle((1392, y + 23, 1572, y + 32), 4, fill="#2a4058")
                if force[i] > 0.001:
                    d.rectangle(
                        (1392, y + 23, 1392 + min(180, max(1, force[i] * 125)), y + 32),
                        fill=GOLD if i == 3 else MINT,
                    )
            im.paste(fit(top, (780, 426)), (804, 508))
            caption(im, 816, 520, TOP.name, font)
        else:
            im.paste(wide, (16, 70))
            caption(im, 28, 82, OVERVIEW.name, font)
            im.paste(detail.resize((596, 447), Image.Resampling.LANCZOS), (988, 70))
            caption(im, 1000, 82, DETAIL + "  /  " + current, font, 20)
            im.paste(fit(top, (596, 405)), (988, 529))
            caption(im, 1000, 541, TOP.name, font)
            label(28, 831, "模拟接触力  /  N", 23, GRAY, True)
            for i, name in enumerate(("食指", "中指", "无名指", "刀与护板")):
                x = 28 + 233 * i
                color = GOLD if i == 3 else MINT
                label(x, 878, name)
                label(x + 198, 878, f"{force[i]:.2f}", 25, color, True, "rm")
                d.rounded_rectangle((x, 908, x + 198, 920), 6, fill="#2a4058")
                if force[i] > 0.001:
                    d.rectangle((x, 908, x + min(198, max(1, force[i] * 136)), 920), fill=color)
        label(24, 973, f"刃高   {edge:5.1f} mm", 24, FG, True)
        label(24, 1020, "MuJoCo   /   自由土豆", 20, GRAY)
        label(366, 973, "切断位置   /   砧板 Y 轴", 22, GRAY)
        label(366, 1020, "黄点为当前刀位，青色为已切位置", 19, GRAY)

        def project(y):
            return 735 + (y + 50) * 15.8

        d.line((project(-50), 990, project(2), 990), fill="#536e87", width=3)
        for y in range(-50, 1, 5):
            px = project(y)
            d.line((px, 986, px, 1005), fill=GRAY, width=2)
            label(px, 1026, str(y), 18, GRAY, False, "mm")
        for j, t in enumerate(events):
            if t > k:
                break
            x = project(knife[t, 0])
            d.line((x, 972, x, 1000), fill=MINT, width=3)
            label(x, 960, str(j + 1), 19, MINT, True, "mm")
        x = project(knife[k, 0])
        d.ellipse((x - 7, 983, x + 7, 997), fill=GOLD)
        label(1580, 1026, "mm", 16, GRAY, False, "rm")
        images["fixed" if classic else "dynamic"] = im
    return images


def write_pack(out, indices, make_frame, fps, cover):
    with ExitStack() as stack:
        procs = {}
        for k in indices:
            frames = make_frame(k)
            for name, im in frames.items():
                if name not in procs:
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
                        f"{im.width}x{im.height}",
                        "-r",
                        str(fps),
                        "-i",
                        "-",
                        "-an",
                        "-c:v",
                        "libx264",
                        "-threads",
                        "3",
                        "-preset",
                        "fast",
                        "-crf",
                        "16",
                        "-pix_fmt",
                        "yuv420p",
                        "-movflags",
                        "+faststart",
                        str(out / (name + ".mp4")),
                    ]
                    procs[name] = stack.enter_context(subprocess.Popen(cmd, stdin=subprocess.PIPE))
                procs[name].stdin.write(im.tobytes())
                if k == cover:
                    im.save(out / (name + ".jpg"), quality=95)
        for p in procs.values():
            p.stdin.close()
        for p in procs.values():
            if p.wait():
                raise RuntimeError("Video encoding failed")


def detail_camera(phase):
    """Current close-up and the shield visibility used by B playback."""
    if phase == "approach":
        return PEEL, True
    if phase in ("ready", "index", "pair", "hold", "align"):
        return SWAP, False
    return CONTACT, True


def write_index(src, out, trace, events, stride, step):
    """The composite frame PTS and the simulation sample time have different origins."""
    import csv
    import hashlib
    import json
    from dataclasses import asdict
    import numpy as np

    info = {
        "name": "MuJoCo B",
        "source_sha256": {
            name: hashlib.sha256((src / name).read_bytes()).hexdigest()
            for name in ("trace.npz", "motion.npz", "slices.npz", "report.json")
        },
        "raw_size_px": [960, 720],
        "perspective_fovy_deg": 32,
        "units": "az/el in degrees, center/distance/orthographic height in metres",
        "cameras": [asdict(c) for c in (OVERVIEW, PEEL, SWAP, CONTACT, PROFILE, TOP)],
        "fps": round(1 / (step * stride)),
        "note": "Review composites contain overlays and phase-coded nails. Camera values precede cropping.",
    }
    (out / "cameras.json").write_text(json.dumps(info, ensure_ascii=False, indent=2) + "\n")
    with (out / "frames.csv").open("w", newline="", encoding="utf-8") as f:
        rows = csv.writer(f)
        rows.writerow(
            (
                "frame",
                "pts_s",
                "sample",
                "sim_s",
                "cut",
                "phase",
                "overlap",
                "detail_camera",
                "detail_guard_visible",
                "orange_nails",
                "cuts_done",
            )
        )
        for j, k in enumerate(range(stride - 1, len(trace["phase"]), stride)):
            phase = trace["phase"][k]
            close, visible = detail_camera(phase)
            rows.writerow(
                (
                    j,
                    f"{j*stride*step:.3f}",
                    k,
                    f"{(k+1)*step:.3f}",
                    int(trace["round"][k]) + 1,
                    phase,
                    int(trace["lift"][k] > 0),
                    close.name,
                    int(visible),
                    {"index": "index", "pair": "middle+ring"}.get(phase, ""),
                    np.searchsorted(events, k, side="right"),
                )
            )
