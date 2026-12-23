"""Fixed full-body view of the measured M6Lite trajectory."""

import itertools
import json
import subprocess

import mujoco as mj
import numpy as np


def camera(cam):
    """Nearly frontal, about nine degrees toward the knife side of the torso."""
    cam.azimuth, cam.elevation, cam.distance = 137, -13, 1.24
    cam.lookat[:] = [0.15, 0.143, 0.276]


def render(model, trace, out):
    report = json.loads((out.parent / "report.json").read_text())
    times = trace["time_s"]
    stamps = [0.0] + [e["time_s"] for e in report["events"]] + [times[-1] + 1]
    font = "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"

    def text(value, x, y, px, color="white"):
        return f"drawtext=fontfile={font}:text='{value}':x={x}:y={y}:fontsize={px}:fontcolor={color}"

    filters = [
        "pad=1280:840:0:62:color=0x111D23",
        text("MARVIN  M6Lite 750    /    正面微侧全景", 32, 16, 28),
        text("左手   WUJI 2.2 手套版 + 护指器      右手   WUJI 1 + 木柄菜刀", 32, 799, 20, "0xc7d9de"),
        text("MuJoCo  /  MCUT     固定握持仿真", "w-tw-32", 799, 20, "0x9ccbc8"),
    ]
    for count, (a, b) in enumerate(itertools.pairwise(stamps)):
        label = f"已切 {count} / {len(stamps) - 2} 刀     当前 {count + 1} 块"
        filters.append(text(label, "w-tw-32", 18, 24, "0xf2cb92") + f":enable='gte(t,{a})*lt(t,{b})'")
    cmd = [
        "ffmpeg",
        "-n",
        "-loglevel",
        "error",
        "-f",
        "rawvideo",
        "-pixel_format",
        "rgb24",
        "-video_size",
        "1280x720",
        "-framerate",
        "25",
        "-i",
        "-",
        "-vf",
        ",".join(filters),
        "-c:v",
        "libx264",
        "-threads",
        "4",
        "-crf",
        "17",
        "-preset",
        "fast",
        "-pix_fmt",
        "yuv420p",
        "-movflags",
        "+faststart",
        str(out),
    ]
    d = mj.MjData(model)
    cam = mj.MjvCamera()
    camera(cam)
    with mj.Renderer(model, 720, 1280) as renderer, subprocess.Popen(cmd, stdin=subprocess.PIPE) as ff:
        for t in np.arange(0, times[-1], 0.04):
            i = max(0, np.searchsorted(times, t + 1e-8, side="right") - 1)
            d.time = times[i]
            d.qpos[:] = trace["qpos"][i]
            d.qvel[:] = trace["qvel"][i]
            d.mocap_pos[:] = trace["poses"][i, :, :3]
            d.mocap_quat[:] = trace["poses"][i, :, 3:]
            mj.mj_forward(model, d)
            renderer.update_scene(d, camera=cam)
            ff.stdin.write(renderer.render().tobytes())
    if ff.returncode:
        raise RuntimeError("Failed to encode M6Lite video")
