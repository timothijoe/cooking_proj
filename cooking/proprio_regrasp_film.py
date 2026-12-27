"""Replay a learned proprioception-only regrasp with separate estimate/reference bars."""

import argparse
from pathlib import Path
import subprocess

import mujoco as mj
import numpy as np

from .mit_contact_film import text_event


def render(folder):
    trace = np.load(folder / "rollout.npz")
    model = mj.MjModel.from_xml_path(str((folder / "scene.xml").resolve()))
    data = mj.MjData(model)
    model.vis.global_.offwidth = 1000
    model.vis.global_.offheight = 660
    model.vis.headlight.ambient[:] = .5
    for g in range(model.ngeom):
        b = int(model.geom_bodyid[g])
        name = model.body(b).name
        if name.startswith("l_") and model.geom_contype[g] == 0:
            model.geom_matid[g] = -1
            model.geom_rgba[g] = [.15, .65, .65, 1] if any(f in name for f in ("index_finger", "middle_finger", "ring_finger")) else [.5, .56, .64, 1]
        # Display only: the parked right tool otherwise occludes the left pads.
        ancestor = b
        while ancestor:
            n = model.body(ancestor).name
            if n.startswith("right_") or n.endswith("_R"):
                model.geom_rgba[g, 3] = 0
                break
            ancestor = int(model.body_parentid[ancestor])
    cam = mj.MjvCamera()
    mj.mjv_defaultCamera(cam)
    cam.lookat[:] = [.433, .005, .29]
    cam.distance, cam.azimuth, cam.elevation = .36, 151, -18
    times = trace["time_s"]
    frames = np.arange(0, times[-1], 1 / 25)
    duration = len(frames) / 25
    header = """[Script Info]
ScriptType: v4.00+
PlayResX: 1440
PlayResY: 900
WrapStyle: 2
[V4+ Styles]
Format: Name, Fontname, Fontsize, PrimaryColour, SecondaryColour, OutlineColour, BackColour, Bold, Italic, Underline, StrikeOut, ScaleX, ScaleY, Spacing, Angle, BorderStyle, Outline, Shadow, Alignment, MarginL, MarginR, MarginV, Encoding
Style: Default,Noto Sans CJK SC,24,&H00FFFFFF,&H00FFFFFF,&H00101820,&H00101820,0,0,0,0,100,100,0,0,1,1,0,7,0,0,0,1
[Events]
Format: Layer, Start, End, Style, Name, MarginL, MarginR, MarginV, Effect, Text
"""
    events = [header]
    static = [(26, 15, "无特权接触输入  |  学习估计驱动倒手", 31),
              (28, 63, "Hand 2.2 / 食指、中指、无名指 / 原速物理回放", 21),
              (1030, 125, "策略只读", 25), (1030, 168, "关节角、速度", 23),
              (1030, 205, "target − current", 23),
              (1030, 265, "蓝：估计，参与控制", 22),
              (1030, 302, "橙：真值，仅作评估", 22),
              (28, 846, "先稳定支撑，再退腕、抬指换位、重新落稳。右臂和刀具停放，本画面隐藏。", 21),
              (28, 878, "训练真值只用作监督标签；执行的调压与接触阶段判断全部使用网络估计。", 18)]
    for x, y, text, size in static:
        events.append(text_event(0, duration, x, y, text, size))
    stages = {"APPROACH": "接近：由关节信号判断触碰", "ESTABLISH_SUPPORT": "估计负载，建立三指支撑",
              "SUPPORT_RETREAT": "保持三指支撑，手腕后退，指节展开", "RELEASE_MOVE": "卸载并抬指，向新位置换位",
              "RESEAT": "重新落指：用估计负载调压", "SETTLE": "估计支撑进入稳定区间", "HOLD": "倒手完成，保持新的支撑位置"}
    for k, t in enumerate(frames):
        i = max(0, min(len(times) - 1, np.searchsorted(times, t, side="right") - 1))
        a, z = k / 25, (k + 1) / 25
        events.append(text_event(a, z, 1190, 25, f"{times[i]:.2f} s  /  1×", 23))
        events.append(text_event(a, z, 28, 790, stages[str(trace["phase"][i])], 28))
        for finger, name in enumerate(("食指", "中指", "无名指")):
            y = 365 + finger * 120
            est, ref = trace["estimated_load_n"][i, finger], trace["reference_load_n"][i, finger]
            events.append(text_event(a, z, 1030, y, f"{name}    估计 {est:.3f} N", 21))
            events.append(text_event(a, z, 1132, y + 65, f"参考 {ref:.3f} N", 19))
    (folder / "proprio.ass").write_text("".join(events))
    path = folder / "proprio_regrasp.mp4"
    cmd = ["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24",
           "-s", "1440x900", "-r", "25", "-i", "pipe:0", "-an", "-vf", f"ass={folder / 'proprio.ass'}",
           "-c:v", "libx264", "-preset", "fast", "-crf", "19", "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(path)]
    ff = subprocess.Popen(cmd, stdin=subprocess.PIPE)
    renderer = mj.Renderer(model, height=660, width=1000)
    try:
        for k, t in enumerate(frames):
            i = max(0, min(len(times) - 1, np.searchsorted(times, t, side="right") - 1))
            data.qpos[:] = trace["qpos"][i]
            data.qvel[:] = trace["qvel"][i]
            data.time = times[i]
            mj.mj_forward(model, data)
            renderer.update_scene(data, camera=cam)
            canvas = np.full((900, 1440, 3), [14, 22, 33], np.uint8)
            canvas[110:770, :1000] = renderer.render()
            for finger in range(3):
                for key, y, color in (("estimated_load_n", 407, [65, 143, 244]), ("reference_load_n", 425, [244, 160, 54])):
                    y += finger * 120
                    canvas[y:y + 10, 1030:1390] = [35, 49, 64]
                    endpoint = 1030 + int(360 * np.clip(trace[key][i, finger], 0, 1))
                    canvas[y:y + 10, 1030:endpoint] = color
            ff.stdin.write(canvas.tobytes())
    finally:
        ff.stdin.close()
        renderer.close()
        trace.close()
    if ff.wait(): raise RuntimeError("Video encoding failed")
    print(path, flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    render(parser.parse_args().folder)
