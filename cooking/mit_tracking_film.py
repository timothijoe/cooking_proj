"""Synchronized measured physics: free tracking completion versus obstruction stop."""

import argparse
import hashlib
import json
from pathlib import Path
import subprocess

import mujoco as mj
import numpy as np

from .mit_contact import Profile
from .mit_contact_bench import Bench, write
from .mit_contact_film import style, text_event

W, H, FPS = 1440, 1000, 30


def render(folder):
    p = Profile(**json.loads((folder / "index-profile.json").read_text()))
    rows = [json.loads((folder / f"index-{label}" / "observations.json").read_text()) for label in ("free", "blocked")]
    traces = [np.load(folder / f"index-{label}" / "physics.npz") for label in ("free", "blocked")]
    reports = [json.loads((folder / f"index-{label}" / "report.json").read_text()) for label in ("free", "blocked")]
    baseline = json.loads((folder / "index-baseline/report.json").read_text())
    if not np.array_equal(traces[0]["time_s"], traces[1]["time_s"]):
        raise ValueError("Comparison requires identical physical time axes")
    if reports[0]["original_goal_rad"] != reports[1]["original_goal_rad"]:
        raise ValueError("Comparison must share the unchanged original goal")
    times = traces[0]["time_s"]
    playback = [(t, 1.) for t in np.arange(0, times[-1], 1 / FPS)]
    playback += [(t, .5) for t in np.arange(1.8, 3.9, .5 / FPS)]
    duration = len(playback) / FPS
    header = """[Script Info]
ScriptType: v4.00+
PlayResX: 1440
PlayResY: 1000
WrapStyle: 2
[V4+ Styles]
Format: Name, Fontname, Fontsize, PrimaryColour, SecondaryColour, OutlineColour, BackColour, Bold, Italic, Underline, StrikeOut, ScaleX, ScaleY, Spacing, Angle, BorderStyle, Outline, Shadow, Alignment, MarginL, MarginR, MarginV, Encoding
Style: Default,Noto Sans CJK SC,24,&H00FFFFFF,&H00FFFFFF,&H00101820,&H00101820,0,0,0,0,100,100,0,0,1,1,0,7,0,0,0,1
[Events]
Format: Layer, Start, End, Style, Name, MarginL, MarginR, MarginV, Effect, Text
"""
    events = [header]
    static = [(26, 15, "MIT_V2  |  空载完成动作 · 遇阻停止推进", 31),
              (28, 62, "Hand 2.2 / 同一原始终点、同一控制器 / 固定手腕食指台架", 21),
              (28, 110, "空载：有界补偿，继续完成原始动作", 25),
              (750, 110, "有阻挡：冻结目标与补偿，允许停下", 25),
              (28, 936, "MIT_V2：kp=0.5   kd=0.02   总力矩限幅=0.08 N·m   积分前馈上限=0.02 N·m", 20),
              (28, 969, "接触力只作参考，不输入控制器。两侧均为物理仿真，不代表真机已验证。", 19)]
    for x, y, text, size in static:
        events.append(text_event(0, duration, x, y, text, size))
    goal_degrees = np.degrees(p.travel_rad)
    for offset in (0, 720):
        for y, label in ((680, "原始终点"), (724, "发出目标"), (768, "实际位置")):
            events.append(text_event(0, duration, offset + 28, y, label, 21))
        events.append(text_event(0, duration, offset + 130, 817, "闭合量沿同一关节方向投影；到位按全部四轴检查", 18))
    labels = {"SETTLE": "空载基线准备", "TRACK": "推进目标，同时补偿正常跟踪误差",
              "FINISH": "目标已发到终点，继续补偿到位",
              "SUSPECT": "疑似受阻：暂停推进与积分", "BLOCKED": "受阻停下（原始动作未完成）",
              "COMPLETE": "实际到位：完成原始动作", "INCOMPLETE": "达到时限，动作未完成", "FAULT": "异常停止"}
    for k, (t, speed) in enumerate(playback):
        i = max(0, min(len(times) - 1, np.searchsorted(times, t, side="right") - 1))
        a, z = k / FPS, (k + 1) / FPS
        events.append(text_event(a, z, 1080, 21, "同步原速 1×" if speed == 1 else "关键段慢放 0.5×", 24, "62DFFF"))
        events.append(text_event(a, z, 1130, 62, f"仿真 {times[i]:.3f} s", 21))
        for side in range(2):
            row, offset = rows[side][i], side * 720
            origin = np.array([.2, 0, .4, .2])
            target = np.degrees((np.array(row["target"]) - origin) @ p.unit)
            actual = np.degrees((np.array(row["q"]) - origin) @ p.unit)
            for y, value in ((680, goal_degrees), (724, target), (768, actual)):
                events.append(text_event(a, z, offset + 610, y, f"{value:.2f}°", 21))
            color = "7BE19B" if row["stage"] == "COMPLETE" else "6DA6FF" if row["stage"] == "BLOCKED" else "FFFFFF"
            events.append(text_event(a, z, offset + 28, 865, labels[row["stage"]], 23, color))
            error = np.degrees(row["original_goal_error_rad"])
            ff = np.max(np.abs(row["feedforward_nm"]))
            events.append(text_event(a, z, offset + 28, 900, f"最大终点误差 {error:.2f}°  |  补偿 {ff:.4f} N·m", 20))
            events.append(text_event(a, z, offset + 445, 365, f"参考接触力 {row['reference_force_n']:.3f} N", 18))
    (folder / "comparison.ass").write_text("".join(events))
    benches = [Bench(p, .8), Bench(p, .8)]
    full_renderers, zoom_renderers, full_cameras, zoom_cameras = [], [], [], []
    option = mj.MjvOption()
    option.geomgroup[2] = 0
    option.sitegroup[:] = 0
    for b in benches:
        style(b.m, b.platform)
        # The parked mocap fixture contributes to model.stat.extent; its default
        # relative near plane would clip a close camera inside 0.1 m.
        b.m.vis.map.znear = .0001
        full_renderers.append(mj.Renderer(b.m, height=520, width=720))
        zoom_renderers.append(mj.Renderer(b.m, height=190, width=260))
        full, zoom = mj.MjvCamera(), mj.MjvCamera()
        mj.mjv_defaultCamera(full)
        mj.mjv_defaultCamera(zoom)
        full.lookat[:] = [.015, -.012, -.11]
        full.distance, full.azimuth, full.elevation = .36, 25, -8
        zoom.lookat[:] = b.position + [0, 0, .01]
        zoom.distance, zoom.azimuth, zoom.elevation = .08, 0, -5
        full_cameras.append(full)
        zoom_cameras.append(zoom)
    movie = folder / "mit_v2_tracking_comparison.mp4"
    cmd = ["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24",
           "-s", f"{W}x{H}", "-r", str(FPS), "-i", "pipe:0", "-an", "-vf",
           f"ass={folder / 'comparison.ass'}", "-c:v", "libx264", "-preset", "fast", "-crf", "19",
           "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(movie)]
    process = subprocess.Popen(cmd, stdin=subprocess.PIPE)
    try:
        for k, (t, speed) in enumerate(playback):
            i = max(0, min(len(times) - 1, np.searchsorted(times, t, side="right") - 1))
            canvas = np.full((H, W, 3), [14, 22, 33], np.uint8)
            for side, b in enumerate(benches):
                trace, offset, row = traces[side], side * 720, rows[side][i]
                for key in ("qpos", "qvel", "ctrl", "mocap_pos"):
                    getattr(b.d, key)[:] = trace[key][i]
                b.d.time = times[i]
                mj.mj_forward(b.m, b.d)
                full_renderers[side].update_scene(b.d, camera=full_cameras[side], scene_option=option)
                canvas[145:665, offset:offset + 720] = full_renderers[side].render()
                zoom_renderers[side].update_scene(b.d, camera=zoom_cameras[side], scene_option=option)
                canvas[165:355, offset + 440:offset + 700] = zoom_renderers[side].render()
                canvas[162:165, offset + 437:offset + 703] = [50, 73, 90]
                origin = b.origin
                values = (p.travel_rad, (np.array(row["target"]) - origin) @ p.unit,
                          (np.array(row["q"]) - origin) @ p.unit)
                for y, value, color in zip((690, 734, 778), values, ([125, 139, 155], [65, 143, 244], [244, 160, 54])):
                    canvas[y:y + 15, offset + 145:offset + 590] = [35, 49, 64]
                    endpoint = offset + 145 + int(445 * np.clip(value / p.travel_rad, 0, 1))
                    canvas[y:y + 15, offset + 145:endpoint] = color
            canvas[100:925, 718:722] = [43, 62, 77]
            if speed != 1: canvas[:4] = [245, 190, 56]
            process.stdin.write(canvas.tobytes())
            if k % 90 == 0: print(f"rendered {k}/{len(playback)}", flush=True)
    finally:
        process.stdin.close()
        for renderer in (*full_renderers, *zoom_renderers): renderer.close()
        for trace in traces: trace.close()
    if process.wait(): raise RuntimeError("Video encode failed")
    write(folder / "video_report.json", {"frames": len(playback), "fps": FPS, "duration_s": duration,
          "original_speed_duration_s": float(times[-1]), "slow_segment": {"start_s": 1.8, "end_s": 3.9, "speed": .5},
          "original_goal_same": True, "silent": True,
          "trace_sha256": {label: hashlib.sha256((folder / f"index-{label}/physics.npz").read_bytes()).hexdigest()
                           for label in ("free", "blocked")},
          "baseline_final_error_deg": float(np.degrees(baseline["final_original_goal_error_rad"]))})
    print(movie, flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    render(parser.parse_args().folder)
