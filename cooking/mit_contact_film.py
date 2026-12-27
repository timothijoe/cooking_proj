"""Capture MIT_V2-law physics, then render fixed views and an explicitly slow replay."""

import argparse
from dataclasses import asdict
import hashlib
import json
from pathlib import Path
import subprocess

import mujoco as mj
import numpy as np

from .mit_contact import Calibration, Detector, Probe, Profile, mit_torque
from .mit_contact_bench import Bench, STEP, free_samples, log_row, write

WIDTH, HEIGHT, FPS = 1440, 900, 30


def capture(folder):
    p = Profile(finger="index", hold_s=3.)
    origin, samples = free_samples(p)
    calibration = Calibration.fit(p, origin, samples)
    b = Bench(p, .8)
    b.surface(True)
    detector, probe = Detector(p, calibration), Probe(p, b.origin)
    target, velocity = b.origin.copy(), np.zeros(4)
    rows, states = [], []
    removal_start = None
    done_at = None
    peak_law_error = 0.
    for _ in range(4000):
        if removal_start is not None:
            u = np.clip((b.d.time - removal_start) / .30, 0, 1)
            b.d.mocap_pos[0] = b.position + [0, -.022 * u * u * (3 - 2 * u), 0]
        sample, torque, force = b.tick(target, velocity)
        peak_law_error = max(peak_law_error, float(np.max(np.abs(torque - mit_torque(p, sample)))))
        observed = detector.update(sample)
        target, velocity = probe.step(sample.time_s, observed)
        row = log_row(sample, torque, force, observed, probe.stage)
        row["object_moving"] = removal_start is not None and sample.time_s <= removal_start + .3
        rows.append(row)
        states.append((b.d.time, b.d.qpos.copy(), b.d.qvel.copy(), b.d.ctrl.copy(), b.d.mocap_pos.copy()))
        # The fixture has its own prescribed motion; it is not driven by contact force.
        if probe.first_contact is not None and removal_start is None and sample.time_s - probe.first_contact >= 1.5:
            removal_start = sample.time_s
        if probe.stage == "FAULT":
            raise RuntimeError(probe.reason)
        if probe.stage == "DONE":
            done_at = sample.time_s if done_at is None else done_at
            if sample.time_s - done_at >= .6:
                break
    if probe.reason != "contact_released" or removal_start is None:
        raise RuntimeError("The demonstrated release was not detected")
    if peak_law_error > 1e-10:
        raise RuntimeError("Simulated actuator does not match the MIT_V2 reference law")
    names = ("time_s", "qpos", "qvel", "ctrl", "mocap_pos")
    np.savez_compressed(folder / "physics.npz", **dict(zip(names, zip(*states))))
    write(folder / "observations.json", rows)
    write(folder / "profile.json", asdict(p))
    write(folder / "calibration.json", asdict(calibration))
    report = {"control": "MIT_V2 physical-unit law, MuJoCo integrated actuator equivalent",
              "hardware_connected": False, "physics_timestep_s": .001, "control_period_s": STEP,
              "duration_s": states[-1][0], "first_contact_s": probe.first_contact,
              "object_motion_start_s": removal_start, "object_motion_duration_s": .30,
              "object_motion_m": [0, -.022, 0], "outcome": probe.reason,
              "peak_mit_law_error_nm": peak_law_error,
              "reference_force_used_by_controller": False,
              "peak_reference_force_n": max(r["reference_force_n"] for r in rows)}
    write(folder / "physics_report.json", report)
    print(report, flush=True)


def style(model, platform):
    model.vis.global_.offwidth = 720
    model.vis.global_.offheight = 660
    model.vis.headlight.ambient[:] = .5
    model.vis.headlight.diffuse[:] = .65
    for i in range(model.ngeom):
        if model.geom_group[i] == 1:
            model.geom_matid[i] = -1
            selected = "index_finger" in model.body(model.geom_bodyid[i]).name
            model.geom_rgba[i] = [.12, .68, .65, 1] if selected else [.54, .60, .69, 1]
    model.geom_rgba[platform] = [1, .63, .08, 1]


def ass_time(value):
    cents = round(value * 100)
    return f"{cents // 360000}:{cents // 6000 % 60:02}:{cents // 100 % 60:02}.{cents % 100:02}"


def text_event(start, end, x, y, value, size=24, color="FFFFFF"):
    return (f"Dialogue: 0,{ass_time(start)},{ass_time(end)},Default,,0,0,0,,"
            f"{{\\an7\\pos({x},{y})\\fs{size}\\c&H{color}&}}{value}\n")


def render(folder):
    rows = json.loads((folder / "observations.json").read_text())
    report = json.loads((folder / "physics_report.json").read_text())
    p = Profile(**json.loads((folder / "profile.json").read_text()))
    c = Calibration(**json.loads((folder / "calibration.json").read_text()))
    b = Bench(p, .8)
    style(b.m, b.platform)
    trace = np.load(folder / "physics.npz")
    times = trace["time_s"]
    slow_start = report["first_contact_s"] - .35
    slow_end = report["object_motion_start_s"] + .85
    playback = [(t, "1x") for t in np.arange(0, times[-1], 1 / FPS)]
    playback += [(t, "0.4x") for t in np.arange(slow_start, slow_end, .4 / FPS)]
    duration = len(playback) / FPS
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
    for x, y, text, size in (
        (26, 16, "MIT_V2  |  位置偏差探触", 32),
        (28, 62, "Hand 2.2 · MuJoCo 等效控制律 · 固定手腕 / 食指", 21),
        (28, 110, "全景：青色食指 / 黄色测试物体", 22),
        (750, 110, "接触特写", 22),
        (750, 537, "沿试探方向的关节闭合量", 23),
        (750, 577, "目标", 22), (750, 628, "实际", 22),
        (750, 680, "蓝色是目标，橙色是实测；受阻后出现偏差", 20),
        (28, 835, "kp = 0.5 N·m/rad    kd = 0.02 N·m·s/rad    力矩限幅 = 0.08 N·m", 21),
        (28, 867, "接触判断只用位置偏差；接触力仅显示参考。仿真参数，不是实机标定值。", 19),
    ):
        events.append(text_event(0, duration, x, y, text, size))
    subtitles = {
        "SETTLE": "准备：从当前姿态开始，消除空载跟踪偏差",
        "APPROACH": "慢慢靠近：位置目标推进，手指尝试跟随",
        "HOLD": "检测到接触：冻结位置目标，保留有限预压",
        "RETRACT": "检测到松开：偏差回落，手指主动退回",
        "DONE": "演示完成：已识别接触与解除，并退回起点",
    }
    for k, (t, speed) in enumerate(playback):
        i = max(0, min(len(rows) - 1, np.searchsorted(times, t, side="right") - 1))
        row = rows[i]
        a, end = k / FPS, (k + 1) / FPS
        label = "原速 1×" if speed == "1x" else "关键过程重放 0.4×（慢放）"
        events.append(text_event(a, end, 1020, 25, label, 25, "62DFFF"))
        events.append(text_event(a, end, 1050, 64, f"仿真时间 {row['time_s']:.3f} s", 21))
        caption = subtitles[row["stage"]]
        if row["object_moving"]:
            caption = "外部主动移开物体：观察手指回弹、偏差减小，再识别松开"
        events.append(text_event(a, end, 28, 778, caption, 28))
        desired = (np.array(row["target"]) - c.origin) @ p.unit
        actual = (np.array(row["q"]) - c.origin) @ p.unit
        events.append(text_event(a, end, 1300, 577, f"{np.degrees(desired):5.2f}°", 22, "FFAA55"))
        events.append(text_event(a, end, 1300, 628, f"{np.degrees(actual):5.2f}°", 22, "55BBFF"))
        events.append(text_event(a, end, 750, 715, f"超出空载的偏差 {np.degrees(row['residual_rad']):.2f}°  |  参考力 {row['reference_force_n']:.3f} N", 21))
    (folder / "overlay.ass").write_text("".join(events))
    movie = folder / "mit_v2_contact_demo.mp4"
    cmd = ["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24",
           "-s", f"{WIDTH}x{HEIGHT}", "-r", str(FPS), "-i", "pipe:0", "-an",
           "-vf", f"ass={folder / 'overlay.ass'}", "-c:v", "libx264", "-preset", "fast",
           "-crf", "19", "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(movie)]
    process = subprocess.Popen(cmd, stdin=subprocess.PIPE)
    global_view = mj.Renderer(b.m, height=660, width=720)
    close_view = mj.Renderer(b.m, height=380, width=680)
    option = mj.MjvOption()
    option.geomgroup[2] = 0
    option.sitegroup[:] = 0
    full, close = mj.MjvCamera(), mj.MjvCamera()
    mj.mjv_defaultCamera(full)
    mj.mjv_defaultCamera(close)
    full.lookat[:] = [.015, -.012, -.11]
    full.distance, full.azimuth, full.elevation = .34, 25, -8
    close.lookat[:] = b.position + [0, -.003, .012]
    close.distance, close.azimuth, close.elevation = .105, 0, -5
    try:
        for k, (t, speed) in enumerate(playback):
            i = max(0, min(len(rows) - 1, np.searchsorted(times, t, side="right") - 1))
            row = rows[i]
            b.d.qpos[:] = trace["qpos"][i]
            b.d.qvel[:] = trace["qvel"][i]
            b.d.ctrl[:] = trace["ctrl"][i]
            b.d.mocap_pos[:] = trace["mocap_pos"][i]
            b.d.time = times[i]
            mj.mj_forward(b.m, b.d)
            canvas = np.full((HEIGHT, WIDTH, 3), [14, 22, 33], np.uint8)
            global_view.update_scene(b.d, camera=full, scene_option=option)
            canvas[100:760, :720] = global_view.render()
            close_view.update_scene(b.d, camera=close, scene_option=option)
            canvas[145:525, 740:1420] = close_view.render()
            canvas[100:145, :] = [14, 22, 33]
            canvas[100:760, 720:725] = [43, 62, 77]
            if speed != "1x":
                canvas[0:4] = [245, 190, 56]
            for y, value, color in ((590, (np.array(row["target"]) - c.origin) @ p.unit, [65, 143, 244]),
                                    (641, (np.array(row["q"]) - c.origin) @ p.unit, [244, 160, 54])):
                canvas[y:y + 16, 825:1280] = [35, 49, 64]
                endpoint = int(825 + 455 * np.clip(value / p.travel_rad, 0, 1))
                canvas[y:y + 16, 825:endpoint] = color
            process.stdin.write(canvas.tobytes())
            if k % 90 == 0:
                print(f"rendered {k}/{len(playback)}", flush=True)
    finally:
        process.stdin.close()
        global_view.close()
        close_view.close()
        trace.close()
    if process.wait() != 0:
        raise RuntimeError("Video encoding failed")
    write(folder / "video_report.json", {
        "frames": len(playback), "fps": FPS, "duration_s": duration,
        "segments": [{"speed": 1., "source_start_s": 0., "source_end_s": times[-1].item()},
                     {"speed": .4, "source_start_s": slow_start, "source_end_s": slow_end}],
        "physical_trace_sha256": hashlib.sha256((folder / "physics.npz").read_bytes()).hexdigest(),
        "silent": True, "render_only_changes": "camera, colors, captions; no physics retiming"})
    print(movie, flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--render-only", action="store_true")
    args = parser.parse_args()
    if not args.render_only:
        args.output.mkdir(parents=True, exist_ok=False)
        capture(args.output)
    render(args.output)


if __name__ == "__main__":
    main()
