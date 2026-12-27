"""Original 35a versus contact-proxy cutting, on one unwarped simulation clock."""

import argparse
import hashlib
from pathlib import Path
import subprocess

import mujoco as mj
import numpy as np

from .cutting.run import load
from .mit_contact_film import text_event
from .proprio_regrasp import read, write


def render(original, student, output):
    output.mkdir(parents=True, exist_ok=False)
    folders = (original, student)
    reports = [read(f / "report.json") for f in folders]
    if reports[0]["base_seed"] != reports[1]["base_seed"]:
        raise ValueError("Comparison needs identical base seeds")
    models, traces, states, inputs = [], [], [], []
    for folder in folders:
        m, trace = load(folder)
        models.append(m)
        traces.append(trace)
        states.append(mj.MjData(m))
        inputs.append(np.load(folder / "inputs.npz"))
        m.vis.global_.offwidth, m.vis.global_.offheight = 800, 650
        m.vis.headlight.ambient[:] = .5
        m.vis.map.znear = .0001
        for g in range(m.ngeom):
            name = m.body(m.geom_bodyid[g]).name
            if name.startswith("l_") and m.geom_contype[g] == 0:
                m.geom_matid[g] = -1
                m.geom_rgba[g] = [.15, .65, .65, 1] if any(f in name for f in ("index_finger", "middle_finger", "ring_finger")) else [.5, .56, .64, 1]
    duration = max(t["time_s"][-1] for t in traces)
    stamps = np.arange(0, duration + .5, .04)
    end = len(stamps) / 25
    header = """[Script Info]
ScriptType: v4.00+
PlayResX: 1600
PlayResY: 1000
WrapStyle: 2
[V4+ Styles]
Format: Name, Fontname, Fontsize, PrimaryColour, SecondaryColour, OutlineColour, BackColour, Bold, Italic, Underline, StrikeOut, ScaleX, ScaleY, Spacing, Angle, BorderStyle, Outline, Shadow, Alignment, MarginL, MarginR, MarginV, Encoding
Style: Default,Noto Sans CJK SC,24,&H00FFFFFF,&H00FFFFFF,&H00101820,&H00101820,0,0,0,0,100,100,0,0,1,1,0,7,0,0,0,1
[Events]
Format: Layer, Start, End, Style, Name, MarginL, MarginR, MarginV, Effect, Text
"""
    events = [header]
    for x, y, text, size in (
        (28, 15, "连续九刀 + 倒手  |  原版与无真实接触力反馈版", 31),
        (28, 62, f"同一 35a 调度策略 / 底层种子 {reports[0]['base_seed']} / 原速、同一仿真时间", 21),
        (28, 110, "原版 35a：真实接触力反馈", 27),
        (828, 110, "接入版：关节信号估计三指与护指器受力", 25),
        (28, 955, "右侧真实接触力只作独立评估，不进入策略、调压或接触放行。未做实机验证。", 21),
    ):
        events.append(text_event(0, end, x, y, text, size))
    phase_labels = {"READY": "准备", "APPROACH": "建立初次接触", "ESTABLISH_SUPPORT": "建立三指支撑",
        "SUPPORT_RETREAT": "带压退腕", "FEED_GUARD": "退腕并跟刀", "HOLD_GUARD": "保持支撑", "APPROACH_GUIDE": "刀具靠近",
        "FOLLOW_GUARD": "刀面贴近护指器", "ALIGN": "接触确认", "CUT_DOWN": "下刀", "SPLIT": "完成切分", "CUT_UP": "提刀",
        "LIFT_CLEAR": "提刀让位", "RELEASE_MOVE": "抬指换位", "RESEAT": "重新落指", "SETTLE": "确认支撑", "HOLD": "保持支撑", "STOPPED": "已中止"}
    regrasp_times = []
    for trace in traces:
        held = trace["phase"] == "HOLD"
        ends = np.flatnonzero(held & np.r_[~held[1:], True])
        regrasp_times.append(trace["time_s"][ends])
    for k, t in enumerate(stamps):
        a, z = k / 25, (k + 1) / 25
        events.append(text_event(a, z, 1290, 24, f"{min(t, duration):.2f} s / " + ("1×" if t <= duration else "结果停留"), 22))
        for side, (trace, report, data) in enumerate(zip(traces, reports, inputs)):
            offset = side * 800
            i = max(0, min(len(trace["time_s"]) - 1, np.searchsorted(trace["time_s"], t, side="right") - 1))
            j = max(0, min(len(data["time_s"]) - 1, np.searchsorted(data["time_s"], t, side="right") - 1))
            cuts = sum(e["time_s"] <= t + 1e-9 for e in report["events"])
            grasps = min(report["regrasps"], int(np.sum(regrasp_times[side] <= t + 1e-9)))
            phase = phase_labels.get(str(trace["phase"][i]), str(trace["phase"][i]))
            if t >= trace["time_s"][-1]:
                phase = "九刀和三次倒手完成" if report["controller_finished"] else f"停止：{cuts} 刀 / {grasps} 次倒手"
            events.append(text_event(a, z, offset + 28, 810, f"{cuts}/9 刀    {grasps}/3 次倒手    {phase}", 25))
            values = data["estimated_load_n"][j]
            label = "输入真值" if side == 0 else "输入估计"
            events.append(text_event(a, z, offset + 28, 855, f"三指{label}：{values[0]:.2f} / {values[1]:.2f} / {values[2]:.2f} N", 22))
            note = f"本轮实际瞬时峰值：指腹 {report['true_finger_peak_n']:.2f} N / 护指器 {report['true_guard_peak_n']:.2f} N"
            events.append(text_event(a, z, offset + 28, 893, note, 20))
            if t >= trace["time_s"][-1] and not report["success"]:
                warning = "独立受力检查未全通过" if report["controller_finished"] else (report.get("reason") or "任务未完成")
                if len(warning) > 50: warning = warning[:50]
                events.append(text_event(a, z, offset + 28, 925, warning, 20, "66AAFF"))
    (output / "comparison.ass").write_text("".join(events))
    movie = output / "nine_cut_comparison.mp4"
    ff = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", "1600x1000",
        "-r", "25", "-i", "pipe:0", "-an", "-vf", f"ass={output / 'comparison.ass'}", "-c:v", "libx264", "-preset", "fast",
        "-crf", "19", "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(movie)], stdin=subprocess.PIPE)
    renderers = [mj.Renderer(m, height=650, width=800) for m in models]
    camera = mj.MjvCamera()
    mj.mjv_defaultCamera(camera)
    camera.lookat[:] = [.433, -.02, .29]
    camera.distance, camera.azimuth, camera.elevation = .55, 151, -18
    try:
        for k, t in enumerate(stamps):
            canvas = np.full((1000, 1600, 3), [14, 22, 33], np.uint8)
            for side, (m, d, trace, renderer) in enumerate(zip(models, states, traces, renderers)):
                i = max(0, min(len(trace["time_s"]) - 1, np.searchsorted(trace["time_s"], t, side="right") - 1))
                d.qpos[:] = trace["qpos"][i]
                d.qvel[:] = trace["qvel"][i]
                d.mocap_pos[:] = trace["poses"][i, :, :3]
                d.mocap_quat[:] = trace["poses"][i, :, 3:]
                d.time = trace["time_s"][i]
                mj.mj_forward(m, d)
                renderer.update_scene(d, camera=camera)
                canvas[150:800, side * 800:(side + 1) * 800] = renderer.render()
            canvas[100:945, 798:802] = [43, 62, 77]
            ff.stdin.write(canvas.tobytes())
            if k % 100 == 0: print(f"rendered {k}/{len(stamps)}", flush=True)
    finally:
        ff.stdin.close()
        for renderer in renderers: renderer.close()
        for data in inputs: data.close()
    if ff.wait(): raise RuntimeError("Encoding failed")
    write(output / "video_report.json", {"frames": len(stamps), "fps": 25, "width": 1600, "height": 1000,
        "duration_s": end, "shared_simulation_clock": True, "silent": True,
        "sources": {str(f): hashlib.sha256((f / "rollout.npz").read_bytes()).hexdigest() for f in folders}})
    print(movie, flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("original", type=Path)
    parser.add_argument("student", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    render(args.original, args.student, args.output)
