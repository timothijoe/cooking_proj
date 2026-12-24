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


def mark_contact(frame, x, y):
    """Overlay an open ring on a projected MuJoCo contact, leaving the interface visible."""
    x, y = round(x), round(y)
    h, w = frame.shape[:2]
    x0, x1 = max(0, x - 17), min(w, x + 18)
    y0, y1 = max(0, y - 17), min(h, y + 18)
    if x0 >= x1 or y0 >= y1:
        return
    region = frame[y0:y1, x0:x1]
    radius = np.hypot(np.arange(y0, y1)[:, None] - y, np.arange(x0, x1) - x)
    region[(radius >= 9) & (radius <= 16)] = [34, 27, 11]
    region[(radius >= 10.5) & (radius <= 14.5)] = [255, 197, 37]


def contact_views(renderer, model, d, cam):
    """Fixed profile and plan projections in metres, plus the original full-body camera."""
    blade, guard = model.geom("blade").id, model.geom("shield").id
    points = [c.pos for c in d.contact if blade in c.geom and guard in c.geom and c.dist <= 0]
    center = np.array([0.434, -0.025, 0.304])
    vis = model.vis.global_
    color = model.geom_rgba[guard].copy()
    fovy = vis.fovy
    orthographic = vis.orthographic
    # The right column uses the middle half of each 800 x 900 render.
    try:
        camera(cam)
        vis.fovy = np.degrees(2 * np.arctan(2 * np.tan(np.radians(fovy) / 2)))
        renderer.update_scene(d, camera=cam)
        full = renderer.render()[225:675]
        model.geom_rgba[guard] = [0.02, 0.95, 0.79, 1]
        cam.orthographic = 1
        vis.orthographic = 1
        cam.lookat[:] = center
        cam.distance = 1
        cam.azimuth = 180
        cam.elevation = 0
        vis.fovy = 0.165
        renderer.update_scene(d, camera=cam)
        profile = renderer.render()
        cam.elevation = -90
        vis.fovy = 0.212
        renderer.update_scene(d, camera=cam)
        plan = renderer.render()[225:675]
        for point in points:
            dx, dy, dz = point - center
            mark_contact(profile, 400 + dy * 900 / 0.165, 450 - dz * 900 / 0.165)
            mark_contact(plan, 400 + dy * 900 / 0.212, 225 + dx * 900 / 0.212)
        frame = np.hstack([profile, np.vstack([full, plan])])
        frame[:, 798:802] = [17, 29, 35]
        frame[448:452, 800:] = [17, 29, 35]
        return frame
    finally:
        vis.fovy = fovy
        vis.orthographic = orthographic
        model.geom_rgba[guard] = color
        cam.orthographic = 0


def render(model, trace, out, *, contact_view=False):
    report = json.loads((out.parent / "report.json").read_text())
    times = trace["time_s"]
    stamps = [0.0] + [e["time_s"] for e in report["events"]] + [times[-1] + 1]
    font = "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"

    def text(value, x, y, px, color="white"):
        return f"drawtext=fontfile={font}:text='{value}':x={x}:y={y}:fontsize={px}:fontcolor={color}"

    guided = report.get("guide")
    period = report.get("policy", {}).get("period_steps")
    title = "MARVIN  M6Lite 750    /    正面微侧全景"
    grouped = guided and "groups" in guided
    if grouped:
        title = "M6Lite 750    /    三次退腕，一次移指    ·    贴护指器切片"
    elif guided:
        title = f"M6Lite 750    /    左手定距 {guided['pitch_mm']:g} mm    ·    右刀跟随护指器"
    width, height = (1600, 900) if contact_view else (1280, 720)
    if contact_view:
        if not guided:
            raise ValueError("Contact views need a guard-guided recording")
        mode = "连续跟刀" if "feed_moves" in guided else "刀面与护指器"
        if period:
            mode = f"定节拍切片   {period / 100:.2f} 秒 / 刀"
        if report.get("decisions"):
            mode = f"残差 PPO    ·    {period / 100:.2f} 秒 / 刀"
        if report.get("reseat"):
            mode = "左手调力与支撑预测"
            if "transfer_steps" in report["policy"]:
                mode = f"快速提刀与换指    ·    {period / 100:.2f} 秒 / 刀"
        if report.get("finger_transfer"):
            mode = f"左手快速换指    ·    {period / 100:.2f} 秒 / 刀"
        if report.get("loaded_retreat_steps"):
            mode = f"指尖固定    ·    两次快速退腕    ·    {period / 100:.2f} 秒 / 刀"
        if report.get("policy", {}).get("descent_mix_pct"):
            mode = f"快速升降    ·    {period / 100:.2f} 秒 / 刀"
        if report.get("scheduler") == "ppo":
            mode = "双手协同 PPO    ·    逐刀调速"
        title = f"M6Lite 750    /    {mode}    ·    三视角同步回放"
    filters = [
        f"pad={width}:{height + 120}:0:62:color=0x111D23",
        text(title, 32, 16, 28),
    ]
    if contact_view:
        filters.extend(
            [
                text("青绿色   护指器", 1030, 978, 22, "0x44ead2"),
                text("金圈   几何接触点", 1280, 978, 22, "0xffce50"),
            ]
        )
        for label, x, y in [("沿刀身侧看", 24, 83), ("全景", 825, 83), ("俯视", 825, 535)]:
            filters.append(text(label, x, y, 21) + ":box=1:boxcolor=0x101d25@0.85:boxborderw=9")
        if report.get("scheduler") == "ppo":
            for i, step in enumerate(report["coordination"]):
                action = report["timing_actions"][step["action"]]
                label = f"第 {i + 1} 刀    下刀指令 {10 * action['down']} ms"
                if i:
                    label += f"    目标间隔 {step['target_s']:.2f} s"
                filters.append(
                    text(label, "w-tw-32", 83, 21, "0x56f4ce")
                    + ":box=1:boxcolor=0x101d25@0.85:boxborderw=9"
                    + f":enable='gte(t,{stamps[i]})*lt(t,{stamps[i + 1]})'"
                )
    else:
        filters.append(text("MuJoCo  /  MCUT     固定握持仿真", "w-tw-32", 799, 20, "0x9ccbc8"))
    if guided:
        labels = {
            "APPROACH": "左手下降",
            "ESTABLISH_SUPPORT": "三指压稳土豆",
            "INDEX_LEFT": "左手微调护指器位置",
            "APPROACH_GUIDE": "右刀降至食材上方",
            "FOLLOW_GUARD": "刀面靠近护指器",
            "ALIGN": "确认刀面接触",
            "CUT_DOWN": "沿护指器下刀",
            "CUT_UP": "沿护指器提刀",
            "FEED_GUARD": "指尖固定，右刀随护指器前移",
            "HOLD_GUARD": "退腕到位，三指保持支撑",
            "BACK_OFF": "刀面侧向撤离",
            "LIFT_CLEAR": "右刀抬高让位",
            "SUPPORT_RETREAT": "左手退腕，指尖保持支撑",
            "RELEASE_MOVE": "左手抬指换位",
            "RESEAT": "重新落指",
            "SETTLE": "恢复三指支撑",
            "HOLD": "保持支撑",
        }
        if report.get("reseat"):
            labels.update(RESEAT="网络调节三指压力", SETTLE="预测后续支撑", HOLD="核对三指实测载荷")
            for group_index, event in enumerate(report["reseat"]):
                a = event["ready_time"]
                label = f"落指调力与判断   {event['ticks'] * 10} ms"
                if report.get("finger_transfer"):
                    label = f"移指指令 {10 * report['finger_transfer']['steps']} ms    ·    " + label
                elif report.get("coordination"):
                    transfer = report["coordination"][3 * group_index]["transfer"]
                    label = f"移指指令 {10 * transfer['steps']} ms    ·    " + label
                filters.append(
                    text(label, 825, 446, 22, "0x56f4ce")
                    + ":box=1:boxcolor=0x101d25@0.90:boxborderw=8"
                    + f":enable='gte(t,{a})*lt(t,{a + 1.6})'"
                )
        phases = trace["phase"]
        starts = np.r_[0, np.flatnonzero(phases[1:] != phases[:-1]) + 1, len(times)]
        strokes = 0
        for i, j in itertools.pairwise(starts):
            if phases[i] == "SPLIT":
                continue
            a = times[i] if i else 0
            b = times[j] if j < len(times) else times[-1] + 1
            action = labels[phases[i]]
            if grouped and phases[i] in ("SUPPORT_RETREAT", "FEED_GUARD"):
                strokes += 1
            if grouped and strokes:
                group, segment = divmod(strokes - 1, 3)
                prefix = f"第 {group + 1} 组    ·    "
                if phases[i] in ("RELEASE_MOVE", "RESEAT", "SETTLE", "HOLD"):
                    prefix += "三刀完成    /    "
                else:
                    prefix += f"退腕 {segment + 1} / 3    ·    "
                if period and phases[i] == "SUPPORT_RETREAT" and group:
                    action = "三指已压稳，退腕与右刀靠近同步"
                if phases[i] == "FEED_GUARD":
                    loaded = report.get("loaded_retreat_steps")
                    if report.get("coordination"):
                        loaded = report["coordination"][strokes - 1]["wrist"]
                    if loaded:
                        elapsed = loaded * 10
                        action = f"指尖固定，退腕 {elapsed} ms"
                        filters.append(
                            text(f"带压退腕  {segment} / 2", 825, 446, 22, "0x56f4ce")
                            + ":box=1:boxcolor=0x101d25@0.90:boxborderw=8"
                            + f":enable='gte(t,{a})*lt(t,{b})'"
                        )
                    window = report["events"][strokes - 2].get("lift_window_steps")
                    if window:
                        end = min(b, times[min(i + window, len(times) - 1)])
                        filters.append(
                            text(prefix + "提刀与退腕同步", 32, height + 79, 23, "0x46edce")
                            + f":enable='gte(t,{a})*lt(t,{end})'"
                        )
                        a = end
                action = prefix + action
            filters.append(
                text(action, 32, height + 79, 23, "0xc7d9de") + f":enable='gte(t,{a})*lt(t,{b})'"
            )
    else:
        filters.append(
            text(
                "左手   WUJI 2.2 手套版 + 护指器      右手   WUJI 1 + 木柄菜刀", 32, 799, 20, "0xc7d9de"
            )
        )
    for count, (a, b) in enumerate(itertools.pairwise(stamps)):
        label = f"已切 {count} / {len(stamps) - 2} 刀     当前 {count + 1} 块"
        if guided and count >= 2:
            if period:
                label += f"     实测间隔 {a - stamps[count - 1]:.2f} s"
            label += f"     本片 {guided['material_steps_mm'][count - 2]:.2f} mm"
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
        f"{width}x{height}",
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
    if contact_view:
        model.vis.global_.offheight = max(height, model.vis.global_.offheight)
    with (
        mj.Renderer(model, height, 800 if contact_view else width) as renderer,
        subprocess.Popen(cmd, stdin=subprocess.PIPE) as ff,
    ):
        for t in np.arange(0, times[-1], 0.04):
            i = max(0, np.searchsorted(times, t + 1e-8, side="right") - 1)
            d.time = times[i]
            d.qpos[:] = trace["qpos"][i]
            d.qvel[:] = trace["qvel"][i]
            d.mocap_pos[:] = trace["poses"][i, :, :3]
            d.mocap_quat[:] = trace["poses"][i, :, 3:]
            mj.mj_forward(model, d)
            if contact_view:
                frame = contact_views(renderer, model, d, cam)
            else:
                renderer.update_scene(d, camera=cam)
                frame = renderer.render()
            ff.stdin.write(frame.tobytes())
    if ff.returncode:
        raise RuntimeError("Failed to encode M6Lite video")
