"""Compare two saved, collision-enabled g72 runs at matched step progress."""

import argparse
import json
import os
import subprocess
from pathlib import Path

os.environ.setdefault("MUJOCO_GL", "egl")
import mujoco as mj
import numpy as np
from PIL import Image, ImageDraw

from . import LOCAL
from .guard_side import BASE, GOLD, MINT, MUTED, Side, camera, label

SIZE = (1600, 1000)
OLD = "#ffb584"
PANEL = "#15283b"
RULE = "#355267"


class Run:
    def __init__(self, path, color):
        self.view = v = Side(path)
        if not v.original or not v.collisions:
            raise ValueError("Expected the fixed guard with active collisions")
        self.color = color
        with np.load(path / "trajectory.npz") as f:
            step, phase = f["step"], f["phase"]
            cuts = [int(np.flatnonzero((phase == "move") & (step == k))[0]) - 1 for k in range(4)]
            self.cuts = np.array(cuts + [len(step) - 1]) - cuts[0]
            sl = slice(cuts[0], None)
            v.q = f["qpos"][sl]
            if "palm_rotation" in f:
                roll_sin = f["palm_rotation"][sl, 2, 0]
            else:
                # Older runs only logged qpos. Reconstruct the same mount axis by FK.
                roll_sin = np.empty(len(v.q))
                for i, q in enumerate(v.q):
                    v.d.qpos[:] = q
                    mj.mj_kinematics(v.m, v.d)
                    roll_sin[i] = v.d.body("r_mount").xmat[6]
            self.tilt = np.degrees(np.arcsin(np.abs(roll_sin)))
            self.tips = f["tips"][sl] * 1000
            self.xyz = f["guard_end_xyz"][sl] * 1000
            self.abd = np.abs(np.degrees(v.q[:, 12]))
            self.dx = self.tips[:, 1, 0] - self.tips[:, 0, 0]
            self.travel = self.xyz[0, 1] - self.xyz[:, 1]
            self.height = self.xyz[:, 2] - self.xyz[0, 2]
            z = f["guard_xyz"][:, :, 2] * 1000
            self.zpeak = [
                max(z[start+1:end+1].max(), self.xyz[end-cuts[0], 2]) - self.xyz[start-cuts[0], 2]
                for start, end in zip(cuts[::2], [cuts[2], len(step)-1])
            ]
        self.summary = dict(
            tilt_peak_deg=self.tilt.max(), x_span_mm=self.dx[0], abduction_peak_deg=self.abd.max(),
            tip_distance_mm=np.linalg.norm(self.tips[0, 1] - self.tips[0, 0]),
            index_gap_mm=v.info["index_min_gap_mm"], A_retreat_mm=self.travel[-1],
            A_reverse_mm=v.info["endpoint"]["max_reverse_mm"], A_lift_by_round_mm=self.zpeak,
            step_times_s=(self.cuts * 0.005).tolist(),
        )

    def draw(self, i):
        v = self.view
        v.pose(i)
        v.m.vis.global_.fovy = 0.115
        v.r.update_scene(v.d, camera(-90, -9, 0.32, [0, 0, 0.061]))
        im = Image.fromarray(v.r.render())
        cam = mj.mjv_averageCamera(*v.r.scene.camera)
        px = im.height / (1000 * (cam.frustum_top - cam.frustum_bottom))

        def project(xyz):
            rel = xyz - 1000 * cam.pos
            return (416 + rel @ np.cross(cam.forward, cam.up) * px, 340 - rel @ cam.up * px)

        d = ImageDraw.Draw(im, "RGBA")
        x, y = project(self.xyz[i])
        d.ellipse((x-11, y-11, x+11, y+11), fill=BASE, outline=GOLD, width=4)
        d.ellipse((x-3, y-3, x+3, y+3), fill=GOLD)
        label(d, (x-20, y-18), "A", 26, GOLD, True, "rm")
        a, b = sorted(map(project, self.tips[i, :2]))
        h = 561
        for x, y in (a, b):
            d.line((x, y, x, h+9), fill=BASE, width=5)
            d.line((x, y, x, h+9), fill=self.color, width=3)
            d.ellipse((x-5, y-5, x+5, y+5), fill=self.color, outline=BASE, width=2)
        d.line((a[0], h, b[0], h), fill=BASE, width=6)
        d.line((a[0], h, b[0], h), fill=self.color, width=3)
        x = (a[0] + b[0]) / 2
        d.rounded_rectangle((x-65, h+6, x+65, h+44), radius=9, fill=BASE)
        label(d, (x, h+24), f"{self.dx[i]:.1f} mm", 25, self.color, True, "mm")
        return im.crop((0, 47, 832, 625)).resize((760, 528), Image.Resampling.LANCZOS)


def chart(d, x, title, runs, indices, field, top):
    label(d, (x, 752), title, 22, bold=True)
    origin = x + 49
    for y in [0, top/2, top]:
        h = 930 - y / top * 140
        d.line((origin, h, origin + 680, h), RULE)
        label(d, (origin-12, h), f"{y:g}", 16, MUTED, anchor="rm")
    for k in range(5):
        u = origin + 170*k
        d.line((u, 790, u, 930), RULE, 2 if k == 2 else 1)
        if k < 4:
            label(d, (u+85, 953), ("食指", "中指＋无名指")[k%2], 17, MUTED, anchor="mm")
    for r, idx, width in zip(runs, indices, [7, 3]):
        vals = getattr(r, field)
        xvals = origin + np.interp(np.arange(len(vals)), r.cuts, np.arange(5)) * 170
        pts = list(zip(xvals, 930 - vals / top * 140))
        d.line(pts, fill=r.color, width=width)
        x0, y0 = pts[idx]
        d.ellipse((x0-6, y0-6, x0+6, y0+6), fill=r.color, outline=BASE, width=1)


def side_by_side(runs, out, titles, keys):
    """Common world frame. Do not subtract the two different starting positions."""
    im = Image.new("RGB", (1600, 1100), BASE)
    d = ImageDraw.Draw(im)
    label(d, (30, 40), "护具 A 点   /   固定侧视", 30, bold=True)
    label(d, (1570, 40), "换位前姿态    ·    两轮实际轨迹    ·    向右为后退", 22, MUTED, anchor="rm")
    for x, r, title, key in zip([28, 812], runs, titles, keys):
        d.rectangle((x, 81, x+759, 680), fill=PANEL)
        label(d, (x+17, 110), title, 23, r.color, True)
        label(d, (x+740, 110), f"食指末节屈曲   {np.degrees(r.view.q[0,14]):.1f}°", 21, anchor="rm")
        v = r.view
        v.pose(0)
        v.m.vis.global_.fovy = 0.112
        v.r.update_scene(v.d, camera(0, 0, 0.32, [0, -0.006, 0.061]))
        img = Image.fromarray(v.r.render())
        cam = mj.mjv_averageCamera(*v.r.scene.camera)
        px = 680 / (1000 * (cam.frustum_top - cam.frustum_bottom))
        rel = r.xyz - 1000 * cam.pos
        uv = np.c_[416 + rel @ np.cross(cam.forward, cam.up)*px, 340 - rel @ cam.up*px]
        ink = ImageDraw.Draw(img)
        ink.line(list(map(tuple, uv)), fill=BASE, width=8)
        ink.line(list(map(tuple, uv)), fill=r.color, width=4)
        u, y = uv[0]
        ink.ellipse((u-9,y-9,u+9,y+9), fill=GOLD, outline=BASE, width=3)
        label(ink, (u-18,y-18), "A", 25, GOLD, True, "rm")
        im.paste(img.crop((0, 47, 832, 625)).resize((760, 528), Image.Resampling.LANCZOS), (x, 141))
        np.savetxt(
            out / (key + ".csv"),
            np.c_[np.arange(len(r.dx)) * 0.005, r.dx, r.abd, np.degrees(v.q[:,14]), r.xyz, r.travel, r.tilt],
            delimiter=",", comments="", fmt="%.8f",
            header="time_s,tip_span_x_mm,abs_mcp_abd_deg,dip_deg,A_x_mm,A_y_mm,A_z_mm,retreat_mm,palm_tilt_deg",
        )
    label(d, (30, 720), "世界坐标  (mm)", 22, bold=True)
    delta = runs[1].xyz[0] - runs[0].xyz[0]
    label(d, (1570, 720), f"{titles[1]}起点    ΔY {delta[1]:+.2f} mm      ΔZ {delta[2]:+.2f} mm", 21, anchor="rm")
    for y in range(40, 7, -4):
        u = 99 + (40-y)*44
        d.line((u, 768, u, 1018), RULE)
        label(d, (u, 1045), str(y), 18, MUTED, anchor="mm")
    for z in range(54, 69, 2):
        y = 1018 - (z-54)*17
        d.line((99, y, 1507, y), RULE)
        label(d, (80, y), str(z), 18, MUTED, anchor="rm")
    label(d, (31, 789), "Z", 19, MUTED)
    label(d, (1550, 1045), "Y", 19, MUTED, anchor="mm")
    for r in runs:
        pts = list(zip(99+(40-r.xyz[:,1])*44, 1018-(r.xyz[:,2]-54)*17))
        d.line(pts, r.color, width=5)
        for j in r.cuts:
            x, y = pts[j]
            d.ellipse((x-6,y-6,x+6,y+6), fill=r.color, outline=BASE, width=2)
        x, y = pts[0]
        label(d, (x-15, y), "起点", 18, r.color, True, "rm")
        x, y = pts[-1]
        label(d, (x+15, y), "终点", 18, r.color, True)
    im.save(out / "side.png")


def compare(old, new, out, still):
    out.mkdir(parents=True, exist_ok=True)
    runs = (Run(old, OLD), Run(new, MINT))
    a, b = runs
    try:
        if a.view.info["target_lift_mm"] != b.view.info["target_lift_mm"]:
            raise ValueError("Match fingertip lifts before comparing posture")
        tips = " / ".join(f"{x:g}" for x in b.view.info["target_lift_mm"])
        upright = b.view.info.get("upright", False)
        titles = ["侧倾版" if a.view.info.get("compact") else "原姿态", "正姿版" if upright else "收拢后"]
        keys = ("baseline", "upright" if upright else "compact")
        info = {key: r.summary for key, r in zip(keys, runs)}
        (out / "summary.json").write_text(json.dumps(info, indent=2) + "\n")

        def draw(i):
            indices = (round(np.interp(i, b.cuts, a.cuts)), i)
            step = min(3, int(np.searchsorted(b.cuts, i, side="right")) - 1)
            im = Image.new("RGB", SIZE, BASE)
            d = ImageDraw.Draw(im)
            label(d, (30, 39), "手掌正姿对比" if upright else "食指收拢对比", 32, bold=True)
            label(d, (277, 41), f"同一护具   /   同一机位   /   指尖目标 {tips} mm", 21, MUTED)
            group = "食指后退" if step % 2 == 0 else "中指和无名指后退"
            label(d, (1570, 40), f"第 {step//2+1} 轮    ·    {group}", 24, anchor="rm")
            for x, r, k, title in zip([28, 812], runs, indices, titles):
                d.rectangle((x, 81, x+759, 713), fill=PANEL)
                label(d, (x+19, 108), title, 24, r.color, True)
                if upright:
                    label(d, (x+174, 108), f"掌部侧倾   {r.tilt[k]:.3f}°", 21, r.color)
                label(d, (x+742, 108), f"食指外展角绝对值   {r.abd[k]:.1f}°", 21, anchor="rm")
                im.paste(r.draw(k), (x, 136))
                label(d, (x+18, 686), f"食指与护具最小间隙   {r.summary['index_gap_mm']:.2f} mm", 20)
                label(d, (x+742, 686), f"A 点回摆   {r.summary['A_reverse_mm']:.3f} mm", 20, GOLD, anchor="rm")
            if upright:
                chart(d, 30, "手掌侧倾角  (°)", runs, indices, "tilt", 18)
            else:
                chart(d, 30, "食指外展角绝对值  (°)", runs, indices, "abd", 36)
            chart(d, 814, "A 点累计后退  (mm)", runs, indices, "travel", 18)
            return im

        side_by_side(runs, out, titles, keys)
        draw(0).save(out / "compare.png")
        draw(90).save(out / "swing.png")
        if not still:
            cmd = [str(LOCAL / "runtime/bin/ffmpeg"), "-loglevel", "error", "-n", "-f", "rawvideo",
                   "-pix_fmt", "rgb24", "-s", "1600x1000", "-r", "30", "-i", "-", "-an", "-c:v",
                   "libx264", "-crf", "17", "-pix_fmt", "yuv420p", "-movflags", "+faststart",
                   str(out / "compare.mp4")]
            end = b.cuts[-1]
            with subprocess.Popen(cmd, stdin=subprocess.PIPE) as proc:
                for i in [*range(0, end, 2), end]:
                    proc.stdin.write(draw(i).tobytes() * (24 if i in (0, end) else 1))
            if proc.returncode:
                raise RuntimeError("Encoding failed")
    finally:
        for r in runs:
            r.view.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for arg in ("baseline", "compact", "out"):
        parser.add_argument(arg, type=Path)
    parser.add_argument("--still", action="store_true")
    args = parser.parse_args()
    compare(args.baseline, args.compact, args.out, args.still)
