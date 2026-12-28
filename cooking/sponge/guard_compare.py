"""Compare two landing patterns with the same fixed shield."""

import argparse
import json
import os
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

os.environ.setdefault("MUJOCO_GL", "egl")
import mujoco as mj
import numpy as np
from PIL import Image, ImageDraw

from . import LOCAL
from .guard import IndexClearance, add_pieces, geometry
from .guard_side import BASE, GOLD, MINT, MUTED, RED, Side, camera, label
from .transfer import DT

W = 770


def replay_check(folder, reference):
    """Positive control: enable all collision pieces even on the old saved poses.
    mj_forward only; never integrate or use the resulting forces as measurements.
    """
    root = ET.parse(folder / "model.xml").getroot()
    if reference:
        vertices, faces = geometry()
        edges = np.unique(
            np.sort(np.stack([faces, np.roll(faces, 1, axis=1)], -1).reshape(-1, 2), axis=1), axis=0
        )
        body = root.find(".//body[@name='guard']")
        body.find("geom[@name='shield']").attrib.update(contype="0", conaffinity="0")
        add_pieces(root.find("asset"), body, vertices, faces)
    m = mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
    d = mj.MjData(m)
    test = IndexClearance(m)
    with np.load(folder / "trajectory.npz") as a:
        start, end = [np.flatnonzero((a["phase"] == "move") & (a["step"] == j))[0] - 1 for j in (0, 2)]
        q = a["qpos"][start : end + 1]
    counts = []
    gaps = []
    markers = []
    for state in q:
        d.qpos[:] = state
        mj.mj_forward(m, d)
        hits = [
            c
            for c in d.contact
            if (c.geom1 in test.guard and c.geom2 in test.index)
            or (c.geom2 in test.guard and c.geom1 in test.index)
        ]
        counts.append(len(hits))
        # Independent full scan of the 5 ms frames, including the closest point pair.
        pair = np.empty(6)
        best = 0.2
        closest = None
        for g in test.guard:
            for j in test.index:
                gap = mj.mj_geomDistance(m, d, g, j, 0.2, pair)
                if gap < best:
                    best = gap
                    closest = pair.copy().reshape(2, 3)
        gaps.append(1000 * best)
        if reference:
            # The red trace shows actual mesh crossings, not the interior of a hull.
            cross = []
            guard = d.body("guard")
            world = vertices @ guard.xmat.reshape(3, 3).T + guard.xpos
            x, y = world[edges].transpose(1, 0, 2)
            lengths = np.linalg.norm(y - x, axis=1)
            vec = (y - x) / lengths[:, None]
            links = {j for c in hits for j in c.geom if j in test.index}
            for j in sorted(links):
                close = (
                    np.linalg.norm((x + y) / 2 - d.geom_xpos[j], axis=1) < m.geom_rbound[j] + lengths * 0.5
                )
                for k in np.flatnonzero(close):
                    h = mj.mj_rayMesh(m, d, j, x[k], vec[k])
                    if 1e-7 < h < lengths[k] - 1e-7:
                        cross.append(x[k] + h * vec[k])
            markers.append(cross)
        else:
            markers.append(closest)
    if bool(max(counts)) != reference:
        raise ValueError("Expected only the original landing pattern to trigger collisions")
    return np.array(counts), np.array(gaps), markers


def render(view, i, mark, hit, reference):
    view.pose(i)
    view.m.vis.global_.fovy = 0.119
    r = view.r
    r.update_scene(view.d, camera(-37, -17, 0.32, [-0.008, -0.002, 0.065]))
    # Orthographic crop retains the exact same scale in both panels.
    img = Image.fromarray(r.render())
    b = ImageDraw.Draw(img)
    cam = mj.mjv_averageCamera(*r.scene.camera)
    scale = img.height / (cam.frustum_top - cam.frustum_bottom)

    def project(pt):
        rel = pt - cam.pos
        return (
            img.width / 2 + rel @ np.cross(cam.forward, cam.up) * scale,
            img.height / 2 - rel @ cam.up * scale,
        )

    x, y = project(view.xyz[i] / 1000)
    b.line((x, y, x - 60, y - 43, x - 103, y - 43), fill=GOLD, width=3)
    label(b, (x - 122, y - 43), "A", 28, GOLD, True, "mm")
    b.ellipse((x - 12, y - 12, x + 12, y + 12), fill=BASE, outline=GOLD, width=4)
    b.ellipse((x - 3, y - 3, x + 3, y + 3), fill=GOLD)
    if hit:
        for pt in mark:
            x, y = project(pt)
            b.ellipse((x - 3, y - 3, x + 3, y + 3), fill="#ff5b50")
    elif not reference:
        u, v = map(project, mark)
        b.line((u, v), fill=BASE, width=8)
        b.line((u, v), fill=MINT, width=4)
        for x, y in (u, v):
            b.ellipse((x - 5, y - 5, x + 5, y + 5), fill="white", outline=BASE, width=1)
    return img.crop((0, 91, 832, 611)).resize((W, 481), Image.Resampling.LANCZOS)


def main(oldpath, newpath, out, still):
    out.mkdir(exist_ok=True, parents=True)
    hits, before, pairs0 = replay_check(oldpath, True)
    good, after, pairs1 = replay_check(newpath, False)
    old, new = Side(oldpath), Side(newpath)
    try:
        if old.collisions or not new.collisions or not (old.original and new.original):
            raise ValueError("Expected the original Guard/g72 in both runs, with collisions on the new run")
        # Only match frames for display. Metrics use each run's original samples.
        n = len(new.q)
        reference = old.matching_frames(new)
        with np.load(newpath / "trajectory.npz") as a:
            start = np.argmax(a["phase"] == "move")
            intervals = a["index_gap"][start : start + n - 1].reshape(-1) * 1000
        np.testing.assert_allclose(intervals[::10], after[:-1], atol=1e-6)
        change = np.linalg.norm(new.xyz[0] - old.xyz[0])
        nearest = intervals.argmin() * 0.0005
        tip = [h for step in new.info["steps"][:2] for h in step["tip_lift_mm"]]
        report = {
            "frames_5ms": n,
            "reference_frames_5ms": len(old.q),
            "reference_cross_frames": sum(bool(h) for h in pairs0),
            "reference_hit_frames": int(np.count_nonzero(hits)),
            "adjusted_hit_frames": int(np.count_nonzero(good)),
            "initial_A_difference_mm": change,
            "min_gap_mm": intervals.min(),
            "closest_s": nearest,
            "tip_lifts_mm": tip,
        }
        (out / "metrics.json").write_text(json.dumps(report, indent=2) + "\n")
        np.savetxt(
            out / "compare.csv",
            np.c_[
                np.arange(n) * DT, reference * DT, before[reference], after,
                hits[reference], good, old.xyz[reference], new.xyz
            ],
            delimiter=",",
            comments="",
            fmt="%.8f",
            header="time_s,reference_time_s,reference_hull_gap_mm,adjusted_hull_gap_mm,reference_contacts,adjusted_contacts,old_x_mm,old_y_mm,old_z_mm,new_x_mm,new_y_mm,new_z_mm",
        )
        bg = Image.new("RGB", (1600, 1000), BASE)
        b = ImageDraw.Draw(bg)
        label(b, (24, 37), "护具与食指间隙", 31, bold=True)
        label(b, (320, 40), "Wuji 2    /    原护具不变，分步对齐    /    0.3×", 22, MUTED)
        b.line((24, 72, 1576, 72), fill="#33495c")
        for x, c, t in [
            (24, RED, "原落点  ·  回放复查，红点标出穿插"),
            (806, MINT, "调整落点  ·  开启碰撞响应"),
        ]:
            label(b, (x, 104), t, 23, c, True)
        b.rectangle((24, 632, 700, 975), fill="#142739")
        label(b, (49, 668), "A 点侧视轨迹", 24, bold=True)
        label(b, (49, 710), "右移为后退，向上为抬升", 18, MUTED)
        label(b, (49, 760), "原落点", 20, RED, True)
        label(b, (49, 800), "新落点", 20, MINT, True)
        label(b, (49, 859), "相对各自起点", 22, bold=True)
        label(b, (49, 904), f"起点相距 {change:.2f} mm", 19, MUTED)
        label(b, (49, 941), "同一固定点 · 每格 1 mm", 17, MUTED)

        def pos(r, i):
            return 382 + r.travel[i] * 30, 932 - r.lift[i] * 30

        for j in range(9):
            b.line((382 + 30 * j, 692, 382 + 30 * j, 932), fill="#385064")
            b.line((382, 692 + 30 * j, 622, 692 + 30 * j), fill="#385064")
        for r, c, w in [(old, RED, 10), (new, MINT, 4)]:
            b.line([pos(r, k) for k in range(len(r.q))], fill=c, width=w, joint="curve")
        label(b, (730, 666), "调整后食指与护具的最小间隙（mm）", 23, bold=True)
        label(b, (1560, 666), f"最近 {intervals.min():.2f} mm", 23, MINT, True, "rm")

        def axis(k):
            return 806 + round(735 * k / (n - 1))

        top = np.ceil(after.max() / 4) * 4

        def yaxis(mm):
            return 841 - round(128 * mm / top)

        for j in [0, top / 2, top]:
            y = yaxis(j)
            b.line((806, y, 1541, y), fill="#33495c")
            label(b, (790, y), f"{j:g}", 18, MUTED, anchor="rm")
        b.line([(axis(k), yaxis(h)) for k, h in enumerate(after)], fill=MINT, width=4)
        for j in (0, new.split, n - 1):
            label(b, (axis(j), 871), f"{j * DT:g} s", 18, MUTED, anchor="mm")
        b.line((axis(new.split), 708, axis(new.split), 841), fill=MUTED, width=2)
        label(
            b,
            (732, 938),
            f"指尖抬升     食指 {tip[0]:.2f}      中指 {tip[1]:.2f}      无名指 {tip[2]:.2f} mm",
            22,
            bold=True,
        )

        def draw(i):
            im = bg.copy()
            b = ImageDraw.Draw(im)
            title = "①  食指单独后退" if i < new.split else "②  中指和无名指一起后退"
            label(b, (1572, 37), f"{title}        {i * DT:.3f} s", 24, anchor="rm")
            j = reference[i]
            im.paste(render(old, j, pairs0[j], hits[j], True), (24, 135))
            im.paste(render(new, i, pairs1[i], good[i], False), (806, 135))
            label(
                b,
                (773, 104),
                "检测到干涉" if hits[j] else "当前无接触",
                22,
                RED if hits[j] else MUTED,
                True,
                "rm",
            )
            label(b, (1560, 104), f"间隙  {after[i]:.2f} mm", 22, MINT, True, "rm")
            for r, y, c, k in [(old, 760, RED, j), (new, 800, MINT, i)]:
                label(b, (157, y), f"退 {r.travel[k]:.2f} mm", 20, c)
            x, y = pos(new, i)
            b.ellipse((x - 9, y - 9, x + 9, y + 9), outline=GOLD, fill=BASE, width=3)
            x, y = axis(i), yaxis(after[i])
            b.line((x, 704, x, 845), fill="white", width=2)
            b.ellipse((x - 7, y - 7, x + 7, y + 7), fill=MINT, outline="white", width=2)
            return im

        draw(int(after.argmin())).save(out / "closest.png")
        if not still:
            cmd = [
                str(LOCAL / "runtime/bin/ffmpeg"),
                "-loglevel",
                "error",
                "-n",
                "-f",
                "rawvideo",
                "-pix_fmt",
                "rgb24",
                "-s",
                "1600x1000",
                "-r",
                "30",
                "-i",
                "-",
                "-an",
                "-c:v",
                "libx264",
                "-crf",
                "16",
                "-pix_fmt",
                "yuv420p",
                "-movflags",
                "+faststart",
                str(out / "compare.mp4"),
            ]
            with subprocess.Popen(cmd, stdin=subprocess.PIPE) as proc:
                for i in [*range(0, n - 1, 2), n - 1]:
                    proc.stdin.write(draw(i).tobytes() * (18 if i == 0 else 45 if i == n - 1 else 1))
            if proc.returncode:
                raise RuntimeError("Video encoding failed")
    finally:
        old.close()
        new.close()


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("reference", type=Path)
    cli.add_argument("adjusted", type=Path)
    cli.add_argument("out", type=Path)
    cli.add_argument("--still", action="store_true")
    args = cli.parse_args()
    main(args.reference, args.adjusted, args.out, args.still)
