"""Fixed, orthographic right-hand views of the mounted historical guard."""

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
from .guard import geometry
from .transfer import DT
from .transfer_video import BASE, MUTED, camera
from .visualize import label

GOLD = "#ffcf5b"
BLUE = "#7ad5ff"
MINT = "#5aead3"
RED = "#ff9286"
SIZE = (1600, 960)


def intersections(m, d, vertices, edges):
    """List observed crossings of actual guard edges and other finger triangles."""
    body = d.body("guard")
    world = vertices @ body.xmat.reshape(3, 3).T + body.xpos
    x, y = world[edges].transpose(1, 0, 2)
    lengths = np.linalg.norm(y - x, axis=1)
    direction = (y - x) / lengths[:, None]
    crossed = []
    for j in np.flatnonzero(m.geom_contype):
        name = m.body(m.geom_bodyid[j]).name
        if not name.startswith(("r_index_", "r_ring_", "r_thumb_", "r_pinky_")):
            continue
        if mj.mj_geomDistance(m, d, m.geom("shield").id, j, 0.1, None) > 0:
            continue
        close = np.linalg.norm((x + y) / 2 - d.geom_xpos[j], axis=1) < m.geom_rbound[j] + lengths * 0.5
        for k in np.flatnonzero(close):
            h = mj.mj_rayMesh(m, d, j, x[k], direction[k])
            if 1e-7 < h < lengths[k] - 1e-7:
                crossed.append(name)
                break
    return crossed


class Side:
    def __init__(self, folder):
        self.m = m = mj.MjModel.from_xml_path(str(folder / "model.xml"))
        self.d = mj.MjData(m)
        self.info = json.loads((folder / "report.json").read_text())
        self.collisions = self.info["guard_finger_contact"]
        # Read the recorded mesh even for historical, deformed runs.
        mesh = ET.parse(folder / "model.xml").find("asset/mesh[@name='guard']")
        self.vertices = np.fromstring(mesh.get("vertex"), sep=" ").reshape(-1, 3)
        self.faces = np.fromstring(mesh.get("face"), dtype=int, sep=" ").reshape(-1, 3)
        v, f = geometry()
        self.original = np.array_equal(self.vertices, v) and np.array_equal(self.faces, f)
        if not self.info["passed"] or "guard_mass_kg" not in self.info:
            raise ValueError("Expected a completed guard observation run")
        with np.load(folder / "trajectory.npz") as a:
            start, split, end = [
                np.flatnonzero((a["phase"] == "move") & (a["step"] == k))[0] - 1 for k in range(3)
            ]
            self.split = split - start
            self.q = a["qpos"][start : end + 1]
            self.xyz = a["guard_end_xyz"][start : end + 1] * 1e3
            self.full = (
                np.vstack((a["guard_xyz"][start + 1 : end + 1].reshape(-1, 3), a["guard_end_xyz"][end])) * 1e3
            )
        self.travel = self.xyz[0, 1] - self.xyz[:, 1]
        self.lift = self.xyz[:, 2] - self.xyz[0, 2]
        self.reverse = np.maximum.accumulate(self.travel) - self.travel
        self.worst = self.info["endpoint"]["round_max_reverse_mm"][0]
        m.vis.global_.orthographic = True
        m.vis.map.znear = 0.01
        m.vis.map.zfar = 60
        m.geom_rgba[0, :3] = [0.11, 0.15, 0.20]
        m.geom_size[0, :2] = 0
        m.vis.headlight.ambient[:] = [0.47, 0.47, 0.47]
        m.vis.headlight.diffuse[:] = [0.31, 0.29, 0.29]
        m.light_diffuse[0] = [0.45, 0.43, 0.39]
        m.light_dir[0] = [0.36, 0.38, -1]
        self.r = mj.Renderer(m, 680, 832)
        self.zoom = mj.Renderer(m, 680, 680)
        self.scene_cam = camera(0, 0, 0.32, [0, 0.001, 0.061])
        self.zoom_cam = camera(0, 0, 0.32, [0, 0.02356, 0.0628])

    def matching_frames(self, other):
        """Map the other run onto this one per step for display only."""
        n = len(other.q)
        times = np.interp(np.arange(n), [0, other.split, n - 1], [0, self.split, len(self.q) - 1])
        return np.rint(times).astype(int)

    def close(self):
        self.r.close()
        self.zoom.close()

    def record(self, out):
        v, faces = self.vertices, self.faces
        edges = np.unique(
            np.sort(np.stack([faces, np.roll(faces, 1, axis=1)], -1).reshape(-1, 2), axis=1), axis=0
        )
        crosses = {}
        leading = []
        for i, q in enumerate(self.q):
            self.d.qpos[:] = q
            mj.mj_forward(self.m, self.d)
            p = self.d.body("guard")
            xyz = (v @ p.xmat.reshape(3, 3).T + p.xpos) * 1000
            if np.linalg.norm(xyz[205] - self.xyz[i]) > 1e-6:
                raise ValueError("Guard vertex and motion record disagree")
            leading.append(xyz[:, 1].max())
            if i % 10 == 0 or i == len(self.q) - 1:
                crosses[f"{i * DT:.3f}"] = intersections(self.m, self.d, v, edges)
        leading = np.asarray(leading)
        s = self.full
        y = s[0, 1] - s[:, 1]
        z = s[:, 2] - s[0, 2]
        info = {
            "guard_mass_g": self.info["guard_mass_kg"] * 1e3,
            "guard_finger_response": self.collisions,
            "split_s": self.split * DT,
            "duration_s": (len(self.q) - 1) * DT,
            "step_mm": np.diff(self.travel[[0, self.split, -1]]).tolist(),
            "peak_reverse_mm": self.worst,
            "net_mm": y[-1],
            "peak_lift_mm": z.max(),
            "peak_lift_s": z.argmax() * DT / 10,
            "end_lift_mm": z[-1],
            "min_lift_mm": z.min(),
            "max_vertex_to_front_mm_5ms": (leading - self.xyz[:, 1]).max(),
            "outermost_reverse_mm_5ms": (leading - np.minimum.accumulate(leading)).max(),
            "observed_guard_edge_crossings_50ms": crosses,
        }
        (out / "side.json").write_text(json.dumps(info, indent=2, allow_nan=False) + "\n")
        np.savetxt(
            out / "point.csv",
            np.c_[np.arange(len(s)) * DT / 10, s, y, z],
            delimiter=",",
            fmt="%.8f",
            header="time_s,x_mm,y_mm,z_mm,retreat_mm,lift_mm",
            comments="",
        )

    def pose(self, i):
        self.d.qpos[:] = self.q[i]
        mj.mj_forward(self.m, self.d)

    def view(self, i, detail=False, color=GOLD):
        r, cam, height = (self.zoom, self.zoom_cam, 0.015) if detail else (self.r, self.scene_cam, 0.089)
        self.m.vis.global_.fovy = height
        r.update_scene(self.d, cam)
        im = Image.fromarray(r.render())
        b = ImageDraw.Draw(im, "RGBA")
        c = mj.mjv_averageCamera(*r.scene.camera)
        if not c.orthographic:
            raise ValueError("Expected fixed metric side view")
        px = im.height / ((c.frustum_top - c.frustum_bottom) * 1000)
        delta = self.xyz - 1000 * c.pos
        x = im.width / 2 + delta @ np.cross(c.forward, c.up) * px
        y = im.height / 2 - delta @ c.up * px
        if detail:
            # The scale is fixed to the table, never re-centered on the current A.
            for k in range(-3, 12):
                u = x[0] + k * px
                b.line((u, 0, u, 680), fill=(225, 241, 255, 56 if k % 2 == 0 else 22), width=1)
                if k in range(0, 9, 2):
                    b.line((u, 646, u, 658), fill=MUTED, width=2)
                    label(b, (u, 629), str(k), 18, "#d9eafb", anchor="mm")
            for k in range(-3, 12):
                vv = y[0] - k * px
                b.line((0, vv, 680, vv), fill=(225, 241, 255, 56 if k % 2 == 0 else 22), width=1)
                if k in range(0, 10, 2):
                    b.rounded_rectangle((6, vv - 13, 40, vv + 13), radius=4, fill=(10, 20, 33, 195))
                    label(b, (23, vv), str(k), 17, anchor="mm")
            b.rounded_rectangle((10, 10, 176, 49), radius=6, fill=(10, 20, 33, 225))
            label(b, (22, 29), "↑  上抬  /  mm", 19)
            label(b, (653, 629), "后退 →", 17, MUTED, anchor="rm")
            u, v = x[0], y[0]
            b.ellipse((u - 7, v - 7, u + 7, v + 7), outline="white", width=2)
            if i:
                path = list(zip(x[: i + 1], y[: i + 1]))
                b.line(path, fill=BASE, width=8, joint="curve")
                b.line(path, fill=color, width=4, joint="curve")
            u, v = x[i], y[i]
            for w in range(round(v) + 16, 617, 12):
                b.line((u, w, u, w + 6), fill=color, width=2)
            b.rounded_rectangle((u + 20, v - 21, u + 60, v + 21), radius=8, fill=BASE)
            label(b, (u + 40, v), "A", 24, color, True, "mm")
        else:
            u, v = x[i], y[i]
            b.line((u, v, u - 71, v - 53, u - 123, v - 53), fill=color, width=2)
            label(b, (u - 145, v - 53), "A", 30, color, True, "mm")
            b.line((40, 635, 40 + px * 10, 635), fill="white", width=3)
            label(b, (40, 609), "10 mm", 17)
        b.ellipse((u - 14, v - 14, u + 14, v + 14), outline=BASE, width=6)
        b.ellipse((u - 12, v - 12, u + 12, v + 12), outline=color, width=3)
        b.ellipse((u - 4, v - 4, u + 4, v + 4), fill=color)
        return im


def main(folder, out, still):
    out.mkdir(parents=True, exist_ok=True)
    old, new = [Side(folder / c) for c in ("coupled", "endpoint")]
    try:
        if old.collisions != new.collisions or old.original != new.original:
            raise ValueError("Choose the same shield for both profiles")
        reference = old.matching_frames(new)
        for case, r in [("coupled", old), ("endpoint", new)]:
            r.record(folder / case)

        def draw(i, compare=False):
            im = Image.new("RGB", SIZE, BASE)
            b = ImageDraw.Draw(im)
            label(b, (30, 40), "护具末端 A 点", 33, bold=True)
            label(b, (296, 43), "右手 Wuji 2    /    固定正侧视    /    0.3×", 22, MUTED)
            phase = "①   食指单独后退" if i < new.split else "②   中指、无名指一起后退"
            label(b, (1566, 40), f"{phase}       {i * DT:.3f} s", 24, anchor="rm")
            b.line((30, 77, 1570, 77), fill="#314559")
            new.pose(i)
            if compare:
                old.pose(reference[i])
                for x, r, col, title in [(74, old, RED, "原轨迹"), (846, new, MINT, "优化后")]:
                    k = reference[i] if r is old else i
                    label(b, (x, 107), title, 23, col, True)
                    label(b, (x + 680, 107), f"最大水平回摆  {r.worst:.2f} mm", 21, col, True, "rm")
                    im.paste(r.view(k, True, col), (x, 140))
                    label(
                        b,
                        (x + 340, 865),
                        f"后退  {r.travel[k]:.2f} mm       上抬  {r.lift[k]:+.2f} mm",
                        24,
                        col,
                        True,
                        "mm",
                    )
            else:
                label(b, (30, 107), "优化后    /    中指佩戴护具", 22, BLUE, True)
                label(b, (890, 107), "A 点局部放大    /    每格 1 mm", 22, GOLD, True)
                im.paste(new.view(i), (30, 140))
                im.paste(new.view(i, True), (890, 140))
                label(b, (32, 865), f"水平后退    {new.travel[i]:.2f} mm", 27, GOLD, True)
                label(b, (595, 865), f"竖直上抬    {new.lift[i]:+.2f} mm", 27, BLUE, True)
                label(b, (1568, 865), f"最大水平回摆    {new.worst:.2f} mm", 27, MINT, True, "rm")
            b.line((30, 903, 1570, 903), fill="#314559")
            label(
                b,
                (32, 931),
                ("11 g 原护具" if new.original else "历史改形护具") + "    /    手指碰撞响应已开启    /    无刀具"
                if new.collisions
                else "11 g 护具刚性安装    /    护具与食指有几何干涉，未启用护具与手指间的碰撞响应    /    无刀具",
                20,
                MUTED,
            )
            return im

        end = len(new.q) - 1
        draw(end).save(out / "side.png")
        draw(int(new.lift.argmax())).save(out / "lift.png")
        draw(end, True).save(out / "compare.png")
        if still:
            return
        for compare, stem in [(False, "side"), (True, "compare")]:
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
                "1600x960",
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
                str(out / (stem + ".mp4")),
            ]
            with subprocess.Popen(cmd, stdin=subprocess.PIPE) as proc:
                for k in [*range(0, end, 2), end]:
                    raw = draw(k, compare).tobytes()
                    proc.stdin.write(raw * (18 if k == 0 else 45 if k == end else 1))
            if proc.returncode:
                raise RuntimeError("Video encoding failed")
    finally:
        for r in (new, old):
            r.close()


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("folder", type=Path)
    cli.add_argument("out", type=Path)
    cli.add_argument("--still", action="store_true")
    args = cli.parse_args()
    main(args.folder, args.out, args.still)
