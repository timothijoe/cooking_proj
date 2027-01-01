"""Render synchronized two- or three-view replays of MuJoCo potato experiments."""

import argparse
import json
import subprocess
from functools import lru_cache
from pathlib import Path
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np
from PIL import Image, ImageDraw, ImageFont
from scipy.spatial.transform import Rotation

from . import potato_views as views
from .potato_cut import COUNT, STEP, SUPPORT, build, guard, mesh, stock, tool, vec

V6 = Path("local/research/experiments/flat_hover_01/simulation")
PHASES = {
    "approach": "落指",
    "index": "食指换位",
    "outer": "两侧指齐退",
    "middle": "中指换位",
    "ring": "无名指换位",
    "ready": "起始支撑",
    "pair": "中指、无名指换位",
    "hold": "三指压稳",
    "align": "按护板定位",
    "down": "贴板下刀",
    "up": "原位提刀",
}


def left_glove():
    """Apply the left hand's archived skin weights to a single rigid grip."""
    with np.load(guard.ARCHIVE) as a:
        t = 300
        bind = a["Wuji1_Left_bind"]
        pose = a["Wuji1_Left_poses"][t]
        rot = pose[:, :, :3] @ bind[:, :, :3].transpose(0, 2, 1)
        trans = pose[:, :, 3] - (rot @ bind[:, :, 3:]).squeeze(2) - a["edge"][t]
        for part in a["Wuji1_Left_parts"]:
            prefix = "Wuji1_Left_" + part
            v = a[prefix + "_v"]
            w = a[prefix + "_weights"]
            idx = a[prefix + "_ids"]
            p = np.zeros_like(v)
            for j, ids in enumerate(idx.T):
                p += w[:, j : j + 1] * (np.einsum("nij,nj->ni", rot[ids], v) + trans[ids])
            yield p, a[prefix + "_f"].reshape(-1, 3)


def visuals(slices, physics, peel=False, smooth=False):
    xml = ET.fromstring(
        """<mujoco><compiler angle="radian"/>
    <visual><global offwidth="960" offheight="720" fovy="32"/>
    <quality offsamples="2" shadowsize="2048"/><map znear=".001" zfar="6"/>
    <headlight ambient=".49 .49 .52" diffuse=".4 .4 .42" specular=".1 .1 .1"/></visual>
    <statistic extent=".7"/><asset><texture type="skybox" builtin="gradient" rgb1=".12 .19 .27" rgb2=".32 .38 .45" width="256" height="1536"/></asset><worldbody>
    <light pos="-.25 -.45 .85" dir=".25 .45 -.85" diffuse=".57 .55 .51" directional="true"/>
    <light pos=".4 .4 .6" dir="-.4 -.4 -.6" diffuse=".31 .34 .4" castshadow="false"/>
    <geom type="plane" size="1 1 .01" pos="0 0 -.021" rgba=".22 .26 .29 1"/>
    <geom type="box" size=".315 .225 .01" pos="-.04 0 -.01" rgba=".69 .59 .46 1"/>
    </worldbody></mujoco>"""
    )
    asset = xml.find("asset")
    world = xml.find("worldbody")
    old = ET.parse(V6 / "v6.xml").getroot()
    root = old.find(".//body[@name='r_mount']")
    root.set("mocap", "true")
    root.set("quat", "1 0 0 0")
    root.set("pos", "0 0 0")
    world.append(root)
    for item in old.find("asset"):
        if item.get("name", "").startswith(("r_", "wuji_")):
            asset.append(item)
    xml.append(old.find("deformable"))
    for g in xml.iter():
        if "file" in g.attrib:
            g.set("file", str((V6 / g.get("file")).resolve()))
        if g.tag == "geom":
            g.set("contype", "0")
            g.set("conaffinity", "0")

    def part(body, name, v, f, color):
        mesh(asset, name, v, f)
        if name.startswith("cap"):
            asset[-1].set("inertia", "shell")
        return ET.SubElement(
            body, "geom", type="mesh", mesh=name, rgba=color, contype="0", conaffinity="0"
        )

    # Preserve the exact rigid plate and ring used by the dynamics run.
    i = physics.geom("guard").id
    k = physics.geom_dataid[i]
    lo = physics.mesh_vertadr[k]
    hi = physics.mesh_faceadr[k]
    v = physics.mesh_vert[lo : lo + physics.mesh_vertnum[k]]
    f = physics.mesh_face[hi : hi + physics.mesh_facenum[k]]
    v = Rotation.from_quat(np.roll(physics.geom_quat[i], -1)).apply(v) + physics.geom_pos[i]
    if physics.nq == 23:
        mount = ET.SubElement(world, "body", name="fixture", mocap="true")
        part(mount, "plate", v, f, ".04 .68 .72 1")
        # Illustrative wrist fixture. Only the compliant panel has collision geometry.
        path = [
            [0.011, -0.161, -0.013],
            [0.011, -0.16, 0.032],
            [-0.005, -0.043, 0.032],
            [-0.005, -0.043, 0.011],
        ]
        for a, b in zip(path, path[1:]):
            ET.SubElement(
                mount,
                "geom",
                type="capsule",
                fromto=vec([*a, *b]),
                size=".00165",
                rgba=".09 .47 .55 1",
                contype="0",
                conaffinity="0",
            )
    else:
        part(root.find(f".//body[@name='{guard.BODY}']"), "plate", v, f, ".04 .68 .72 1")
    blade = ET.SubElement(world, "body", name="knife", mocap="true")
    for j, (v, f) in enumerate(tool()):
        color = [".63 .69 .77 1", ".88 .92 .94 1", ".49 .55 .61 1", ".33 .16 .08 1"]
        part(blade, "tool" + str(j), v, f, color[j] if j < len(color) else color[2])
    for j, (v, f) in enumerate(left_glove()):
        part(blade, "left" + str(j), v, f, [".18 .2 .24 1", ".15 .16 .185 1", ".07 .08 .09 1"][j])
    files = {}
    if peel:
        from .potato_peel import materials, surface_obj, smoother

        files = materials(asset, smooth)
        if smooth:
            smooth_vertices = smoother()
    for j in range(COUNT + 1):
        obj = ET.SubElement(world, "body", name=f"piece{j}", mocap="true")
        v = slices[f"vertices{j}"]
        if smooth:
            v = smooth_vertices(v)
        f = slices[f"triangles{j}"]
        ids = slices[f"materials{j}"]
        if peel:
            name = f"food{j}"
            files[name + ".obj"] = surface_obj(v, f[ids == 0] if smooth else f)
            ET.SubElement(
                asset,
                "mesh",
                name=name,
                file=name + ".obj",
                maxhullvert="900",
                smoothnormal="true" if smooth else "false",
            )
            ET.SubElement(
                obj, "geom", type="mesh", mesh=name, material="skin", contype="0", conaffinity="0"
            )
        else:
            part(obj, "food" + str(j), v, f, ".69 .42 .17 1")
        # Interior exposed only after the corresponding cut.
        for n in np.unique(ids[ids > 0]):
            faces = f[ids == n]
            vid, inv = np.unique(faces.ravel(), return_inverse=True)
            cap = v[vid].copy()
            sign = 1 if j < n else -1
            cap[:, 1] += sign * 0.00003
            # Add a buried apex for MuJoCo's convex hull.
            apex = cap.mean(0) - [0, sign * 0.0001, 0]
            part(obj, f"cap{n}_{j}", np.vstack([cap, apex]), inv.reshape(-1, 3), ".98 .81 .44 1")
            if peel:
                obj[-1].attrib.pop("rgba")
                obj[-1].set("material", "flesh")
    return mj.MjModel.from_xml_string(ET.tostring(xml, encoding="unicode"), assets=files)


@lru_cache(None)
def font(size, bold=False):
    style = "Bold" if bold else "Regular"
    return ImageFont.truetype(f"/usr/share/fonts/opentype/noto/NotoSansCJK-{style}.ttc", size, index=2)


def render(src, out, preview, *, view_pack=False):
    a = dict(np.load(src / "trace.npz"))
    slices = dict(np.load(src / "slices.npz"))
    report = json.loads((src / "report.json").read_text())
    free = report.get("free", False)
    if free:
        motion = dict(np.load(src / "motion.npz"))
    single = report.get("guide") == "wrist"
    fast = report.get("fast_pair", False)
    alternate = fast and report.get("groups", ["outer"])[0] == "index"
    overlap = max(report.get("overlap_ms", [0]))
    stride = 4 if fast else 8
    pitch = report.get("target_pitch_mm", 5.0)
    physics, _ = build(stock(), wrist=single, fast=fast)
    d = mj.MjData(physics)
    regulated = report.get("force_feedback", False)
    if view_pack and not (regulated and alternate and not single):
        raise ValueError("The review layouts expect a B force-feedback recording")
    model = visuals(slices, physics, peel=free, smooth=regulated)
    data = mj.MjData(model)
    if [model.joint(i).name for i in range(20)] != [physics.joint(i + 2).name for i in range(20)]:
        raise ValueError("Hand mismatch")
    caps = [
        (int(model.mesh(model.geom_dataid[i]).name[3]), i)
        for i in range(model.ngeom)
        if model.geom_dataid[i] >= 0 and model.mesh(model.geom_dataid[i]).name.startswith("cap")
    ]
    out.mkdir(exist_ok=True, parents=True)

    nail_ids = {
        s: mj.mj_name2id(model, mj.mjtObj.mjOBJ_SKIN, f"r_{s}_finger_distal_nail_cap")
        for s in ("index", "middle", "ring")
    }
    colors = model.skin_rgba.copy()
    panel = np.flatnonzero(model.geom_dataid == model.mesh("plate").id)
    if fast:
        first = (
            np.flatnonzero(a["lift"] > 0)[0]
            if overlap
            else np.flatnonzero(a["phase"] == ("index" if alternate else "outer"))[0]
        )
        cover = (first // stride + 4) * stride - 1

    def shot(k, renderer):
        d.qpos[:] = a["qpos"][k]
        mj.mj_kinematics(physics, d)
        wrist = d.body("r_wrist")
        rot = (
            Rotation.from_matrix(wrist.xmat.reshape(3, 3))
            * Rotation.from_quat([0, 0, 8.1995e-6, 1]).inv()
        )
        data.mocap_pos[0] = wrist.xpos - rot.apply([0.003, 0.00025016, -0.0285])
        data.mocap_quat[0] = np.roll(rot.as_quat(), 1)
        phase = a["phase"][k]
        lifting = overlap and a["lift"][k] > 0
        moving = single and phase in nail_ids
        if single:
            data.mocap_pos[1] = d.body("shield").xpos
            model.skin_rgba[:] = colors
            if moving:
                model.skin_rgba[nail_ids[phase]] = [1, 0.42, 0.03, 1]
        if fast:
            model.skin_rgba[:] = colors
            active = {
                "outer": ["index", "ring"],
                "middle": ["middle"],
                "index": ["index"],
                "pair": ["middle", "ring"],
            }.get(phase, [])
            for name in active:
                model.skin_rgba[nail_ids[name]] = [1, 0.38, 0.03, 1]
            moving = bool(active) or phase in ("ready", "hold", "align")
        data.qpos[:] = d.qpos[2:22]
        data.mocap_pos[1 + int(single), 1:] = a["knife"][k] * 0.001
        end = None if free else -1
        data.mocap_pos[2 + int(single) : end] = slices["poses"][k, :, :3]
        data.mocap_quat[2 + int(single) : end] = slices["poses"][k, :, 3:]
        for n, i in caps:
            model.geom_rgba[i, 3] = float(k >= slices["events"][n - 1])
        mj.mj_forward(model, data)

        wide = views.OVERVIEW.shoot(renderer, model, data)
        beauty = free and phase == "approach"
        if view_pack:
            detail_camera, visible = views.detail_camera(phase)
            beauty = detail_camera is views.PEEL
            moving = not visible
        if beauty:
            side = views.PEEL.shoot(renderer, model, data)
        elif moving:
            if fast:
                model.geom_rgba[panel, 3] = 0
            else:
                data.mocap_pos[1, 2] += 1
                mj.mj_forward(model, data)
            side = views.SWAP.shoot(renderer, model, data)
            if fast:
                model.geom_rgba[panel, 3] = 1
        else:
            side = views.CONTACT.shoot(renderer, model, data)
        detail = side
        side = side.resize((592, 444), Image.Resampling.LANCZOS)
        im = Image.new("RGB", (1600, 900), "#101c2b")
        im.paste(wide, (16, 96))
        im.paste(side, (992, 96))
        dr = ImageDraw.Draw(im)

        def label(x, y, txt, size=24, fill="#edf3fc", bold=False):
            dr.text((x, y), txt, font=font(size, bold), fill=fill, anchor="lm")

        mint = "#5ce1cf"
        gray = "#acbed2"
        title = "提刀换指" if overlap else "快速倒手" if fast else "一指一刀" if single else "土豆五连切"
        if free:
            title = "土豆切片"
        if regulated:
            title = "动态调力"
        label(25, 46, title, 37, bold=True)
        label(
            258,
            49,
            (
                f"每刀 {pitch:.1f} mm    /    两指支撑    /    护板随腕后退"
                if single
                else (
                    (
                        "B    食指先退   /   中指和无名指跟进"
                        if alternate
                        else (
                            "A    食指与无名指齐退   /   中指跟进"
                            if overlap
                            else "食指与无名指齐退   /   中指跟进   /   贴板下刀"
                        )
                    )
                    if fast
                    else "左手持刀   /   右手交替支撑   /   中指护板引导"
                )
            ),
            26,
            gray,
        )
        action = PHASES[phase]
        if lifting:
            action = "提刀＋" + ("食指退" if alternate else "两指退")
        label(1000, 48, f"第 {a['round'][k]+1} 刀    {action}", 26, "#ffc675" if lifting else mint, True)
        if overlap:
            label(756, 48, f"重叠 {overlap} ms", 24, "#ffc675" if lifting else gray, True)
        label(1390, 48, f"{(k+1)*STEP:05.2f} s   1×", 26)
        current = views.PEEL.name if beauty else "换指 · 隐藏护板" if moving else views.CONTACT.name
        for x, txt in [
            (30, views.OVERVIEW.name if view_pack else "提刀与换指同步进行" if lifting else "双手协同"),
            (
                1006,
                (
                    views.DETAIL + " / " + current
                    if view_pack
                    else (
                        "表皮近景"
                        if beauty
                        else "橙色指甲换位  ·  隐藏护板" if moving else "刀与护板  ·  侧视"
                    )
                ),
            ),
        ]:
            dr.rounded_rectangle((x, 110, x + len(txt) * 23 + 24, 153), 8, fill="#162639")
            label(x + 12, 130, txt, 21)
        if free and not beauty:
            seen = 0
            for j in range(k - 3, k + 1):
                ids = SUPPORT.get(a["phase"][j], [0, 1, 2])
                if a["phase"][j] != "approach" and a["force"][j][:, ids].min() < 0.08:
                    seen += 1
            if seen:
                dr.rounded_rectangle((1410, 110, 1570, 153), 8, fill="#42231b")
                label(1424, 130, "支撑低于阈值", 21, "#ffb87d", True)
        if lifting:
            dr.rectangle((16, 96, 975, 815), outline="#ffc675", width=4)
        label(1002, 577, "接触力  /  N" if regulated else "模拟接触力", 25, bold=True)
        label(
            1315 if regulated else 1240,
            577,
            "调力偏置  /  mm" if regulated else "5 ms 均值    /    N",
            21,
            gray,
        )
        for i, (name, value) in enumerate(
            zip(["食指", "中指", "无名指", "刀与护板"], a["force"][k].mean(0))
        ):
            y = 634 + i * 51
            label(1002, y, name, 23)
            if regulated:
                dr.rounded_rectangle((1110, y - 6, 1225, y + 6), 5, fill="#2a3e55")
                if value > 0.001:
                    dr.rounded_rectangle(
                        (1110, y - 6, 1110 + min(115, max(3, 100 * value)), y + 6),
                        5,
                        fill=mint if i < 3 else "#ffc675",
                    )
                label(1240, y, f"{value:.2f}", 21)
                if i < 3:
                    adj = a["regulator"][k, 3 + i]
                    dr.rectangle((1320, y - 5, 1470, y + 5), fill="#2a3e55")
                    dr.rectangle((1380, y - 10, 1382, y + 10), fill=gray)
                    x1, x2 = sorted((1381, 1381 + round(30 * adj)))
                    dr.rectangle((x1, y - 5, x2, y + 5), fill="#ffc675" if adj >= 0 else "#91b7f7")
                    label(1484, y, f"{adj:+.2f}", 21)
                else:
                    label(1320, y, "正值下压，负值回收", 20, gray)
                continue
            dr.rounded_rectangle((1135, y - 7, 1458, y + 7), 6, fill="#2a3e55")
            if value > 0.001:
                dr.rounded_rectangle(
                    (1135, y - 7, 1135 + max(3, min(323, 210 * value)), y + 7),
                    6,
                    fill=mint if i < 3 else "#ffc675",
                )
            label(1485, y, f"{value:.2f}", 23)
        if free:
            dx, dy = motion["xy"][k]
            if regulated:
                x, y = report["start_xy_mm"]
                mode = "诊断" if report["audit"] else "严格检查"
                label(
                    24,
                    854,
                    f"MuJoCo   /   {mode}     ·    初始偏移 ({x:+g}, {y:+g}) mm    ·    偏航调整 {report['start_yaw']:+g}°",
                    23,
                    gray,
                )
            else:
                label(24, 854, "MuJoCo  /  自由刚体    ·    五刀诊断    ·    低支撑帧继续回放", 23, gray)
            label(
                901,
                854,
                f"滑移  {np.hypot(dx,dy):.3f} mm     偏航  {motion['yaw'][k]:+.2f}°     倾斜  {motion['tilt'][k]:.2f}°",
                23,
            )
        else:
            label(
                24,
                854,
                (
                    "MuJoCo   /   余料固定，切片单独模拟落下     ·     随腕支架为示意，青色护板参与碰撞"
                    if single
                    else "MuJoCo   /   离线仿真     ·     余料固定，切片单独模拟落下     ·     青色为改型 G72 护板"
                ),
                23,
                gray,
            )
            label(1002, 854, f"刃高  {a['knife'][k,1]:5.1f} mm      目标刀距  {pitch:.1f} mm", 23)
        if view_pack:
            frames = views.compose(
                wide,
                detail,
                views.TOP.shoot(renderer, model, data),
                views.PROFILE.shoot(renderer, model, data),
                current=current,
                action=action,
                seconds=(k + 1) * STEP,
                cut=a["round"][k] + 1,
                force=a["force"][k].mean(0),
                edge=a["knife"][k, 1],
                events=slices["events"],
                knife=a["knife"],
                k=k,
                font=font,
            )
            frames["dual"] = im
            return frames
        return im

    with mj.Renderer(model, 720, 960) as renderer:
        if view_pack:
            if preview:
                for k in [cover, slices["events"][2], len(a["phase"]) - 1]:
                    for name, im in shot(k, renderer).items():
                        im.save(out / f"{name}-{k}.jpg", quality=94)
            else:
                views.write_pack(
                    out,
                    range(stride - 1, len(a["phase"]), stride),
                    lambda k: shot(k, renderer),
                    round(1 / (STEP * stride)),
                    cover,
                )
                views.write_index(src, out, a, slices["events"], stride, STEP)
            return
        if preview:
            for k in (
                (20, 260, cover, cover + 44, cover + 160, len(a["phase"]) - 1)
                if free
                else (
                    (cover, cover + 44, cover + 160, len(a["phase"]) - 1)
                    if fast
                    else (335, 767, 1199, 1455, 2399) if single else (367, 545, 970, 2935)
                )
            ):
                shot(k, renderer).save(out / f"view{k}.jpg", quality=93)
            return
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
            "1600x900",
            "-r",
            str(round(1 / (STEP * stride))),
            "-i",
            "-",
            "-an",
            "-c:v",
            "libx264",
            "-threads",
            "4",
            "-preset",
            "fast",
            "-crf",
            "16",
            "-pix_fmt",
            "yuv420p",
            "-movflags",
            "+faststart",
            str(out / "potato-5.mp4"),
        ]
        with subprocess.Popen(cmd, stdin=subprocess.PIPE) as proc:
            for k in range(stride - 1, len(a["phase"]), stride):
                frame = shot(k, renderer)
                proc.stdin.write(frame.tobytes())
                if k == (cover if fast else 1199 if single else 991):
                    frame.save(out / "preview.jpg", quality=95)
            proc.stdin.close()
            if proc.wait():
                raise RuntimeError("ffmpeg")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("src", type=Path)
    parser.add_argument("out", type=Path)
    parser.add_argument("--preview", action="store_true")
    parser.add_argument(
        "--view-pack",
        action="store_true",
        help="Write named dual, dynamic triple and fixed triple B layouts",
    )
    args = parser.parse_args()
    render(args.src, args.out, args.preview, view_pack=args.view_pack)
