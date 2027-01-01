"""Spherical albedo in the uncut material frame. Rendering only."""

import io
import json
from xml.etree import ElementTree as ET
import numpy as np
from PIL import Image
from scipy.spatial import cKDTree
from scipy.ndimage import gaussian_filter
from .potato_cut import POTATO, stock


def radial(v):
    delta = v - [0, 0, 0.027]
    return delta / np.maximum(np.linalg.norm(delta, axis=1, keepdims=True), 1e-9)


def smoother():
    """Fit a continuous, low-pass radius to the original skin in material coordinates."""
    from scipy.ndimage import map_coordinates

    v = stock().vertices
    base = [0, 0, 0.027]
    tree = cKDTree(radial(v))
    r = np.linalg.norm(v - base, axis=1)
    width = 1024
    lon = np.arange(width) * 2 * np.pi / width - np.pi
    lat = np.linspace(-np.pi / 2, np.pi / 2, width // 2 + 1)
    xyz = np.stack(
        [
            np.outer(np.cos(lat), np.cos(lon)),
            np.outer(np.cos(lat), np.sin(lon)),
            np.outer(np.sin(lat), np.ones_like(lon)),
        ],
        axis=-1,
    )
    _, k = tree.query(xyz)
    radius = gaussian_filter(r[k], sigma=12, mode=("reflect", "wrap"))
    # Collapse polar rows to a single radius to avoid a seam at the top.
    a = np.minimum(1, np.cos(lat) * 5)[:, None]
    radius = a * radius + (1 - a) * radius.mean(1, keepdims=True)
    radius = np.pad(radius, ((0, 0), (4, 4)), mode="wrap")

    def smooth(vertices):
        q = radial(vertices)
        x = 4 + width * (0.5 + np.arctan2(q[:, 1], q[:, 0]) / (2 * np.pi))
        y = width / 2 * (0.5 + np.arcsin(q[:, 2]) / np.pi)
        target = map_coordinates(radius, [y, x], order=3, mode="nearest")
        dr = target - np.linalg.norm(vertices - base, axis=1)
        weight = np.clip(vertices[:, 2] / 0.008, 0, 1)
        return vertices + q * (weight * np.clip(dr, -0.0014, 0.0014))[:, None]

    return smooth


def albedo(width=1536, smooth=False):
    # Read normalized COLOR_0 directly. Trimesh drops it on this PBR asset.
    raw = POTATO.read_bytes()
    size = int.from_bytes(raw[12:16], "little")
    spec = json.loads(raw[20 : 20 + size])
    attr = spec["meshes"][0]["primitives"][0]["attributes"]
    acc = spec["accessors"][attr["COLOR_0"]]
    view = spec["bufferViews"][acc["bufferView"]]
    if acc["componentType"] != 5121 or acc["type"] != "VEC4" or "byteStride" in view:
        raise ValueError("Unexpected colour packing")
    rgb = (
        np.frombuffer(
            raw, np.uint8, 4 * acc["count"], 28 + size + view["byteOffset"] + acc.get("byteOffset", 0)
        )
        .reshape(-1, 4)[:, :3]
        .astype(float)
    )
    tree = cKDTree(radial(stock().vertices))
    dy = width // 2
    x = (np.arange(width) + 0.5) / width * 2 * np.pi - np.pi
    y = np.pi * (0.5 - (np.arange(dy) + 0.5) / dy)
    blocks = []
    for lat in np.array_split(y, 24):
        xyz = np.stack(
            [
                np.outer(np.cos(lat), np.cos(x)),
                np.outer(np.cos(lat), np.sin(x)),
                np.outer(np.sin(lat), np.ones_like(x)),
            ],
            axis=-1,
        )
        dist, ids = tree.query(xyz, k=5)
        w = (0.0001 + dist) ** -1.6
        blocks.append((w[:, :, :, None] * rgb[ids]).sum(2) / w.sum(2)[:, :, None])
    tex = np.vstack(blocks)
    # Keep the scan's eyes and mottling, with warm, matte russet skin.
    tone = (tex - [118, 82, 21]) @ [0.52, 0.52, 0.20]
    rng = np.random.default_rng(72)
    grain = rng.normal(0, 1, (dy, width))
    dots = (rng.random(grain.shape) < 0.005).astype(float)
    flecks = gaussian_filter(dots, 1.05, mode="wrap")
    detail = 3 * grain + 16 * gaussian_filter(grain, 1.2, mode="wrap") - 275 * flecks
    c = [176, 129, 73] + (tone * 1.04 + detail)[:, :, None] * [1, 0.89, 0.61]
    c[tex[:, :, 0] > 165] = [222, 187, 105]
    if smooth:
        # Washed golden peel: small local colour variation and a few soft eyes.
        gentle = gaussian_filter(tone, 3.4, mode=("reflect", "wrap"))
        value = 0.43 * gentle + 0.16 * tone + 0.12 * detail
        c = [187, 147, 91] + value[:, :, None] * [1, 0.95, 0.72]
        c[tex[:, :, 0] > 165] = [222, 187, 105]
    buf = io.BytesIO()
    Image.fromarray(np.clip(c, 18, 239).astype(np.uint8)).save(buf, format="PNG")
    return buf.getvalue()


def surface_obj(v, f):
    q = radial(v)
    u = np.arctan2(q[:, 1], q[:, 0]) / (2 * np.pi) + 0.5
    t = np.arcsin(q[:, 2]) / np.pi + 0.5
    # Duplicate UVs only at the back seam. Every slice keeps its original mapping.
    uv = f.copy()
    uv[(np.ptp(u[f], axis=1) > 0.5)[:, None] & (u[f] < 0.5)] += len(v)
    out = io.StringIO()
    np.savetxt(out, v, fmt="v %.9f %.9f %.9f")
    np.savetxt(out, np.column_stack([np.r_[u, u + 1], np.r_[t, t]]), fmt="vt %.7f %.7f")
    np.savetxt(out, np.stack((f, uv), -1).reshape(-1, 6) + 1, fmt="f %d/%d %d/%d %d/%d")
    return out.getvalue().encode()


def materials(asset, smooth=False):
    ET.SubElement(asset, "texture", name="peel", type="2d", file="peel.png")
    ET.SubElement(
        asset,
        "material",
        name="skin",
        texture="peel",
        specular=".16" if smooth else ".035",
        shininess=".22" if smooth else ".12",
    )
    ET.SubElement(asset, "material", name="flesh", rgba=".94 .79 .50 1", specular=".04", shininess=".18")
    return {"peel.png": albedo(smooth=smooth)}


def compare(out, washed=False):
    """Material A/B render with identical geometry, lights, pose and camera."""
    import mujoco as mj
    from PIL import ImageDraw
    from .potato_cut_video import font

    food = stock()
    root = ET.fromstring(
        """<mujoco>
    <visual><global offwidth="960" offheight="720" fovy="30"/>
    <quality offsamples="4" shadowsize="2048"/>
    <headlight ambient=".52 .52 .55" diffuse=".30 .30 .29" specular=".14 .14 .14"/></visual>
    <statistic extent=".3"/><asset/><worldbody>
    <light pos="-.25 -.24 .55" dir=".25 .24 -.55" diffuse=".65 .61 .54" directional="true"/>
    <light pos=".4 .4 .4" dir="-.4 -.4 -.4" diffuse=".22 .25 .32" castshadow="false"/>
    <geom type="plane" size="0 0 .01" rgba=".55 .52 .46 1"/>
    <geom name="tuber" type="mesh" mesh="potato" material="skin"/>
    </worldbody></mujoco>"""
    )
    asset = root.find("asset")
    files = materials(asset)
    files["food.obj"] = surface_obj(food.vertices, food.triangles)
    ET.SubElement(asset, "mesh", name="potato", file="food.obj", maxhullvert="900")
    if washed:
        files["clean.png"] = albedo(smooth=True)
        files["clean.obj"] = surface_obj(smoother()(food.vertices), food.triangles)
        ET.SubElement(asset, "texture", name="clean", type="2d", file="clean.png")
        ET.SubElement(asset, "material", name="clean", texture="clean", specular=".16", shininess=".22")
        ET.SubElement(
            asset, "mesh", name="clean", file="clean.obj", maxhullvert="900", smoothnormal="true"
        )
        ET.SubElement(
            root.find("worldbody"), "geom", name="clean", type="mesh", mesh="clean", material="clean"
        )
    m = mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"), assets=files)
    d = mj.MjData(m)
    mj.mj_forward(m, d)
    camera = mj.MjvCamera()
    mj.mjv_defaultFreeCamera(m, camera)
    camera.azimuth = 131
    camera.elevation = -24
    camera.distance = 0.183
    camera.lookat[:] = [0, 0, 0.027]
    im = Image.new("RGB", (1632, 696), "#101c2b")
    dr = ImageDraw.Draw(im)
    with mj.Renderer(m, 720, 960) as renderer:
        for i, label in [(1, "新版   /   原模型色斑与细纹"), (0, "原版   /   纯色表皮")]:
            if washed:
                label = ("上一版   /   粗糙表皮", "新版   /   光滑薄皮")[i]
                m.geom("tuber").rgba[3] = 1 - i
                m.geom("clean").rgba[3] = i
            elif i == 0:
                m.geom("tuber").matid[0] = -1
                m.geom("tuber").rgba[:] = [0.69, 0.42, 0.17, 1]
            renderer.update_scene(d, camera=camera)
            shot = Image.fromarray(renderer.render()).resize((792, 594), Image.Resampling.LANCZOS)
            x = 16 + 808 * i
            im.paste(shot, (x, 84))
            dr.text(
                (x + 10, 40), label, font=font(28, True), fill="#5ce1cf" if i else "#edf3fc", anchor="lm"
            )
    im.save(out, quality=95)


if __name__ == "__main__":
    import sys

    compare(sys.argv[1], "--smooth" in sys.argv)
