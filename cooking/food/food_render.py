"""Repeat the measured central MCUT split and illustrate its recorded blade stroke in 3D."""

import ctypes
import hashlib
import json
import struct

import mujoco as mj
import numpy as np
from OpenGL import GL as gl
from OpenGL.GL.shaders import compileProgram, compileShader
from PIL import Image, ImageDraw

from ..cutting.geometry import MCut, Mesh, closed, cutter_quad, mass_properties
from .catalog import MESH_ROOT, load_mesh
from .film import BG, FPS, GOLD, MINT, MUTED, PANEL, WHITE, H, W, header, label

WIDTH, HEIGHT = 1100, 730
SHADOW = 2048
VERT = """#version 330
layout(location=0) in vec3 position;
layout(location=1) in vec3 normal;
layout(location=2) in vec3 color;
layout(location=3) in float material;
uniform mat4 pose,cam,light;
uniform int pass;
out vec3 P,N,C,Q;
flat out int M;
void main(){
    vec4 v=pose*vec4(position,1);
    P=v.xyz; N=mat3(pose)*normal; C=color; M=int(material);
    vec4 s=light*v;
    Q=s.xyz*.5+.5;
    gl_Position=pass==1?s:cam*v;
}"""
FRAG = """#version 330
in vec3 P,N,C,Q;
flat in int M;
out vec4 frag;
uniform sampler2DShadow depthTex;
uniform vec3 viewer,sun;
uniform int pass;
float rand(vec2 p){return fract(sin(dot(p,vec2(23.14,88.153)))*4785.545);}
float noise(vec2 p){
    vec2 b=floor(p), f=fract(p); f=f*f*(3.-2.*f);
    return mix(mix(rand(b),rand(b+vec2(1,0)),f.x),mix(rand(b+vec2(0,1)),rand(b+vec2(1)),f.x),f.y);
}
void main(){
    if(pass==1){frag=vec4(1);return;}
    vec3 n=normalize(N);
    float ndl=max(0.,dot(n,sun));
    float occl=0.;
    for(int i=0;i<16;i++){
        float a=float(i)*2.4;
        vec2 uv=Q.xy+vec2(cos(a),sin(a))*sqrt(float(i))*.00056;
        occl+=texture(depthTex,vec3(uv,Q.z-.00035-.00042*(1.-ndl)));
    }
    occl/=16.;
    vec3 c=C;
    float grain=noise(P.xy*.8+P.z*.6);
    if(M==1){
        vec2 p=P.xy;
        p.y+=1.9*sin(p.x*.019+p.y*.025)+3.*noise(p*vec2(.01,.044));
        float wood=noise(p*vec2(.05,2.))*.075+noise(p*vec2(.012,.3))*.12;
        c*=.89+wood+.035*sin(p.y*.83)+.04*noise(p*vec2(.01,.08));
    }else if(M==2||M==3){
        c*=.93+.13*grain;
    }else if(M==4){
        c*=.74+.23*noise(vec2(P.y*.034,P.z*5.))+.13*cos(P.z*.061);
    }else if(M==5){
        c*=.82+.29*noise(vec2(P.y*.03,P.z*2.));
    }else{
        c*=.97+.06*grain;
    }
    float fres=pow(1.-clamp(dot(viewer,n),0.,1.),3.);
    float spec=pow(max(0.,dot(normalize(viewer+sun),n)),28.);
    vec3 lit=c*(.57+.17*max(0.,n.z)+.38*ndl*occl+.12*occl);
    lit+=vec3(.98,.98,1.)*(fres*.06+spec*.14*occl);
    if(M==4 || M==6) lit=c*(.86+.22*abs(n.x)+.09*sin(.05*(P.z+P.y)))+fres*.15;
    if(M==1) lit*=1.-.13*dot(gl_FragCoord.xy/vec2(2200.,1460.)-.5,gl_FragCoord.xy/vec2(2200.,1460.)-.5);
    frag=vec4(lit,1);
}"""


def basis(direction, center, width, height, depth):
    z = np.asarray(direction, float)
    z /= np.linalg.norm(z)
    x = np.cross([0, 0, 1], z)
    x /= np.linalg.norm(x)
    y = np.cross(z, x)
    view = np.eye(4)
    view[:3, :3] = np.array([2 * x / width, 2 * y / height, -z / depth])
    view[:3, 3] = -view[:3, :3] @ center
    return view, z


def pose(x=0, y=0, z=0, yaw=0):
    c, s = np.cos(yaw), np.sin(yaw)
    return np.array([[c, -s, 0, x], [s, c, 0, y], [0, 0, 1, z], [0, 0, 0, 1]])


class Stage:
    def __init__(self):
        self.program = compileProgram(
            compileShader(VERT, gl.GL_VERTEX_SHADER),
            compileShader(FRAG, gl.GL_FRAGMENT_SHADER),
            validate=False,
        )
        gl.glUseProgram(self.program)
        self.loc = {
            s: gl.glGetUniformLocation(self.program, s)
            for s in ["pose", "cam", "light", "viewer", "sun", "pass", "depthTex"]
        }
        self.depth = gl.glGenTextures(1)
        gl.glBindTexture(gl.GL_TEXTURE_2D, self.depth)
        gl.glTexImage2D(
            gl.GL_TEXTURE_2D,
            0,
            gl.GL_DEPTH_COMPONENT24,
            SHADOW,
            SHADOW,
            0,
            gl.GL_DEPTH_COMPONENT,
            gl.GL_FLOAT,
            None,
        )
        for flag, value in [
            (gl.GL_TEXTURE_MIN_FILTER, gl.GL_LINEAR),
            (gl.GL_TEXTURE_MAG_FILTER, gl.GL_LINEAR),
            (gl.GL_TEXTURE_COMPARE_MODE, gl.GL_COMPARE_REF_TO_TEXTURE),
            (gl.GL_TEXTURE_WRAP_S, gl.GL_CLAMP_TO_EDGE),
            (gl.GL_TEXTURE_WRAP_T, gl.GL_CLAMP_TO_EDGE),
        ]:
            gl.glTexParameteri(gl.GL_TEXTURE_2D, flag, value)
        self.shadow, self.screen = gl.glGenFramebuffers(2)
        gl.glBindFramebuffer(gl.GL_FRAMEBUFFER, self.shadow)
        gl.glFramebufferTexture2D(
            gl.GL_FRAMEBUFFER, gl.GL_DEPTH_ATTACHMENT, gl.GL_TEXTURE_2D, self.depth, 0
        )
        gl.glDrawBuffer(gl.GL_NONE)
        gl.glReadBuffer(gl.GL_NONE)
        assert gl.glCheckFramebufferStatus(gl.GL_FRAMEBUFFER) == gl.GL_FRAMEBUFFER_COMPLETE
        gl.glBindFramebuffer(gl.GL_FRAMEBUFFER, self.screen)
        for fmt, slot in [
            (gl.GL_DEPTH_COMPONENT24, gl.GL_DEPTH_ATTACHMENT),
            (gl.GL_RGB8, gl.GL_COLOR_ATTACHMENT0),
        ]:
            buf = gl.glGenRenderbuffers(1)
            gl.glBindRenderbuffer(gl.GL_RENDERBUFFER, buf)
            gl.glRenderbufferStorage(gl.GL_RENDERBUFFER, fmt, WIDTH * 2, HEIGHT * 2)
            gl.glFramebufferRenderbuffer(gl.GL_FRAMEBUFFER, slot, gl.GL_RENDERBUFFER, buf)
        assert gl.glCheckFramebufferStatus(gl.GL_FRAMEBUFFER) == gl.GL_FRAMEBUFFER_COMPLETE
        gl.glEnable(gl.GL_DEPTH_TEST)
        gl.glUniform1i(self.loc["depthTex"], 0)
        self.vao = gl.glGenVertexArrays(1)
        gl.glBindVertexArray(self.vao)
        for i in range(4):
            gl.glEnableVertexAttribArray(i)
        board = np.array(
            [[-1600, -1600, 0], [1600, -1600, 0], [1600, 1600, 0], [-1600, 1600, 0]], float
        )
        self.board = upload(
            geometry(board, np.array([[0, 1, 2], [0, 2, 3]]), [0.71, 0.515, 0.34], 1)
        )

    def render(self, items, az, el, scale, center):
        a, e = np.radians([az, el])
        cam, v = basis(
            [np.sin(a) * np.cos(e), -np.cos(a) * np.cos(e), np.sin(e)],
            center,
            scale,
            scale * HEIGHT / WIDTH,
            2300,
        )
        light, sun = basis([-0.42, -0.38, 1], center, scale * 1.6, scale * 1.6, 1100)
        for key, mat in [("cam", cam), ("light", light)]:
            gl.glUniformMatrix4fv(self.loc[key], 1, True, mat.astype("f"))
        gl.glUniform3fv(self.loc["viewer"], 1, v.astype("f"))
        gl.glUniform3fv(self.loc["sun"], 1, sun.astype("f"))
        for shadow in (1, 0):
            gl.glBindFramebuffer(gl.GL_FRAMEBUFFER, self.shadow if shadow else self.screen)
            gl.glViewport(0, 0, SHADOW if shadow else WIDTH * 2, SHADOW if shadow else HEIGHT * 2)
            gl.glBindTexture(gl.GL_TEXTURE_2D, 0 if shadow else self.depth)
            gl.glClear(gl.GL_COLOR_BUFFER_BIT | gl.GL_DEPTH_BUFFER_BIT)
            gl.glUniform1i(self.loc["pass"], shadow)
            for (buf, count), transform in items + ([] if shadow else [(self.board, pose())]):
                gl.glUniformMatrix4fv(self.loc["pose"], 1, True, transform.astype("f"))
                gl.glBindBuffer(gl.GL_ARRAY_BUFFER, buf)
                for i in range(4):
                    gl.glVertexAttribPointer(
                        i, 3 if i < 3 else 1, gl.GL_FLOAT, False, 40, ctypes.c_void_p(i * 12)
                    )
                gl.glDrawArrays(gl.GL_TRIANGLES, 0, count)
        pixels = gl.glReadPixels(0, 0, WIDTH * 2, HEIGHT * 2, gl.GL_RGB, gl.GL_UNSIGNED_BYTE)
        return Image.frombytes("RGB", (WIDTH * 2, HEIGHT * 2), pixels, "raw", "RGB", 0, -1).resize(
            (WIDTH, HEIGHT), Image.Resampling.BILINEAR
        )


def upload(data):
    buf = gl.glGenBuffers(1)
    gl.glBindBuffer(gl.GL_ARRAY_BUFFER, buf)
    data = np.ascontiguousarray(data, np.float32)
    gl.glBufferData(gl.GL_ARRAY_BUFFER, data.nbytes, data, gl.GL_STATIC_DRAW)
    return buf, len(data)


def geometry(v, f, color, mat, normals=None):
    if normals is None:
        normals = np.zeros_like(v, dtype=float)
        a, b, c = v[f].transpose(1, 0, 2)
        cross = np.cross(b - a, c - a)
        for col in f.T:
            np.add.at(normals, col, cross)
        normals /= np.maximum(1e-10, np.linalg.norm(normals, axis=1, keepdims=True))
    return np.column_stack([v, normals, np.broadcast_to(color, v.shape), np.full(len(v), mat)])[
        f.ravel()
    ]


def cleaver():
    b = (MESH_ROOT / "cleaver/cleaver.glb").read_bytes()
    length = struct.unpack_from("<I", b, 12)[0]
    gltf = json.loads(b[20 : 20 + length])

    def field(i):
        a = gltf["accessors"][i]
        buf = gltf["bufferViews"][a["bufferView"]]
        offset = 28 + length + buf.get("byteOffset", 0) + a.get("byteOffset", 0)
        return np.frombuffer(
            b,
            {5126: "<f4", 5123: "<u2", 5125: "<u4"}[a["componentType"]],
            count=a["count"] * (3 if a["type"] == "VEC3" else 1),
            offset=offset,
        )

    pieces = []
    colors = [
        [0.76, 0.82, 0.86],
        [0.94, 0.96, 0.97],
        [0.59, 0.61, 0.64],
        [0.58, 0.28, 0.11],
        [0.86, 0.84, 0.7],
        [0.3, 0.3, 0.32],
        [0.15, 0.1, 0.08],
    ]
    for p in gltf["meshes"][0]["primitives"]:
        v = field(p["attributes"]["POSITION"]).reshape(-1, 3) * 1000
        # Handle away from the camera, cutting edge at Z=0.
        xyz = v[:, [2, 0, 1]] * [-1, -1, 1] + [0, 194, 84.5]
        normals = field(p["attributes"]["NORMAL"]).reshape(-1, 3)[:, [2, 0, 1]] * [-1, -1, 1]
        i = p["material"]
        pieces.append(
            geometry(
                xyz,
                field(p["indices"]).reshape(-1, 3),
                colors[i],
                [4, 6, 4, 5, 6, 4, 5][i],
                normals,
            )
        )
    return upload(np.vstack(pieces))


FLESH = [
    [255, 222, 129],
    [205, 228, 133],
    [235, 190, 115],
    [255, 238, 182],
    [255, 120, 86],
    [255, 229, 115],
    [174, 210, 93],
    [190, 235, 136],
    [190, 235, 136],
]


def split_food(row, cut, idx, cutter):
    name = row["name"]
    m = load_mesh(name)
    v = m.vertices * np.array(row["scale_xyz"])
    assert hashlib.sha256(v.tobytes() + m.triangles.tobytes()).hexdigest() == row["mesh_sha256"]
    axis = "XY".index(cut["axis"])
    offset = cut["offset_mm"]
    patch = cutter_quad(np.eye(3)[axis], offset / 1000, -0.1, 0.4, 0.4) * 1000
    stock = Mesh(v * 1000, m.triangles, m.materials)
    parts, _ = cutter.cut(stock, patch)
    assert len(parts) == cut["pieces"] and all(closed(p) for p in parts)
    assert (
        abs(sum(mass_properties(p)["volume"] for p in parts) / mass_properties(stock)["volume"] - 1)
        < 1e-6
    )
    if name == "potato":
        colors = np.tile([220, 155, 70], (len(v), 1))
    else:
        b = (MESH_ROOT / name / (name + "_m.ply")).read_bytes().partition(b"end_header\n")[2]
        colors = np.frombuffer(b, "u1", count=len(v) * 16).reshape(-1, 16)[:, 12:15]
    lookup = {tuple(pt): i for i, pt in enumerate(stock.vertices.round(6))}
    lo = stock.vertices.min(0)
    hi = stock.vertices.max(0)
    origin = (lo + hi) / 2
    origin[2] = lo[2]

    def build(mesh):
        coords = (mesh.vertices - origin)[:, [axis, 1 - axis, 2]] * [1, 1 - 2 * axis, 1]
        indices = np.array([lookup.get(tuple(point), -1) for point in mesh.vertices.round(6)])
        for i in np.flatnonzero(indices < 0):
            indices[i] = np.argmin(np.sum((stock.vertices - mesh.vertices[i]) ** 2, axis=1))
        face = mesh.materials != 0
        data = geometry(coords, mesh.triangles[~face], colors[indices] / 255.0, 0)
        if face.any():
            cap = geometry(coords, mesh.triangles[face], np.array(FLESH[idx]) / 255.0, 2)
            data = np.vstack([data, cap])
        return upload(data), coords

    whole, v = build(stock)
    chunks = [build(m) for m in parts]
    cutpoints = np.vstack([x[np.abs(x[:, 0]) < 0.001] for _, x in chunks])
    return whole, chunks, v, cutpoints


def smooth(t):
    s = min(1, max(0, t))
    return s * s * (3 - 2 * s)


def food_frames(folder, preview):
    report = json.loads((folder / "report.json").read_text())
    context = mj.GLContext(WIDTH * 2, HEIGHT * 2)
    context.make_current()
    try:
        stage = Stage()
        knife = cleaver()
        cutter = MCut()
        for idx, row in enumerate(report["results"]):
            cut = next(c for c in row["cuts"] if c["fraction"] == 0.5)
            whole, chunks, v, section = split_food(row, cut, idx, cutter)
            length, width, height = np.ptp(v, axis=0)
            front, back = section[:, 1].min(), section[:, 1].max()
            top = section[:, 2].max()
            long = idx >= 7
            camera_height = height * 0.54 + max(height, width, length) * 0.061
            elev = 59 if long else 38 if idx != 2 else 46
            start = max(length * 1.39, width * 1.93, (height + 0.38 * width) * 2.12)
            end = (
                max((length + 0.88 * width) * 1.32, (height + 0.46 * width) * 2.04)
                if not long
                else start * 1.10
            )
            base = header(
                f"{idx + 1:02}   /   09      {row['material']['label']}",
                "中心试切    ·    进刀速度 50 mm/s    ·    各段等时展示，分块移开为示意",
                "食材物理   V1     /     独立试切",
            )
            g = ImageDraw.Draw(base)
            g.rectangle((WIDTH + 4, 80, W, 809), PANEL)
            label(g, 1140, 135, "下刀阻力", 32, WHITE, True)
            label(g, 1564, 136, "仿真值  /  N", 22, MUTED, False, "rm")
            trace = np.array(cut["trace"])
            peak = cut["peak_n"]
            points = np.column_stack(
                [1146 + 408 * trace[:, 0] / trace[-1, 0], 402 - 175 * trace[:, 1] / peak]
            )
            for y in [227, 315, 402]:
                g.line((1146, y, 1554, y), "#304953", 2)
            label(g, 1144, 202, f"{peak:.3f}", 22, GOLD)
            label(g, 1146, 432, "0", 20, MUTED)
            label(g, 1554, 432, f"{trace[-1, 0]:.1f} mm", 20, MUTED, False, "rm")
            g.line([tuple(p) for p in points], fill="#43616b", width=3)
            for j, (key, value) in enumerate(
                [
                    ("峰值阻力", f"{peak:.3f} N"),
                    ("仿真切割用时", f"{cut['duration_s']:.2f} s"),
                    ("切面面积", f"{cut['area_mm2']:.0f} mm²"),
                ]
            ):
                y = 506 + j * 65
                label(g, 1140, y, key, 25, MUTED)
                label(g, 1564, y, value, 28, WHITE, True, "rm")
            g.line((1140, 687, 1564, 687), "#38505b", 2)
            label(g, 1140, 749, "分块结果", 27, WHITE, True)
            label(g, W - 34, 854, "材料参数尚未实测标定", 23, MUTED, False, "rm")
            last_image = None
            for k in [2, 49, 113] if preview else range(FPS * 5):
                t = k / FPS
                progress = min(1, max(0, (t - 0.88) / 2))
                opening = smooth((t - 2.88) / 1.38)
                rise = smooth((t - 2.88) / 0.95)
                edge = (
                    top
                    - trace[-1, 0] * progress
                    + (0.71 if idx in (2, 3) else 0.49) * start * (1 - smooth(t / 0.88))
                    + rise * (height + start * (1.45 if idx in (2, 3) else 1.04))
                )
                items = [(whole, pose())]
                if progress >= 1:
                    items = []
                    for mesh, coords in chunks:
                        sign = 1 if coords[:, 0].mean() > 0 else -1
                        angle = 0 if long else np.radians(35)
                        gap = 0.064 * length if long else 0.41 * width + 0.025 * length
                        items.append(
                            (mesh, pose(x=sign * gap * opening, yaw=sign * angle * opening))
                        )
                if rise < 1:
                    items.append((knife, pose(y=(front + back) / 2, z=edge)))
                if last_image is None or t < 4.31 or preview:
                    last_image = stage.render(
                        items,
                        (14 if idx in (2, 3) else 26) * (1 - opening) + 3 * opening,
                        elev - opening * (0 if long else 13),
                        start + (end - start) * opening,
                        [0, 0, camera_height * (1 - 0.28 * opening)],
                    )
                frame = base.copy()
                frame.paste(last_image, (0, 80))
                g = ImageDraw.Draw(frame)
                title = "对准切面" if t < 0.88 else "下刀" if t < 2.88 else "分块展示"
                g.rounded_rectangle((24, 104, 186, 163), 9, fill=BG)
                label(g, 105, 132, title, 26, MINT, True, "mm")
                j = round(progress * (len(points) - 1))
                if j:
                    g.line([tuple(p) for p in points[: j + 1]], MINT, 5)
                x, y = points[j]
                g.ellipse((x - 7, y - 7, x + 7, y + 7), fill=GOLD)
                label(
                    g,
                    1564,
                    748,
                    f"{len(chunks)} 块" if progress == 1 else "—",
                    37,
                    GOLD,
                    True,
                    "rm",
                )
                g.rectangle((0, H - 6, W * (k + 1) / (5 * FPS), H), fill=MINT)
                yield frame
            bufs = [whole[0]] + [b[0] for b, _ in chunks]
            gl.glDeleteBuffers(len(bufs), bufs)
    finally:
        context.free()
