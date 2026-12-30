"""Fit a reusable, skinned Wuji right glove. No device I/O."""

import argparse
import copy
import io
import json
from pathlib import Path
from xml.etree import ElementTree as ET

import cv2 as cv
import mujoco as mj
import numpy as np
from PIL import Image
from scipy import ndimage, sparse
from scipy.spatial import cKDTree

from cooking.fastcut.retarget import NativeHand
from cooking.glove_visuals import write_skin
from cooking.real.wuji_mount import FLANGE_FROM_HAND
from cooking.sponge.tabletop_video import apply_glove_mesh


def build(directory):
    out = directory.resolve()
    out.mkdir(exist_ok=True, parents=True)
    src = out.parent / "wuji2_real2sim_v3_01"
    real = out.parent / "real2sim_tabletop_v2"
    walk = out.parent / "omi_v3_sponge_01/level"
    touch = json.loads((src / "fit.json").read_text())["touch"]
    G = np.array(touch["tcp_rot"]) @ FLANGE_FROM_HAND
    cams = json.loads((real / "metrics.json").read_text())["cameras"]
    data = {}
    hand = NativeHand(True, data)
    k = hand.key + "_"
    bones = data[k + "bones"]
    bind = data[k + "bind"]
    rest = hand.d.qpos.copy()

    def transform(q):
        hand.d.qpos[:] = q
        mj.mj_forward(hand.m, hand.d)
        cur = hand.pose(np.eye(3), np.zeros(3))
        R = cur[:, :, :3] @ bind[:, :, :3].transpose(0, 2, 1)
        return R, 1000 * (cur[:, :, 3] - np.einsum("bij,bj->bi", R, bind[:, :, 3]))

    def deform(x, w, t):
        R, b = t
        A = (w @ R.reshape(16, 9)).reshape(-1, 3, 3)
        return np.einsum("nij,nj->ni", A, x) + w @ b, A

    def read(name):
        p = k + "Wuji2_" + name + "_"
        x = data[p + "v"].astype(float) * 1000
        w = np.zeros((len(x), 16), np.float32)
        np.put_along_axis(w, data[p + "ids"], data[p + "weights"], axis=1)
        return x, w, data[p + "f"].reshape(-1, 3), data.get(p + "uv", np.empty((0, 2)))

    def diffuse(P, values, n):
        for _ in range(n):
            values = P @ values
        return values

    def smooth(v):
        a = np.clip(v, 0, 1)
        return a * a * (3 - 2 * a)

    def limit(v, maxlen):
        return (
            v
            * np.minimum(1, maxlen / np.maximum(np.linalg.norm(v, axis=1), 1e-8))[
                :, None
            ]
        )

    def offsets(v):
        # Match only observed external boundaries. No nearest-palm shortcut across fingers.
        samples = []
        shifts = []
        world = v @ G.T + touch["tcp_mm"]
        for i, (l, t, r, b) in enumerate(
            [
                (529, 144, 665, 249),
                (490, 172, 624, 310),
                (602, 12, 946, 368),
                (501, 67, 850, 420),
            ],
            1,
        ):
            c = cams["Cam" + str(i)]
            C = np.array(c["camera_to_world"])
            K = np.array(c["pinhole"])
            xyz = (world - 1000 * np.array(c["center_m"])) @ C
            uv = xyz[:, :2] / xyz[:, 2:] * K[0, 0] + K[:2, 2] - [l, t]
            frame = np.zeros((b - t, r - l), np.uint8)
            xy = np.rint(uv).astype(int)
            x, y = xy[((xy >= 0) & (xy < [r - l, b - t])).all(1)].T
            frame[y, x] = 1
            frame = cv.morphologyEx(frame, cv.MORPH_CLOSE, np.ones((5, 5), np.uint8))
            photo = cv.imread(str(real / f"Cam{i}_real.jpg"), 0)[t:b, l:r]

            def outline(mask):
                pts = max(
                    cv.findContours(mask, cv.RETR_EXTERNAL, cv.CHAIN_APPROX_NONE)[0],
                    key=cv.contourArea,
                )[:, 0]
                return pts[((pts > 2) & (pts < np.array(mask.shape[::-1]) - 4)).all(1)]

            sim = outline(frame)
            obs = outline(np.uint8(photo < 70))
            ids = cKDTree(uv).query(sim)[1]
            _dis, j = cKDTree(obs).query(sim)
            delta = (obs[j] - uv[ids]) * xyz[ids, 2:] / K[0, 0]
            ok = (np.linalg.norm(delta, axis=1) < 11) & (sim[:, 0] < r - l - 10)
            samples.extend(v[ids[ok]])
            shifts.extend(np.c_[delta, np.zeros(len(ids))][ok] @ C.T @ G)
        # Regularized local displacement in the posed hand, with 7 mm spatial bandwidth.
        origin = v.min(0) - 20
        grid = (v - origin).T / 2
        dims = np.ceil(grid.max(1)).astype(int) + 12
        index = tuple(np.rint((samples - origin) / 2).astype(int).T)

        def field(y):
            a = np.zeros(dims)
            np.add.at(a, index, y)
            return ndimage.map_coordinates(
                ndimage.gaussian_filter(a, 3.5), grid, order=1
            )

        d = np.array([field(u) for u in limit(np.array(shifts), 5).T]).T / (
            field(1)[:, None] + 0.006
        )
        return limit(d, 3.4)

    def save(name, x, w, f, uv):
        transform(rest)
        write_skin(
            out / ("Wuji2_" + name + ".skn"),
            x * 0.001,
            uv,
            f,
            bones,
            w.copy(),
            hand.m,
            hand.d,
        )

    def generate():
        raw, w0, f, uv = read("knit")
        # Restore surface adjacency across split texture coordinates, retaining UV indices on export.
        _, idx, remap = np.unique(
            raw.round(3), axis=0, return_index=True, return_inverse=True
        )
        x = raw[idx]
        triangles = remap[f]
        a, b = triangles.ravel(), np.roll(triangles, 1, axis=1).ravel()
        A = sparse.csr_matrix(
            (
                np.clip(
                    (0.58 / np.linalg.norm(x[a] - x[b], axis=1)) ** 2, 0.3, 10
                ).astype(np.float32),
                (a, b),
            ),
            shape=(len(x), len(x)),
        )
        A = A.maximum(A.T)
        P = sparse.diags(1 / np.asarray(A.sum(1)).ravel()) @ A
        w = diffuse(P, w0[idx], 255)
        # A wider transition only over the thumb saddle and palm; keep nail plates rigid.
        palm = smooth((x[:, 2] + 116) / 35) * smooth((45 - x[:, 1]) / 22)
        wider = diffuse(P, w, 320)
        w += palm[:, None] * (wider - w)
        lock = smooth((w[:, 3::3].max(1) - 0.82) / 0.175)
        w = diffuse(P, w + lock[:, None] * (w0[idx] - w), 5)
        w[w < 1e-5] = 0
        w /= w.sum(1, keepdims=True)
        T = transform(touch["q_rad"][7:])
        posed, R = deform(x, w, T)
        # Keep the rigid nail rims and distal pad envelope anchored to the existing collision setup.
        guard = smooth((0.95 - w[:, 3::3].max(1)) / 0.75) * smooth((-x[:, 2] - 25) / 18)
        d = offsets(posed) * guard[:, None]
        back = np.linalg.solve(R, d[..., None]).squeeze(-1)
        # Relax the scanned ridges, retain a very shallow relief around joint folds.
        v = x + limit(back, 3.5) + 0.68 * (diffuse(P, x, 14) - x) * guard[:, None]
        # Area-weighted normals on the welded surface. Shallow cuff ribs fade at the thumb.
        u0, u1, u2 = x[triangles].transpose(1, 0, 2)
        normal = np.zeros_like(x)
        np.add.at(normal, a, np.repeat(np.cross(u1 - u0, u2 - u0), 3, axis=0))
        normal = diffuse(P, normal, 5)
        normal /= np.maximum(np.linalg.norm(normal, axis=1, keepdims=True), 1e-7)
        X, Y, Z = x.T
        cuff = smooth((Z + 90) / 32) * smooth((-Z - 24) / 20) * smooth((15 - Y) / 15)
        ribs = 0.115 * np.cos(2 * np.pi * (X - 0.13 * Z + 0.0013 * X * Z) / 2.65)
        relief = 0.45 + 0.14 * np.sin(0.43 * X + 0.06 * Z) * np.sin(0.51 * Z + 0.1 * Y)
        v += (
            diffuse(P, normal * (guard * relief)[:, None], 24)
            + normal * (guard * cuff * ribs)[:, None]
        )
        delta = v - x
        # Limit changes in neighboring displacement to prevent folds at concave webs.
        for _ in range(16):
            relative = np.linalg.norm(delta[a] - delta[b], axis=1) / np.linalg.norm(
                x[a] - x[b], axis=1
            )
            problem = relative > 0.30
            if not problem.any():
                break
            ids = np.unique(np.r_[a[problem], b[problem]])
            delta[ids] = 0.5 * (delta[ids] + P[ids] @ delta)
        v = x + delta
        save("knit", v[remap], w[remap], f, uv * 0.74)
        # Each molded dot follows the same cloth field as the support under it.
        g, _, gf, guv = read("grip")
        dis, ids = cKDTree(x).query(g, k=6)
        coeff = 1 / (0.1 + dis**2)
        coeff /= coeff.sum(1, keepdims=True)

        def transfer(a):
            return np.einsum("nk,nkj->nj", coeff, a[ids])

        save("grip", g + transfer(delta), transfer(w), gf, guv)
        tex = np.asarray(
            Image.open(io.BytesIO(data[k + "Wuji2_knit_png"])).convert("L"), float
        )
        tex = (tex - tex.mean()) / tex.std()
        tex = np.clip((1 + 0.28 * tex[:, :, None]) * [46, 50, 48], 0, 255)
        Image.fromarray(tex.astype(np.uint8)).save(out / "knit.png")
        tr = np.load(walk / "trajectory.npz")["qpos"]
        ia, ib = sparse.triu(A, 1).nonzero()

        def length(z):
            return np.linalg.norm(z[ia] - z[ib], axis=1)

        def stats(z, weights, q):
            ratio = length(deform(z, weights, transform(q))[0]) / length(z)
            return {
                "edges_over_2x": int((ratio > 2).sum()),
                "max": float(ratio.max()),
                "p999": float(np.quantile(ratio, 0.999)),
            }

        poses = {
            "touch": touch["q_rad"][7:],
            **{str(j): tr[j, 7:27] for j in range(0, len(tr), 130)},
        }
        scores = {
            n: {"old": stats(x, w0[idx], q), "new": stats(v, w, q)}
            for n, q in poses.items()
        }
        result = {
            "knit_edges": len(ia),
            "knit_vertices": len(raw),
            "grip_vertices": len(g),
            "max_edit_mm": float(np.linalg.norm(delta, axis=1).max()),
            "stretch": scores,
        }
        print(scores["touch"], scores["0"], result["max_edit_mm"])
        (out / "mesh.json").write_text(json.dumps(result, indent=2))

    def scenes():
        original = ET.parse(src / "touch.xml").getroot()
        motion = ET.parse(walk / "model.xml").getroot()
        for geom in motion.find(".//body[@name='r_mount']").iter("geom"):
            if geom.get("group") == "1":
                geom.set("rgba", "0 0 0 0")
        skins = ET.SubElement(motion, "deformable")
        for skin in original.iter("skin"):
            skins.append(copy.deepcopy(skin))
        for key, root in [("touch", original), ("walk", motion)]:
            ET.ElementTree(root).write(out / (key + "_old.xml"))
            apply_glove_mesh(root, out)
            for item in root.iter():
                if item.get("file") and Path(item.get("file")).parent == out:
                    item.set("file", Path(item.get("file")).name)
            ET.indent(root)
            ET.ElementTree(root).write(out / (key + ".xml"))

    generate()
    scenes()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "directory", type=Path, help="New output folder beside wuji2_real2sim_v3_01"
    )
    build(parser.parse_args().directory)
