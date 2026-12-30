"""Optional Real2Worlds2Real bridge for offline MuJoCo geometry review.

Requires real2sim/src on PYTHONPATH. Only reads a compiled scene and a
forwarded state. Camera convention is OpenCV, lengths are metres.
"""

import mujoco as mj
import numpy as np


def camera(model, data, name):
    """Calibrated MJCF camera with nonzero sensorsize and pixel intrinsics."""
    index = model.camera(name).id
    size = model.cam_resolution[index]
    sensor = model.cam_sensorsize[index]
    if min(*size, *sensor) <= 0:
        raise ValueError("Expected calibrated sensor dimensions")
    fx, fy, dx, dy = model.cam_intrinsic[index] * np.tile(size / sensor, 2)
    if min(fx, fy) <= 0:
        raise ValueError("Expected positive focal lengths")
    k = np.array([[fx, 0, size[0]/2 - dx], [0, fy, size[1]/2 - dy], [0, 0, 1]])
    pose = np.eye(4)
    pose[:3, :3] = np.diag([1, -1, -1]) @ data.cam_xmat[index].reshape(3, 3).T
    pose[:3, 3] = -pose[:3, :3] @ data.cam_xpos[index]
    return dict(pose=pose, K=k, width=int(size[0]), height=int(size[1]))


def landmark_errors(views, points, observed):
    """Per-camera, per-feature signed pixel residuals, in points insertion order."""
    from real2sim_harness.landmark_fit import score_landmarks

    pixels = np.asarray(observed, float)
    if pixels.shape != (len(views), len(points), 2) or not np.isfinite(pixels).all():
        raise ValueError("Need finite pairs for each view and landmark")
    features = [dict(name=name, points=[p]) for name, p in points.items()]
    rows = [dict(view=i, feature=name, pixel=pixels[i, j], covariance_px2=np.eye(2))
            for i in range(len(views)) for j, name in enumerate(points)]
    result = score_landmarks(features, rows, views)
    return np.array([r["residual_px"] for r in result["observations"]]).reshape(pixels.shape)


def world_mesh(model, data, i):
    """Return mesh vertices and triangle indices in MuJoCo's compiled ordering."""
    if model.geom_type[i] != mj.mjtGeom.mjGEOM_MESH:
        raise ValueError(f"Expected mesh for geom {i}")
    j = model.geom_dataid[i]
    a, b = model.mesh_vertadr[j], model.mesh_faceadr[j]
    vertices = model.mesh_vert[a:a + model.mesh_vertnum[j]]
    faces = model.mesh_face[b:b + model.mesh_facenum[j]]
    return vertices @ data.geom_xmat[i].reshape(3, 3).T + data.geom_xpos[i], faces


def sample_triangles(triangles, spacing):
    """Sample triangle interiors by halving the longest edge until bounded."""
    if not np.isfinite(spacing) or spacing <= 0:
        raise ValueError("Positive spacing required")
    samples = []
    while len(triangles):
        lengths = np.linalg.norm(triangles - np.roll(triangles, -1, axis=1), axis=2)
        done = lengths.max(axis=1) <= spacing
        if done.any():
            samples.append(triangles[done].reshape(-1, 3))
        ids = lengths[~done].argmax(axis=1)
        tri = triangles[~done][np.arange(len(ids))[:, None], (ids[:, None] + np.arange(3)) % 3]
        a, b, c = tri.transpose(1, 0, 2)
        mid = (a + b) / 2
        triangles = np.concatenate([np.stack([a, mid, c], axis=1), np.stack([mid, b, c], axis=1)])
    return np.unique(np.vstack(samples), axis=0)


def inspect_grip(model, data, spacing_mm=0.5):
    """Tool surface against left hand collision hulls, even for a welded visual tool."""
    from calibrated_scene_reconstruction.assets.hand_collision import Penetration

    hulls, tools, transforms = [], {}, {}
    for i in range(model.ngeom):
        body = model.body(model.geom_bodyid[i]).name
        if body == "tool_visual":
            vertices, faces = world_mesh(model, data, i)
            tools[model.geom(i).name] = vertices[faces]
        elif body.startswith("left_") and (model.geom_contype[i] or model.geom_conaffinity[i]):
            vertices, _ = world_mesh(model, data, i)
            link = data.body(body)
            transforms[body] = np.r_[link.xpos, np.roll(link.xquat, -1)]
            hulls.append(dict(link=body, V=(vertices - link.xpos) @ link.xmat.reshape(3, 3)))
    if not tools or not hulls:
        raise ValueError("Missing tool or hand meshes")
    checker = Penetration(hulls)
    results = {}
    for name, triangles in tools.items():
        points = sample_triangles(triangles, spacing_mm / 1000)
        screen = checker.check(points, list(transforms.values()), list(transforms), 0.)
        results[name] = dict(samples=len(points),
                             depth_mm={k: 1000*v for k, v in screen["by_link_m"].items() if v > 0})
    return dict(spacing_mm=spacing_mm, hulls=len(hulls), parts=results,
                maximum_mm=max((v for row in results.values() for v in row["depth_mm"].values()), default=0.))


def main():
    """Audit a static workcell keyframe without stepping or opening a viewer."""
    import argparse
    import json

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scene")
    parser.add_argument("--spacing-mm", type=float, default=0.5)
    args = parser.parse_args()
    model = mj.MjModel.from_xml_path(args.scene)
    if not model.nkey:
        parser.error("Expected keyframe 0 for the fitted pose")
    data = mj.MjData(model)
    mj.mj_resetDataKeyframe(model, data, 0)
    mj.mj_forward(model, data)
    print(json.dumps(inspect_grip(model, data, args.spacing_mm), indent=2))


if __name__ == "__main__":
    main()
