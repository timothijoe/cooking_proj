"""Render normals: smooth potato skin, with independent flat cut-face normals."""

import numpy as np


def food_normals(vertices, triangles, materials):
    vertices = np.asarray(vertices)
    triangles = np.asarray(triangles)
    points = vertices[triangles]
    weighted = np.cross(points[:, 1] - points[:, 0], points[:, 2] - points[:, 0])
    flat = weighted / np.maximum(np.linalg.norm(weighted, axis=1, keepdims=True), 1e-15)
    smooth = np.zeros_like(vertices, dtype=float)
    skin = np.asarray(materials) == 0
    for corner in range(3):
        np.add.at(smooth, triangles[:, corner], weighted * skin[:, None])
    smooth /= np.maximum(np.linalg.norm(smooth, axis=1, keepdims=True), 1e-15)
    normals = smooth[triangles]
    normals[~skin] = flat[~skin, None, :]
    return normals.reshape(-1, 3)
