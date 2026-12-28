"""Measure the desktop plane from a flat 100 mm AprilTag using archived RGB frames.

Run from the project root with the same environment as tools.real2sim_tabletop:
    .venv/bin/python -m tools.real2sim_table_marker SESSION_DIRECTORY
Cam1/2 are D2 left/right. Cam5 RGB is reserved for a local corner check.
"""

import argparse
import json
from pathlib import Path

import cv2 as cv
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from tools.real2sim_tabletop import C, CAL, LOCAL, R, corners, project, rays, stereo

TAG_ID = 3
SIDE_MM = 100.0
SQUARE = np.c_[corners([SIDE_MM, SIDE_MM]), np.zeros(4)]


def read_frame(folder, i):
    path = folder / f"Cam{i+1}.jpg"
    im = cv.imread(str(path), cv.IMREAD_GRAYSCALE)
    expected = (720, 1280) if i == 4 else (1080, 1920)
    if im is None or im.shape != expected:
        raise ValueError(f"Expected full-resolution {expected[::-1]} image at {path}")
    return im


def refine(im, xy):
    return cv.cornerSubPix(im, xy.astype(np.float32), (4, 4), (-1, -1),
                           (cv.TERM_CRITERIA_EPS | cv.TERM_CRITERIA_COUNT, 50, 0.001))


def detect(im):
    dictionary = cv.aruco.getPredefinedDictionary(cv.aruco.DICT_APRILTAG_36H11)
    points, ids, _ = cv.aruco.ArucoDetector(dictionary).detectMarkers(im)
    if ids is None:
        return None
    hits = np.flatnonzero(ids.ravel() == TAG_ID)
    if len(hits) > 1:
        raise ValueError("Multiple copies of the reference marker in one frame")
    return refine(im, points[hits[0]].reshape(4, 2)) if len(hits) else None


def visible_corners(im, predicted):
    # A projection is only a search centre. Reject flat regions (e.g. arm
    # occlusion), weak edges and excessive shifts before using a measurement.
    h, w = im.shape
    strength = cv.cornerMinEigenVal(im, 5)
    found = {}
    for j, uv in enumerate(predicted):
        x, y = np.rint(uv).astype(int)
        if not (8 <= x < w-8 and 8 <= y < h-8):
            continue
        if strength[y-3:y+4, x-3:x+4].max() < .008:
            continue
        xy = refine(im, uv[None])[0]
        if np.linalg.norm(xy-uv) < 4:
            found[j] = xy
    return found


def square_pose(q):
    return SQUARE @ Rotation.from_rotvec(q[3:]).as_matrix().T + q[:3]


def measure(folder):
    images = [read_frame(folder, i) for i in (0, 1)]
    full = {i: uv for i, im in enumerate(images) if (uv := detect(im)) is not None}
    if not full:
        raise ValueError("No complete AprilTag 36h11 ID 3 in either D2 view")
    # Resolve the planar IPPE ambiguity using the other eye, never Cam5.
    i = next(iter(full))
    count, rvecs, offsets, _ = cv.solvePnPGeneric(
        SQUARE, rays(i, full[i]), np.eye(3), None, flags=cv.SOLVEPNP_IPPE_SQUARE)
    trials = []
    for k in range(count):
        mat = R[i].T @ cv.Rodrigues(rvecs[k])[0]
        ctr = C[i] + offsets[k].ravel() @ R[i]
        q = np.r_[ctr, Rotation.from_matrix(mat).as_rotvec()]
        obs = {j: dict(enumerate(uv)) for j, uv in full.items()}
        if 1-i not in obs:
            obs[1-i] = visible_corners(images[1-i], project(1-i, square_pose(q)))
        if len(obs[1-i]) < 3:
            continue

        def residual(pose):
            xyz = square_pose(pose)
            return np.concatenate([
                (project(j, xyz)[list(pts)] - np.array(list(pts.values()))).ravel()
                for j, pts in obs.items()
            ])

        fit = least_squares(residual, q)
        if fit.success:
            trials.append((np.linalg.norm(fit.fun.reshape(-1, 2), axis=1), fit.x, obs))
    if not trials:
        raise ValueError("Insufficient matching D2 corners to verify the marker plane")
    errors, q, obs = min(trials, key=lambda trial: trial[0].mean())
    xyz = square_pose(q)
    normal = Rotation.from_rotvec(q[3:]).as_matrix()[:, 2]
    heights = (C-q[:3]) @ normal
    shared = sorted(set(obs[0]) & set(obs[1]))
    pts, epi = stereo(0, *[np.array([obs[j][idx] for idx in shared]) for j in (0, 1)])
    lengths = [np.linalg.norm(pts[a]-pts[b]) for a in range(len(shared))
               for b in range(a) if (shared[a]-shared[b]) % 2]
    if (not np.isfinite(heights).all() or min(heights) <= 0 or max(errors) > 2
            or max(epi) > 2 or not np.allclose(lengths, SIDE_MM, atol=5)):
        raise ValueError("Inconsistent stereo fit. Check occlusion, camera mapping and printed size")
    check = {}
    if (folder / "Cam5.jpg").exists():
        predicted = project(4, xyz)
        detected = visible_corners(read_frame(folder, 4), predicted)
        check = {str(j): float(np.linalg.norm(pt-predicted[j])) for j, pt in detected.items()}
    return {
        "session": folder.name,
        "calibration": CAL.name + " (261225, translations assumed mm)",
        "marker": {"family": "36h11", "id": TAG_ID, "outer_black_side_mm": SIDE_MM},
        "plane": {"frame": "calibration reference, mm", "origin_mm": q[:3].tolist(),
                  "normal_toward_cameras": normal.tolist(), "corners_mm": xyz.tolist(),
                  "signed_height_mm": "dot(point_mm - origin_mm, normal_toward_cameras)"},
        "optical_center_height_mm": dict(zip([f"Cam{j+1}" for j in range(5)], heights.tolist())),
        "decoded_views": [f"Cam{j+1}" for j in full],
        "d2_observations_px": {f"Cam{j+1}": {str(n): uv.tolist() for n, uv in pts.items()}
                               for j, pts in obs.items()},
        "d2_stereo_edge_lengths_mm": np.array(lengths).tolist(),
        "d2_reprojection_rms_px": float(np.sqrt(np.mean(errors**2))),
        "cam5_local_corner_check_px": check,
        "scope": "Static rigid rig, flat paper. Cam3/4/5 heights transferred by calibration. "
                 "No robot-base registration or contact measurement.",
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("session", type=Path)
    args = parser.parse_args()
    result = measure(args.session)
    out = LOCAL / "research/experiments/real2sim_table_marker" / args.session.resolve().name
    out.mkdir(parents=True, exist_ok=True)
    (out / "plane.json").write_text(json.dumps(result, indent=2) + "\n")
    print(out, result["optical_center_height_mm"])
