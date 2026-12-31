"""Pixel displacement for the three fixed camera views recorded on 2026-12-31."""
import argparse
import csv
from pathlib import Path

import cv2 as cv
import numpy as np

ROOT = Path(__file__).resolve().parents[1]


def displacement(src, stamp):
    cap = cv.VideoCapture(str(src / f"飞书20261231-{stamp}.qt"))
    count, ref, markers = {
        "160918": (289, 0, [[296, 467]]),
        "162235": (181, 5, [[345, 463], [327, 380], [272, 380], [282, 399]]),
        "165235": (446, 0, [[262, 538], [291, 471], [246, 494]]),
    }[stamp]
    frames, centers = [], []
    while True:
        ok, image = cap.read()
        if not ok:
            break
        if image.shape[:2] == (540, 960):
            image = cv.rotate(image, cv.ROTATE_90_CLOCKWISE)
        if image.shape[:2] != (960, 540):
            raise ValueError("Expected original portrait clip")
        frames.append(cv.cvtColor(image, cv.COLOR_BGR2GRAY))
        if stamp == "160918":
            hue, sat, val = cv.split(cv.cvtColor(image, cv.COLOR_BGR2HSV))
            mask = (sat > 155) & (hue > 5) & (hue < 35) & (val > 90)
            mask[:330] = mask[490:] = False
            stats = cv.connectedComponentsWithStats(mask.astype("uint8"))[2][1:]
            _, y, _, height, _ = stats[stats[:, 4].argmax()]
            yy, xx = np.where(mask[y+28:y+65, 160:380])
            left = np.median([xx[yy == i].min() for i in np.unique(yy)])
            right = np.median([xx[yy == i].max() for i in np.unique(yy)])
            centers.append([(left + right) / 2 + 160, y + height])
    cap.release()
    if len(frames) != count:
        raise ValueError(f"{stamp}: decoded {len(frames)} of {count} frames")
    size = 21 if stamp == "165235" else 17
    locations = []
    for im in frames:
        p, status, _ = cv.calcOpticalFlowPyrLK(
            frames[ref], im, np.float32(markers), None, winSize=(size, size),
            maxLevel=3 if stamp == "160918" else 4)
        if not status.all():
            raise ValueError(f"{stamp}: lost reference feature")
        locations.append(p)
    tracks = np.asarray(locations)
    food = np.asarray(centers) if centers else tracks[:, 1:].mean(axis=1)
    relative = food - tracks[:, 0]
    return relative - np.median(relative[:15], axis=0)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--videos", type=Path, default=ROOT / "videos")
    args = parser.parse_args()
    cv.setNumThreads(1)
    out = ROOT / "results"
    out.mkdir(exist_ok=True)
    with (out / "video.csv").open("w", encoding="utf-8", newline="") as stream:
        writer = csv.writer(stream, lineterminator="\n")
        writer.writerow(["clip", "frame", "relative_dx_px", "relative_dy_px"])
        for clip in ("160918", "162235", "165235"):
            series = displacement(args.videos, clip)
            writer.writerows([clip, i, *v] for i, v in enumerate(series))
            print(clip, len(series), "frames, end minus start (px)", np.median(series[-15:], 0).round(2))
