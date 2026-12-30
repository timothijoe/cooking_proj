"""Time-match each stereo frame with live observations in a local MuJoCo model."""
import argparse
import collections
from contextlib import ExitStack
from datetime import datetime
import json
import os
from pathlib import Path
import subprocess
import select
import sys
import threading
import time

import cv2 as cv
import mujoco as mj
import numpy as np

from cooking.assets import OUTPUTS, PROJECT
from cooking.real.resources import require_hardware
from cooking.sim2real.feedback import JointMirror


def record(args):
    require_hardware()
    if args.rt_stdin:
        if not select.select([sys.stdin], [], [], 120)[0]:
            raise RuntimeError("No incoming SDK RT stream")
    args.output.mkdir(parents=True, exist_ok=False)
    model = mj.MjModel.from_xml_path(str(args.scene))
    data = mj.MjData(model)
    mj.mj_resetDataKeyframe(model, data, 0)
    mirror = JointMirror(model, pair_arms=args.rt_stdin)
    if sorted(sum(mirror.indices.values(), [])) != list(range(54)) or any(
            int(model.joint(i).qposadr[0]) != i for i in range(54)):
        raise ValueError("The recording format expects the 54 arm/hand joints first")
    cv.setNumThreads(2)
    counts = collections.Counter()
    times, states, camera_names = [], [], ("D2", "D1")
    observer = ["bash", "-c", 'source tools/real/env_ros.sh && exec /usr/bin/python3 -m tools.real.observe_750 "$@"',
                "observe", "--seconds", str(args.seconds + 3)]
    for topic in args.arm_topic or ["/tj/info/sdk_feedback"]:
        observer.extend(["--arm-topic", topic])
    if args.left_sn:
        observer.extend(["--left-sn", args.left_sn])
    if args.rt_stdin:
        observer.append("--rt-stdin")
    env = dict(os.environ, PYTHONPATH=str(PROJECT), ROS_DOMAIN_ID=str(args.domain),
               ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST")
    with ExitStack() as stack:
        cameras = {}
        for name in camera_names:
            path = f"/dev/v4l/by-id/usb-KINGSEN_KS4A418-{name}-video-index0"
            cam = cv.VideoCapture(path, cv.CAP_V4L2)
            stack.callback(cam.release)
            if not cam.isOpened():
                raise RuntimeError(f"Cannot read {name}")
            cam.set(cv.CAP_PROP_FOURCC, cv.VideoWriter_fourcc(*"MJPG"))
            cam.set(cv.CAP_PROP_FRAME_WIDTH, 3840)
            cam.set(cv.CAP_PROP_FRAME_HEIGHT, 1080)
            cam.set(cv.CAP_PROP_BUFFERSIZE, 1)
            cameras[name] = cam
        for _ in range(9):
            for cam in cameras.values():
                if not cam.grab():
                    raise RuntimeError("No camera frames")
        proc = stack.enter_context(subprocess.Popen(observer, cwd=PROJECT, env=env, stdout=subprocess.PIPE))

        def listen():
            with (args.output / "feedback.jsonl").open("wb") as f:
                for line in proc.stdout:
                    try:
                        row = json.loads(line)
                        if mirror.accept(*row):
                            counts[row[0]] += 1
                            f.write(line)
                    except (ValueError, KeyError, TypeError):
                        counts["rejected"] += 1

        reader = threading.Thread(target=listen)
        reader.start()
        try:
            until = time.monotonic() + 2
            while time.monotonic() < until and (counts["B"] < 6 or counts["right"] < 20 or
                                                 (args.rt_stdin and counts["A"] < 6)):
                if proc.poll() is not None:
                    raise RuntimeError("Observer unavailable")
                time.sleep(.02)
            if not sum(counts[k] for k in mirror.indices):
                raise RuntimeError("No fresh joint measurements")
            for _ in range(5):
                for cam in cameras.values():
                    cam.grab()
            deadline = time.monotonic() + args.seconds
            while time.monotonic() < deadline and proc.poll() is None:
                stamps = {}
                for dev, cam in cameras.items():
                    if not cam.grab():
                        raise RuntimeError("Camera lost")
                    stamps[dev] = time.time_ns()
                pair = []
                frame = {}
                for dev, cam in cameras.items():
                    ok, pic = cam.retrieve()
                    if not ok or pic.shape != (1080,3840,3):
                        raise RuntimeError("Wrong camera format")
                    # Use only feedback at or before this host capture time.
                    used = mirror.apply(model, data, stamps[dev])
                    frame[dev] = dict(ns=stamps[dev], used=used, applied_ns=time.time_ns())
                    pair.append(data.qpos[:54].copy())
                    if not cv.imwrite(str(args.output / f"{dev}_{len(times):03d}.jpg"), pic,
                                      [cv.IMWRITE_JPEG_QUALITY, 96]):
                        raise OSError("Image save failed")
                times.append(frame)
                states.append(pair)
        finally:
            reader.join(timeout=args.seconds + 4)
            if reader.is_alive():
                raise RuntimeError("Observer did not finish")
        if proc.wait() or not times or not any(s["used"] for frame in times for s in frame.values()):
            raise RuntimeError("Observation incomplete")
    np.savez_compressed(args.output / "live.npz", rad=states, devices=camera_names,
                        names=[model.joint(i).name for i in range(54)])
    report = dict(scene=str(args.scene.resolve()), sdk="00040800", domain=args.domain, counts=dict(counts),
                  rt_stdin=args.rt_stdin,
                  bindings=mirror.indices, times=times, max_age_ms=mirror.max_age / 1e6)
    (args.output / "capture.json").write_text(json.dumps(report, indent=2))
    print(args.output, len(times), counts, times[0], times[-1], flush=True)


if __name__ == "__main__":
    base = OUTPUTS / "wuji2_vendor_750_01"
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--seconds", type=float, default=6)
    cli.add_argument("--domain", type=int, default=116)
    cli.add_argument("--arm-topic", action="append", help="750 SDK feedback topic, repeat for separate A/B streams")
    cli.add_argument("--left-sn")
    cli.add_argument("--rt-stdin", action="store_true", help="Pair inbound SDK 750 RT frames with existing ROS B feedback")
    cli.add_argument("--scene", type=Path, default=base / "r2w_grip/model/optimized.xml")
    cli.add_argument("--output", type=Path, default=base / datetime.now().strftime("mirror_%Y%m%d_%H%M%S"))
    args = cli.parse_args()
    if not 0 < args.seconds <= 300:
        cli.error("Require 0 < seconds <= 300")
    record(args)
