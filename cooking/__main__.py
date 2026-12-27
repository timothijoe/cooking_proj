"""Run one simulated regrasp. Optional playback uses separate MuJoCo data."""

import argparse
import json
import subprocess
import time
from datetime import datetime
from pathlib import Path

import mujoco as mj

from .assets import OUTPUTS
from .metrics import record
from .regrasp import Regrasp
from .robot import Robot


def camera(cam):
    cam.lookat[:] = [0.433, 0.004, 0.310]
    cam.azimuth, cam.elevation, cam.distance = 151, -16, 0.34


def replay(model, trace, video=None, configure=camera):
    state = mj.MjData(model)

    def frame(i):
        state.qpos[:] = trace["qpos"][i]
        state.qvel[:] = trace["qvel"][i]
        state.time = trace["time_s"][i]
        if model.nmocap:
            state.mocap_pos[:] = trace["poses"][i, :, :3]
            state.mocap_quat[:] = trace["poses"][i, :, 3:]
        mj.mj_forward(model, state)

    if video:
        cmd = [
            "ffmpeg",
            "-loglevel",
            "error",
            "-f",
            "rawvideo",
            "-pixel_format",
            "rgb24",
            "-video_size",
            "1280x720",
            "-framerate",
            "25",
            "-i",
            "-",
            "-vcodec",
            "libx264",
            "-crf",
            "17",
            "-pix_fmt",
            "yuv420p",
            "-movflags",
            "+faststart",
            str(video),
        ]
        cam = mj.MjvCamera()
        configure(cam)
        with (
            mj.Renderer(model, height=720, width=1280) as renderer,
            subprocess.Popen(cmd, stdin=subprocess.PIPE) as ff,
        ):
            for i in range(0, len(trace["qpos"]), 4):
                frame(i)
                renderer.update_scene(state, camera=cam)
                ff.stdin.write(renderer.render().tobytes())
        if ff.returncode:
            raise RuntimeError("Video encoding failed")
    else:
        from mujoco import viewer

        frame(0)
        with viewer.launch_passive(model, state, show_left_ui=False, show_right_ui=False) as window:
            configure(window.cam)
            start = time.monotonic()
            while window.is_running():
                i = int((time.monotonic() - start) * 100) % len(trace["qpos"])
                with window.lock():
                    frame(i)
                window.sync()
                time.sleep(0.01)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--height-mm", type=float, default=52)
    parser.add_argument("--segments", type=int, choices=[1, 3], default=1)
    parser.add_argument("--dual", action="store_true", help="Include parked right arm")
    parser.add_argument(
        "--output", type=Path, default=OUTPUTS / datetime.now().strftime("run-%Y%m%d-%H%M%S-%f")
    )
    parser.add_argument("--view", action="store_true", help="Loop the recorded motion")
    parser.add_argument("--video", action="store_true", help="Render an MP4 with ffmpeg")
    args = parser.parse_args()
    robot = Robot(dual=args.dual, height=args.height_mm / 1000)
    task = Regrasp(robot, segments=args.segments)
    trace, report = record(task, args.output)
    print(args.output, json.dumps(report, indent=2))
    if not report["success"]:
        raise SystemExit(1)
    if args.video:
        replay(robot.m, trace, args.output / "demo.mp4")
    if args.view:
        replay(robot.m, trace)


if __name__ == "__main__":
    main()
