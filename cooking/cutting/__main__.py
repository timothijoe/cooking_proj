"""Run a MuJoCo + MCUT slicing simulation, or replay a saved result."""

import argparse
from datetime import datetime
from pathlib import Path

from ..__main__ import replay
from ..assets import OUTPUTS
from .run import batch, dual, load, save


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument(
        "--batch", type=int, choices=range(1, 17), metavar="1..16", help="Fixture test, two strokes"
    )
    mode.add_argument("--cycles", type=int, choices=(1, 2, 3), help="Three cuts per regrasp")
    mode.add_argument("--replay", type=Path, help="Existing result folder")
    parser.add_argument(
        "--m6lite750",
        action="store_true",
        help="750 arms, gloved Wuji 2.2, shield and Wuji 1 cleaver grip",
    )
    parser.add_argument("--view", action="store_true")
    parser.add_argument("--video", action="store_true")
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    if args.m6lite750 and (args.batch or args.replay):
        parser.error("Use --m6lite750 only for a new dual-arm simulation")
    if args.replay and args.output:
        parser.error("Use --output only with a new simulation")
    folder = args.replay or args.output or OUTPUTS / datetime.now().strftime("cut-%Y%m%d-%H%M%S-%f")
    if not args.replay:
        folder.mkdir(parents=True, exist_ok=False)
        if args.m6lite750:
            from .setup750 import Slicer750

            r = Slicer750()
            result = dual(args.cycles or 3, robot=r)
            result[-1]["assembly"] = r.metadata()
        else:
            result = batch(args.batch) if args.batch else dual(args.cycles or 3)
        save(folder, *result)
    if args.view or args.video or args.replay:
        model, trace = load(folder)

        def configure(cam):
            if "guide" in trace["names"]:
                cam.lookat[:] = [0, 0, 0.033]
                cam.azimuth, cam.elevation, cam.distance = 122, -27, 0.29
            elif model.nu == 54:
                from .film750 import camera

                camera(cam)
            else:
                cam.lookat[:] = [0.423, -0.016, 0.305]
                cam.azimuth, cam.elevation, cam.distance = 130, -23, 0.42

        if args.video:
            out = folder / "demo.mp4"
            if out.exists():
                parser.error(f"{out} already exists")
            if model.nu == 54:
                from .film750 import render

                render(model, trace, out)
            else:
                replay(model, trace, out, configure)
        if args.view or not args.video:
            replay(model, trace, configure=configure)


if __name__ == "__main__":
    main()
