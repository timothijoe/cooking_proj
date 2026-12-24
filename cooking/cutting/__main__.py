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
    mode.add_argument("--cycles", type=int, choices=(1, 2, 3), help="Groups of three cuts (default 3)")
    mode.add_argument("--replay", type=Path, help="Existing result folder")
    parser.add_argument(
        "--m6lite750",
        action="store_true",
        help="750 arms, gloved Wuji 2.2, shield and Wuji 1 cleaver grip",
    )
    parser.add_argument(
        "--guard-guided",
        action="store_true",
        help="750 experiment: anchor the pads for three cuts before reseating",
    )
    parser.add_argument(
        "--continuous",
        action="store_true",
        help="Guard-guided 750: follow the retreat between strokes, clear only for reseating",
    )
    parser.add_argument(
        "--stride-mm",
        type=float,
        help="Left fingertip step after three strokes (12–15 mm, default 12.75)",
    )
    parser.add_argument("--view", action="store_true")
    parser.add_argument("--video", action="store_true")
    parser.add_argument(
        "--contact-view",
        action="store_true",
        help="Render contact.mp4 with synchronized profile, full and overhead views",
    )
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    if args.continuous:
        args.guard_guided = True
    if args.contact_view:
        if not (args.replay or args.guard_guided):
            parser.error("Use --contact-view with --guard-guided or its --replay folder")
        args.video = True
    if (args.m6lite750 or args.guard_guided) and (args.batch or args.replay):
        parser.error("Use --m6lite750 or --guard-guided only for a new dual-arm simulation")
    if args.stride_mm is not None and (not args.guard_guided or not 12 <= args.stride_mm <= 15):
        parser.error("--stride-mm requires --guard-guided and a value from 12 to 15")
    if args.replay and args.output:
        parser.error("Use --output only with a new simulation")
    folder = args.replay or args.output or OUTPUTS / datetime.now().strftime("cut-%Y%m%d-%H%M%S-%f")
    if not args.replay:
        folder.mkdir(parents=True, exist_ok=False)
        if args.m6lite750 or args.guard_guided:
            if args.guard_guided:
                from .guided import Guided750

                r = Guided750(args.stride_mm or 12.75, continuous=args.continuous)
            else:
                from .setup750 import Slicer750

                r = Slicer750()
            result = dual(args.cycles or 3, robot=r)
            result[-1]["assembly"] = r.metadata()
            if args.guard_guided:
                result[-1]["guide"] = r.guide_report()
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
            if args.contact_view and model.nu != 54:
                parser.error("--contact-view requires a guided 750 recording")
            out = folder / ("contact.mp4" if args.contact_view else "demo.mp4")
            if out.exists():
                parser.error(f"{out} already exists")
            if model.nu == 54:
                from .film750 import render

                render(model, trace, out, contact_view=args.contact_view)
            else:
                replay(model, trace, out, configure)
        if args.view or not args.video:
            replay(model, trace, configure=configure)


if __name__ == "__main__":
    main()
