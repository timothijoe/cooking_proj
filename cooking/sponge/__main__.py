"""Offline white sponge compression and paired time-step validation."""

import argparse
import json
import os
import sys
from concurrent.futures import ProcessPoolExecutor
from datetime import datetime
from pathlib import Path

from . import INTERPRETER, OUTPUT


def one(case):
    from .dynamics import PARAMETERS, run

    mode, dt, folder = case
    key = "local_motor_levels_N" if mode == "local" else "uniform_levels_kPa"
    return run(mode, folder, PARAMETERS[key], dt=dt)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    sub = p.add_subparsers(dest="action", required=True)
    replay = sub.add_parser("reproduce", help="Recompute all four reference traces")
    replay.add_argument("--jobs", type=int, default=2, choices=range(1, 5))
    for mode, unit in [("uniform", "kPa"), ("local", "motor N")]:
        single = sub.add_parser(mode)
        single.add_argument("--levels", type=float, nargs="+", help=f"Increasing loads in {unit}")
        single.add_argument("--young", type=float, help="Young modulus, Pa")
        single.add_argument("--poisson", type=float)
        single.add_argument("--mass", type=float, help="kg")
        single.add_argument("--damping", type=float, help="s")
        single.add_argument("--dt", type=float, choices=[0.0005, 0.00025])
    for parser in (replay, sub.choices["uniform"], sub.choices["local"]):
        parser.add_argument("--output", type=Path, help="New output directory")
    paired = sub.add_parser("compare", help="Compare synchronized measurements to a simulated trial")
    paired.add_argument("summary", type=Path, help="Simulation summary.json")
    paired.add_argument("measurements", type=Path, help="Measured trial CSV")
    paired.add_argument("--output", type=Path, help="New JSON file (default: stdout)")
    film = sub.add_parser("render", help="Render paired uniform and local trajectories to a new directory")
    film.add_argument("folder", type=Path)
    film.add_argument("--output", required=True, type=Path)
    args = p.parse_args()
    if args.action == "compare":
        from .compare import compare

        try:
            payload = json.dumps(compare(args.summary, args.measurements), indent=2, allow_nan=False)
            if args.output:
                with args.output.open("x") as stream:
                    stream.write(payload + "\n")
            print(payload)
        except (ValueError, OSError, TypeError, KeyError) as exc:
            p.error(str(exc))
        return
    if not __debug__:
        p.error("Do not disable assertions with -O")
    if INTERPRETER.is_file() and Path(sys.prefix).resolve() != INTERPRETER.parent.parent.resolve():
        os.execve(
            INTERPRETER, [str(INTERPRETER), "-E", "-s", "-m", "cooking.sponge", *sys.argv[1:]], os.environ
        )
    from importlib.metadata import PackageNotFoundError, version

    try:
        ready = version("mujoco") == "3.15.0" and version("numpy") == "1.26.4"
    except PackageNotFoundError:
        ready = False
    if not ready:
        p.error("Use the separate sponge_v1 environment described in tutorials/sponge.md")
    if args.action == "render":
        from .visualize import render

        render(args.folder.resolve(), args.output.resolve())
        print(args.output / "pressure.mp4")
        return
    from .dynamics import PARAMETERS as cfg
    from .dynamics import run
    from .validation import verify

    folder = (args.output or OUTPUT / datetime.now().strftime("%Y%m%d_%H%M%S_%f")).resolve()
    if folder.exists():
        p.error(f"Output exists: {folder}")
    if args.action == "reproduce":
        folder.mkdir(parents=True)
        cases = [
            (mode, cfg[key], folder / (mode + suffix))
            for key, suffix in [("dt_s", ""), ("refinement_dt_s", "_half")]
            for mode in ("uniform", "local")
        ]
        with ProcessPoolExecutor(max_workers=args.jobs) as pool:
            list(pool.map(one, cases))
        report = verify(folder)
        (folder / "validation.json").write_text(json.dumps(report, indent=2) + "\n")
        print("PASS", json.dumps(report, indent=2))
    else:
        key = "local_motor_levels_N" if args.action == "local" else "uniform_levels_kPa"
        kwargs = {
            k: v
            for k, v in vars(args).items()
            if k in ("young", "poisson", "mass", "damping", "dt") and v is not None
        }
        try:
            run(args.action, folder, args.levels or cfg[key], **kwargs)
        except ValueError as exc:
            p.error(str(exc))
    print(folder)


if __name__ == "__main__":
    main()
