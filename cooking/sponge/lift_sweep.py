"""Offline two-round fingertip lift sweep. Keep the original acceptance report intact."""

import argparse
import itertools
import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

from .transfer import run


def name(values):
    return "_".join(f"{v:g}" for v in values)


def simulate(job):
    root, values, offset = job
    folder = root / name(values)
    try:
        run(folder, offset * 0.001, profile="endpoint", guard=True, lift_mm=values)
    except RuntimeError as exc:
        # Low lifts deliberately challenge the standard >5 mm requirement.
        if not str(exc).startswith("Offline evaluation failed") or not (folder / "report.json").exists():
            (folder / "failure.txt").write_text(str(exc) + "\n")
            print("FAILED", folder, exc, flush=True)
            return False
    r = json.loads((folder / "report.json").read_text())
    print(
        folder.name,
        r["passed"],
        round(r["endpoint"]["max_reverse_mm"], 5),
        round(r["index_min_gap_mm"], 3),
        flush=True,
    )
    return True


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("out", type=Path)
    p.add_argument("--jobs", type=int, default=8)
    p.add_argument("--case", nargs=3, type=float, action="append")
    p.add_argument("--offset-mm", type=float, default=0.0)
    args = p.parse_args()
    args.out.mkdir(parents=True, exist_ok=False)
    values = args.case or [
        (8.5,) * 3,
        *[(i,) * 3 for i in range(4, 8)],
        *[v for v in itertools.product(range(4, 8), repeat=3) if len(set(v)) > 1],
    ]
    if len({name(v) for v in values}) != len(values):
        p.error("Duplicate lift combination")
    with ProcessPoolExecutor(max_workers=args.jobs) as pool:
        ok = list(pool.map(simulate, [(args.out, v, args.offset_mm) for v in values]))
    if not all(ok):
        raise SystemExit("Incomplete simulation, check failure.txt")
