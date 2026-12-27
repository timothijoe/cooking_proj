"""Food physics V1: independent material probes or coupled M6Lite 750 potato slicing."""

import argparse
import csv
import json
from dataclasses import asdict, replace
from datetime import datetime
from pathlib import Path

import numpy as np

from ..assets import OUTPUTS
from ..cutting.geometry import MCut
from .bench import trial
from .catalog import CATALOG, FOODS, MESH_ROOT, instance, load_catalog, load_mesh
from .response import EDGE_WIDTH, SIDE_STRAIN


def write(path, obj):
    path.write_text(
        json.dumps(obj, ensure_ascii=False, indent=2, allow_nan=False) + "\n", encoding="utf-8"
    )


def parse(argv=None):
    p = argparse.ArgumentParser(prog="python -m cooking.food", description=__doc__)
    group = p.add_mutually_exclusive_group()
    group.add_argument("--food", choices=FOODS)
    group.add_argument("--all", action="store_true", help="Probe all nine nominal food shapes")
    group.add_argument("--arm", action="store_true", help="Use the original potato in the 750 task")
    p.add_argument("--catalog", type=Path, default=CATALOG)
    p.add_argument("--mesh-root", type=Path, help="V5 asset directory for the bench")
    p.add_argument("--set", dest="params", action="append", default=[], metavar="FIELD=VALUE")
    p.add_argument(
        "--compare",
        action="append",
        default=[],
        metavar="FIELD=VALUE",
        help="Add one independent single-field change to the baseline (repeatable)",
    )
    p.add_argument(
        "--fractions",
        type=float,
        nargs="+",
        help="Independent cuts at fractions of the bounding box",
    )
    p.add_argument(
        "--speed-mm-s", type=float, help="Prescribed downward speed in the bench (default 50)"
    )
    p.add_argument("--push-n", type=float, help="Lateral force used in the bench (default 0.55)")
    p.add_argument(
        "--limit-n", type=float, default=30, help="Stop before splitting if resistance exceeds this"
    )
    p.add_argument("--scale", type=float, nargs=3, metavar=("X", "Y", "Z"))
    p.add_argument("--seed", type=int, help="Draw a reproducible within-category variant (bench)")
    p.add_argument(
        "--cycles", type=int, choices=(1, 2, 3), help="Groups of three strokes for --arm only"
    )
    p.add_argument("--output", type=Path, help="New directory, never overwritten")
    a = p.parse_args(argv)
    if a.mesh_root and (a.arm or (not a.all and a.food in (None, "potato"))):
        p.error("--mesh-root applies only to V5 food meshes")
    a.mesh_root = a.mesh_root or MESH_ROOT
    if a.compare and (a.arm or a.all):
        p.error("--compare requires a single food on the bench")
    if a.arm and any(v is not None for v in [a.fractions, a.speed_mm_s, a.push_n, a.scale, a.seed]):
        p.error(
            "Arm mode uses fixed potato geometry and actual blade speed. Use --set for material changes."
        )
    if not a.arm and a.cycles is not None:
        p.error("--cycles requires --arm")
    if a.all and a.params:
        p.error("Use --food for single-food overrides or --catalog for batch changes")
    a.speed_mm_s = 50 if a.speed_mm_s is None else a.speed_mm_s
    a.push_n = 0.55 if a.push_n is None else a.push_n
    a.scale = a.scale or [1.0, 1.0, 1.0]
    a.fractions = a.fractions or [0.25, 0.5, 0.75]
    if not (
        0 < a.speed_mm_s <= 1000
        and 0 <= a.push_n <= 10
        and 0 < a.limit_n <= 1000
        and all(0 < f < 1 for f in a.fractions)
        and (a.seed is None or a.seed >= 0)
    ):
        p.error("Invalid speed, push, force limit, section or seed")
    try:
        profiles = load_catalog(a.catalog)
        a.instances = []
        for name in FOODS if a.all else [a.food or "potato"]:
            m = profiles[name]
            values = {}
            for pair in a.params:
                key, val = pair.split("=", 1)
                if key in values or key not in vars(m) or key == "label":
                    raise ValueError(f"Unknown or duplicate parameter: {key}")
                values[key] = float(val)
            base, scale = instance(name, replace(m, **values), a.scale, a.seed)
            a.instances.append((name, base, scale, "baseline"))
            for pair in a.compare:
                key, val = pair.split("=", 1)
                if key not in vars(base) or key == "label":
                    raise ValueError(f"Unknown parameter: {key}")
                a.instances.append((name, replace(base, **{key: float(val)}), scale, key))
    except (TypeError, ValueError, OSError, KeyError) as exc:
        p.error(str(exc))
    if a.output is None:
        a.output = OUTPUTS / datetime.now().strftime("food-%Y%m%d-%H%M%S-%f")
    return a


def run_robot(a):
    from ..cutting.run import dual, save
    from .arm import Potato750

    _, material, _, _ = a.instances[0]
    r = Potato750(material, a.limit_n)
    params = {
        "food": "potato",
        "material": asdict(material),
        "limit_n": a.limit_n,
        "edge_width_m": EDGE_WIDTH,
        "side_strain": SIDE_STRAIN,
        "calibrated": False,
    }
    try:
        scene, meshes, rows, report = dual(a.cycles or 3, robot=r)
        report.update(assembly=r.metadata(), physics=params)
        save(a.output, scene, meshes, rows, report)
    except (ValueError, RuntimeError) as exc:
        write(
            a.output / "failure.json", {"physics": params, "error": str(exc), "cuts": len(r.events)}
        )
        raise
    finally:
        with (a.output / "blade.csv").open("w", newline="") as f:
            writer = csv.writer(f)
            writer.writerow(["time_s", "cut", "depth_m", "speed_m_s", "force_n", "cut_fraction"])
            writer.writerows(r.history)


def save_potato(path, mesh, scale):
    """Export the tested flat-bottom shape with a support-plane origin in metres."""
    v = mesh.vertices * scale
    v[:, 2] -= v[:, 2].min()
    with path.open("w", encoding="ascii") as f:
        f.write(
            f"ply\nformat ascii 1.0\nelement vertex {len(v)}\nproperty double x\n"
            f"property double y\nproperty double z\nelement face {len(mesh.triangles)}\n"
            "property list uchar int vertex_indices\nend_header\n"
        )
        np.savetxt(f, v, fmt="%.15g")
        np.savetxt(f, mesh.triangles, fmt="3 %d %d %d")


def run_bench(a):
    from .report import export

    cutter = MCut()
    report = {
        "schema": 1,
        "calibrated": False,
        "seed": a.seed,
        "edge_width_m": EDGE_WIDTH,
        "side_strain": SIDE_STRAIN,
        "trace_columns": ["depth_mm", "force_n", "cut_fraction"],
        "results": [],
    }
    for name, m, scale, change in a.instances:
        try:
            mesh = load_mesh(name, a.mesh_root)
            if name == "potato" and change == "baseline":
                save_potato(a.output / "potato_m.ply", mesh, scale)
            row = trial(
                name, m, scale, mesh, cutter, a.fractions, a.speed_mm_s / 1000, a.limit_n, a.push_n
            )
        except (OSError, RuntimeError, ValueError) as exc:
            row = {
                "name": name,
                "material": asdict(m),
                "scale_xyz": scale.tolist(),
                "error": str(exc),
            }
        row["change"] = change
        report["results"].append(row)
    write(a.output / "report.json", report)
    export(a.output, report)
    errors = [r["name"] for r in report["results"] if "error" in r]
    if errors:
        raise RuntimeError(f"Probe failed for {errors}; see {a.output}/report.json")
    cuts = [c for r in report["results"] for c in r["cuts"]]
    print(
        json.dumps(
            {
                "output": str(a.output),
                "trials": len(cuts),
                "two_parts": sum(c.get("two_parts", False) for c in cuts),
                "multiple": sum(c.get("pieces", 0) > 2 for c in cuts),
                "stopped": sum(c["state"] != "complete" for c in cuts),
            },
            ensure_ascii=False,
        )
    )


def main(argv=None):
    a = parse(argv)
    a.output.mkdir(parents=True, exist_ok=False)
    if a.arm:
        run_robot(a)
    else:
        run_bench(a)


if __name__ == "__main__":
    main()
