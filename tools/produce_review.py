"""Recompute 2026-12-31 hand tracking and support metrics from archived data only."""
import argparse
import csv
import hashlib
import json
import math
import os
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
RAW = ROOT / "local/research/recordings/omi_right"
REF = ROOT / "docs/agent/simulation/chronicles/orange-v5b"
OUT = ROOT / "results"
FINGERS = ("index", "middle", "ring")
# Session, preset timestamp, height timestamp, exchange timestamp, completed cycles
RUNS = (
    ("A", "1798703879465212733", None, "1798703888203396465", [6]),
    ("B", "1798706290101278606", None, "1798706297443393910", [1, 2]),
    ("O", "1798704373700665772", "1798704381743373511", "1798704406803388059", [7, 8, 9]),
    ("P", "1798706994015860271", "1798706999243442106", "1798707015843375679", list(range(3, 11))),
)


def verify():
    manifest = ROOT / "SHA256SUMS"
    lines = manifest.read_text(encoding="utf-8").splitlines()
    for line in lines:
        expected, name = line.split("  ", 1)
        with (ROOT / name).open("rb") as f:
            if hashlib.file_digest(f, "sha256").hexdigest() != expected:
                raise ValueError(f"Checksum mismatch: {name}")
    print("Verified files:", len(lines))


def table(name, header, rows, check=False):
    with (OUT / name).open("w", newline="", encoding="utf-8") as stream:
        w = csv.writer(stream, lineterminator="\n")
        w.writerow(header.split())
        w.writerows(rows)
    if check:
        def read(folder):
            with (folder / name).open(encoding="utf-8") as src:
                return list(csv.reader(src))
        a, b = read(REF), read(OUT)
        for i, (first, second) in enumerate(zip(a, b, strict=True), 1):
            for j, (x, y) in enumerate(zip(first, second, strict=True), 1):
                if x != y and not math.isclose(float(x), float(y), abs_tol=0.00001):
                    raise ValueError(f"{name} row {i}, column {j}: {x} != {y}")
    print(name, len(rows), "rows", "MATCH" if check else "")


def replay():
    import numpy as np
    from cooking.real.hand_clearance import pad_heights

    def read(name):
        return json.loads((RAW / (name + ".json")).read_text(encoding="utf-8"))

    def field(rows, name):
        return np.asarray([r[name] for r in rows])

    support, audit, stats, overall, descent = {}, [], [], [], []
    for name, preset_id, height_id, step_id, cycles in RUNS:
        mode = "air" if name == "A" else "fruit"
        trial = "mandarin" if name == "O" else "potato"
        a = read(f"orange_{mode}_{preset_id}.preset")
        goal = np.asarray(a[-1]["target_rad"])
        steps = read(f"control_orange_{mode}_x_{step_id}")
        if sorted(set(r["cycle"] for r in steps)) != cycles:
            raise ValueError("Unexpected cycle list for " + name)
        groups = []
        if height_id:
            groups.extend([("preset", a), ("height", read(f"control_manual70_{height_id}"))])
        groups.extend((k, [r for r in steps if r["cycle"] == k]) for k in cycles)
        errors, distances = [], []
        for stage, rows in groups:
            moving = isinstance(stage, int)
            q = field(rows, "actual_rad" if stage == "preset" else "hand_rad")
            if moving:
                sent = field(rows, "hand_target_rad")
                np.testing.assert_allclose(sent[-1], goal, atol=1e-7)
                target = np.vstack([goal, sent[:-1]])  # read before sending
            elif stage == "height":
                target = np.tile(goal, (len(rows), 1))
            else:
                target = field(rows, "target_rad")
            if not np.isfinite([q, target]).all():
                raise ValueError("Invalid joint data")
            err = np.abs(np.degrees(q - target))[:, 4:16].reshape(-1, 3, 4)
            if height_id:
                ang = np.degrees(q[:, 4:16]).reshape(-1, 3, 4)
                margin = np.minimum(ang - [-60, -40, -60, -60], [90, 40, 120, 90] - ang)
                for j, digit in enumerate(FINGERS):
                    e, m = err[:, j], margin[:, j]
                    audit.append([trial, f"X{stage}" if moving else stage, len(q), digit,
                                  round(e.max(), 5), f"S{1+e.argmax()%4}", round(m.min(), 5),
                                  f"S{1+m.argmin()%4}", round(e[-1].max(), 5)])
            if stage == "preset":
                continue
            pose = field(rows, "tcp_pose")
            dz = np.array([pad_heights(v, p) - pad_heights(g, p)
                           for v, g, p in zip(q, target, pose, strict=True)])
            if stage == "height":
                diff = np.median(dz[-20:], 0) - np.median(dz[:100], 0)
                descent.append([trial, len(q), rows[0]["height_mm"], rows[-1]["height_mm"], *diff])
                continue
            errors.append(err)
            half, w = field(rows, "half"), field(rows, "wrist_mm")
            distances.append(w[-1])
            for j, digit in enumerate(FINGERS):
                h = 2 if j == 0 else 1
                mask = (half == h) & (w > (h-1)*2.5+.25) & (w < h*2.5-.25)
                if not mask.any():
                    raise ValueError("Empty support window")
                med = np.median(dz[mask, j])
                support[name, stage, j] = med
                e = err[:, j]
                stats.append([name, stage, len(q), w[-1], np.ptp(pose[:, 1, 3]), digit, e.mean(),
                              np.sqrt((e**2).mean()), e.max(), f"S{1+e.argmax()%4}", e[-1].max(),
                              mask.sum(), med])
        for j, digit in enumerate(FINGERS):
            e = np.concatenate(errors)[:, j]
            overall.append([name, digit, len(cycles), len(e), sum(distances), e.mean(),
                            np.sqrt((e**2).mean()), e.max(), max(x[-1, j].max() for x in errors)])
    for row in stats:
        j = FINGERS.index(row[5])
        val = row[-1]
        row.extend([val-support["A", 6, j], val-(support["B", 1, j]+support["B", 2, j])/2])
        row[:] = [round(float(x), 6) if isinstance(x, np.floating) else x for x in row]
    table("real-1650.csv", "condition cycle frames retreat_mm wrist_y_pp_mm finger mae_deg rms_deg "
          "peak_abs_deg peak_joint end_max_abs_deg support_frames support_median_mm "
          "support_minus_air6_mm support_minus_air12_mm", stats, True)
    table("angle-audit-1650.csv", "trial stage frames finger max_abs_error_deg peak_joint "
          "angular_margin_deg nearest_joint max_abs_end_error_deg", audit, True)
    table("overall.csv", "condition finger rounds frames retreat_mm mae_deg rms_deg peak_deg end_peak_deg", overall)
    table("descent.csv", "trial frames first_mm last_mm index_shift_mm middle_shift_mm ring_shift_mm", descent)


if __name__ == "__main__":
    os.environ.pop("COOKING_OMI_HARDWARE", None)
    os.environ["OPENBLAS_NUM_THREADS"] = "1"
    sys.path.insert(0, str(ROOT))
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--verify", action="store_true", help="Check archive files with Python 3.12 only")
    args = parser.parse_args()
    if args.verify or (ROOT / "SHA256SUMS").exists():
        verify()
    if not args.verify:
        OUT.mkdir(exist_ok=True)
        replay()
