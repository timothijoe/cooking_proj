"""Build a single comparison sheet and export the complete sweep table."""

import argparse
import csv
from pathlib import Path

from PIL import Image, ImageDraw

from .transfer_video import BASE, MUTED
from .visualize import label

PASS = "#58e3c6"
WARN = "#ffb867"
WHITE = "#e4edf3"


def read(root, group):
    with (root / group / "summary.csv").open() as f:
        return {r["case"]: r for r in csv.DictReader(f)}


def build(root, out):
    out.mkdir(exist_ok=True, parents=True)
    sets = {k: read(root, k) for k in ["grid", "a_target", "tip_target", "fine", "high", "low"]}
    grid = sets["grid"]
    with (out / "all.csv").open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=["group", *next(iter(grid.values()))])
        writer.writeheader()
        for key, rows in sets.items():
            writer.writerows({"group": key, **r} for r in rows.values())
    im = Image.new("RGB", (1600, 1000), BASE)
    b = ImageDraw.Draw(im)
    label(b, (40, 46), "三指抬升高度与关节活动幅度", 36, bold=True)
    label(b, (1550, 48), "Wuji 2 右手    /    护具碰撞开启    /    两轮倒手", 21, MUTED, anchor="rm")
    b.line((40, 87, 1560, 87), fill="#365268")
    label(b, (40, 124), "64 组独立指尖目标", 26, bold=True)
    label(b, (324, 125), "每格为第一轮三指 12 个关节的角度范围之和（°）", 20, MUTED)
    label(b, (1550, 125), "绿色表示通过全部检查", 20, PASS, anchor="rm")
    for i in range(4, 8):
        x = 34 + (i - 4) * 387
        b.rounded_rectangle((x, 162, x + 367, 489), radius=12, fill="#152536")
        label(b, (x + 183, 194), f"食指 {i} mm", 23, bold=True, anchor="mm")
        label(b, (x + 195, 234), "无名指目标（mm）", 16, MUTED, anchor="mm")
        for j in range(4):
            label(b, (x + 102 + j * 71, 267), str(j + 4), 17, MUTED, anchor="mm")
        label(b, (x + 34, 267), "中指", 16, MUTED, anchor="mm")
        for m in range(4, 8):
            y = 307 + (m - 4) * 48
            label(b, (x + 35, y), str(m), 18, MUTED, anchor="mm")
            for r in range(4, 8):
                rec = grid[f"{i}_{m}_{r}"]
                cx = x + 102 + (r - 4) * 71
                ok = rec["passed"] == "True"
                b.rounded_rectangle(
                    (cx - 33, y - 21, cx + 33, y + 20), radius=5, fill="#16564f" if ok else "#213549"
                )
                label(
                    b,
                    (cx, y),
                    f"{float(rec['r1_sum_joint_ranges_deg']):.1f}",
                    19,
                    PASS if ok else WHITE,
                    ok,
                    "mm",
                )
    label(
        b,
        (42, 528),
        "原验收要求每根换位指实抬超过 5 mm，且 A 点在每个 0.5 ms 采样步均不反向。所有组合均完成换位并保持支撑。",
        20,
        MUTED,
    )
    label(b, (42, 596), "候选方案与原基线", 26, bold=True)
    label(
        b, (1550, 596), "目标与实测均按食指 / 中指 / 无名指排列    ·    距离单位 mm", 19, MUTED, anchor="rm"
    )
    cols = [190, 515, 820, 1047, 1261, 1460]
    for x, title in zip(
        cols, ["指尖目标", "指尖实测抬升", "A 点上抬", "A 点回摆", "护具间隙", "角度范围之和"]
    ):
        label(b, (x, 649), title, 20, MUTED, anchor="mm")
    for j, rec in enumerate(
        [grid["8.5_8.5_8.5"], grid["7_7_7"], grid["6_7_6"], sets["fine"]["6_6.5_6"], sets["fine"]["6_6.25_6"]]
    ):
        y = 700 + j * 54
        b.rectangle(
            (38, y - 25, 1561, y + 24), fill="#143d3d" if j == 2 else "#162839" if j % 2 == 0 else "#122131"
        )
        tips = " / ".join(
            f"{float(rec['r1_' + key + '_lift_mm']):.2f}" for key in ("index", "middle", "ring")
        )
        vals = [
            rec["case"].replace("_", " / "),
            tips,
            f"{float(rec['r1_A_lift_mm']):.2f}",
            f"{float(rec['max_reverse_mm']):.4f}",
            f"{float(rec['min_gap_mm']):.2f}",
            f"{float(rec['r1_sum_joint_ranges_deg']):.1f}°",
        ]
        for x, s in zip(cols, vals):
            label(b, (x, y), s, 22, PASS if j == 2 else WHITE, j == 2, "mm")
    label(
        b,
        (42, 970),
        "抬升和角度范围取第一轮，最小间隙和最大回摆覆盖两轮。角度范围按每个关节的最大角减最小角计算。",
        17,
        MUTED,
    )
    im.save(out / "summary.png")


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("folder", type=Path)
    p.add_argument("out", type=Path)
    args = p.parse_args()
    build(args.folder, args.out)
