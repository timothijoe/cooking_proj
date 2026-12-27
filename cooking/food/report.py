"""Self-contained offline summaries. Raw traces remain in report.json."""

import csv
from html import escape

STATES = {
    "force_limit": "超过力限",
    "compression_limit": "达到压缩上限",
    "incomplete": "未切透",
    "geometry_error": "几何失败",
    "error": "试验失败",
}
FIELDS = {
    "mass_kg": "质量 kg",
    "board_mu": "板面摩擦",
    "knife_mu": "刀面摩擦",
    "young_pa": "弹性模量 Pa",
    "poisson": "泊松比",
    "fracture_j_m2": "断裂能 J/m²",
    "skin_mm": "表层厚度 mm",
    "skin_factor": "表层倍率",
    "damping_ns_m2": "阻尼 N·s/m²",
    "crush_strain": "压缩极限",
}


def rows(report):
    for sample in report["results"]:
        base = dict(name=sample["name"], change=sample["change"], **sample["material"])
        if "error" in sample:
            yield dict(**base, state="error", error=sample["error"]), []
            continue
        press = sample["press"]
        for cut in sample["cuts"]:
            yield (
                dict(
                    **base,
                    press_mm=press["linear_depth_mm"],
                    press_warning=press["outside_small_indentation"]
                    or press["exceeds_crush_strain"],
                    push_n=sample["slide"]["push_n"],
                    slide_mm=sample["slide"]["travel_mm"],
                    **{k: v for k, v in cut.items() if k not in ("trace", "masses_kg")},
                ),
                cut.get("trace", []),
            )


def chart(trace, xmax, ymax):
    if not trace:
        return "—"
    points = " ".join(f"{x * 145 / xmax:.2f},{40 - y * 38 / ymax:.2f}" for x, y, _ in trace)
    return (
        f'<svg viewBox="0 0 145 42" width="145" height="42" role="img" aria-label="阻力随深度变化">'
        '<path d="M0 1V40H145" stroke="#a6bbb7" fill="none"/>'
        f'<polyline fill="none" stroke="#087469" stroke-width="1.6" points="{points}"/></svg>'
    )


def export(directory, report):
    data = list(rows(report))
    columns = list(dict.fromkeys(k for row, _ in data for k in row))
    with (directory / "summary.csv").open("w", newline="", encoding="utf-8-sig") as out:
        writer = csv.DictWriter(out, columns)
        writer.writeheader()
        writer.writerows(row for row, _ in data)
    xmax = max((t[-1][0] for _, t in data if t), default=0) or 1
    ymax = max((r.get("peak_n", 0) for r, _ in data), default=0) or 1
    html = [
        """<!doctype html><html lang="zh-CN"><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1"><title>食材试切 · V1</title>
<style>
body{margin:3vw auto;padding:0 18px;max-width:1120px;font:15px/1.6 system-ui;color:#183634}
h1{font-size:26px;margin:0} p,small{color:#426560}div{overflow:auto}
table{width:100%;border-collapse:collapse;font-variant-numeric:tabular-nums}
td,th{padding:8px;text-align:right;white-space:nowrap;border-bottom:1px solid #dae5e2}
th{background:#edf5f3}td:first-child,th:first-child{text-align:left}tr:hover{background:#f3faf8}
summary{cursor:pointer}small{display:block}strong{color:#9e4819}svg{display:block;margin-left:auto}
</style><h1>食材试切 · V1</h1><p>仿真假设，未经实测标定。每行单独取完整食材试切。展开名称可查参数。
压入深度按 0.55 N 平头压头估算，星号表示超出近似范围。滑移为锁定转动后水平推 60 ms 的结果。</p>""",
        (
            f"<p>曲线使用统一坐标，横轴为下刀深度 0–{xmax:.2f} mm，纵轴为阻力 0–{ymax:.3f} N。"
            ' <a href="summary.csv">数据表</a> · <a href="report.json">完整记录</a></p>'
        ),
        "<div><table><thead><tr>"
        + "".join(
            f"<th>{s}</th>"
            for s in [
                "食材与改动",
                "切位",
                "压入 mm",
                "滑移 mm",
                "阻力曲线",
                "峰值 N",
                "功 mJ",
                "结果",
            ]
        )
        + "</tr></thead><tbody>",
    ]
    for r, t in data:
        key = r["change"]
        name = escape(r["label"])
        if key != "baseline":
            name += f"<small>{FIELDS[key]} = {r[key]:g}</small>"
        params = "".join(f"<small>{desc}　{r[k]:g}</small>" for k, desc in FIELDS.items())
        if "push_n" in r:
            params += f"<small>推力 {r['push_n']:g} N</small>"
        html.append(f"<tr><td><details><summary>{name}</summary>{params}</details></td>")
        if not t:
            html.append(f'<td colspan="7"><strong>{escape(r["error"])}</strong></td></tr>')
            continue
        status = (
            f"{r['pieces']} 块"
            if r.get("two_parts")
            else "<strong>"
            + (STATES[r["state"]] if r["state"] != "complete" else f"{r['pieces']} 块")
            + "</strong>"
        )
        detail = escape(r.get("error", ""))
        html.append(f"""<td>{r["axis"]} {r["fraction"]:.1%}</td>
<td>{r["press_mm"]:.3f}{"*" if r["press_warning"] else ""}</td><td>{r["slide_mm"]:.4f}</td>
<td>{chart(t, xmax, ymax)}<small>{r["speed_m_s"] * 1000:g} mm/s</small></td>
<td>{r["peak_n"]:.3f}</td><td>{r["work_mj"]:.2f}</td><td>{status}<small>{detail}</small></td></tr>""")
    html.append(
        "</tbody></table></div><p>多块单列。压缩或力限触发时停止，不执行几何分割。几何失败时保留阻力曲线。</p></html>"
    )
    (directory / "index.html").write_text("".join(html), encoding="utf-8")
