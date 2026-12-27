"""The main test interpreter stays on the cutting stack. Real flex checks use the isolated one."""

import csv
import json
import subprocess
import sys

import pytest

from cooking.assets import PROJECT
from cooking.sponge import ASSETS, INTERPRETER
from cooking.sponge.compare import compare
from tools.local_bundle import pinned_entries


def test_sponge_package_layers():
    def sponge_files(kind):
        return {path for _, path in pinned_entries(PROJECT, kind) if "/sponge_v1/" in path}

    sim = sponge_files("simulation_v02")
    assert {
        str((ASSETS / f).relative_to(PROJECT))
        for f in ("sponge.xml", "foam.xml", "parameters.json", "sponge.glb", "sponge_m.ply")
    } <= sim
    assert len(sponge_files("models_v02")) == 4
    assert not sponge_files("teleop_v02")
    assert sponge_files("sponge_data_v1") == (
        {p for p in sim if p.startswith("local/baseline/")} | sponge_files("research_v02")
    )


def test_comparison_uses_contact_force_and_measured_rest(tmp_path):
    # Synthetic fixture for unit testing only.
    summary = tmp_path / "summary.json"
    summary.write_text(
        json.dumps(
            {
                "mode": "local",
                "states": [
                    {"phase": "rest", "center_mm": 30, "normal_N": 0, "compression_mm": 0},
                    {
                        "phase": "hold1",
                        "center_mm": 24,
                        "normal_N": 2.25,
                        "command": 2.4,
                        "compression_mm": 6,
                    },
                    {"phase": "recovered", "center_mm": 30, "normal_N": 0, "compression_mm": 0},
                ],
            }
        )
    )
    data = tmp_path / "input.csv"
    with data.open("w", newline="") as f:
        rows = csv.writer(f)
        rows.writerow(("mode", "s", "phase", "normal_N", "center_mm"))
        for start, phase, force, height in (
            (0, "rest", 0, 31),
            (0.1, "hold1", 2.15, 26),
            (0.2, "recovered", 0, 30.9),
        ):
            for t in (0, 0.01, 0.02, 0.03, 0.04):
                rows.writerow(("local", start + t, phase, force, height if t > 0.01 else 28))
    result = compare(summary, data)
    assert result["hold_force_mae_N"] == pytest.approx(0.1)
    assert result["hold_compression_mae_mm"] == pytest.approx(1.0)
    assert result["states"][-1]["measured_compression_mm"] == pytest.approx(0.1)
    content = data.read_text()
    for invalid in (
        content.replace("local", "uniform"),
        content.replace("2.15", "nan"),
        content.replace("hold1", "load"),
        content.replace("0.01,rest", "0.0,rest"),
    ):
        data.write_text(invalid)
        with pytest.raises(ValueError):
            compare(summary, data)


@pytest.mark.skipif(not INTERPRETER.exists() or not ASSETS.is_dir(), reason="optional sponge bench")
def test_unwelded_grid_and_cli_limits(tmp_path):
    subprocess.run(
        [
            INTERPRETER,
            "-E",
            "-s",
            "-c",
            """
from cooking.sponge.dynamics import foam_element, model_xml
import xml.etree.ElementTree as ET
import mujoco as mj, numpy as np
for mode in ('uniform','local'):
    m=mj.MjModel.from_xml_string(model_xml(mode,12000,.12,.0015,.006,.0005))
    assert m.nu==(mode=='local') and (m.nflexvert,m.nflexelem)==(180,576)
    assert min(m.flex_vertbodyid)>0
    d=mj.MjData(m)
    mj.mj_step(m,d,nstep=3)
    assert not any(d.warning.number)
root=ET.fromstring('<mujoco><option integrator="discrete"/><worldbody/></mujoco>')
root.find('worldbody').append(foam_element((.44,0,.23)))
m=mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
d=mj.MjData(m)
mj.mj_forward(m,d)
assert np.isclose(d.flexvert_xpos[:,2].min()-m.flex_radius[0],.23)
assert np.isclose(m.body_mass.sum(),.006)
""",
        ],
        cwd=PROJECT,
        check=True,
    )
    out = tmp_path / "invalid"
    r = subprocess.run(
        [sys.executable, "-m", "cooking.sponge", "local", "--levels", "3", "--output", out],
        check=False,
        cwd=PROJECT,
        capture_output=True,
        text=True,
    )
    assert r.returncode != 0 and "2.8 N" in r.stderr and not out.exists()
