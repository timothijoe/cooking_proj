"""Regression checks for the paired three-stage tests and time-step refinement."""

import hashlib
import json

import mujoco as mj
import numpy as np

from ..assets import PROJECT
from . import ASSETS


def verify(base):
    if not __debug__:
        raise RuntimeError("Validation requires Python assertions")
    report = {}
    reference = json.loads((PROJECT / "manifests/sponge_v1.json").read_text())["reference"]
    primary = mj.MjModel.from_xml_path(str(ASSETS / "sponge.xml"))
    assert primary.nflexvert == 180 and primary.nflexelem == 576 and primary.nu == 1
    for mode in ("uniform", "local"):
        both = []
        hashes = []
        for suffix in ("", "_half"):
            path = base / (mode + suffix)
            s = json.loads((path / "summary.json").read_text())
            ref = reference[mode + suffix]
            hashes.append(
                hashlib.sha256((path / "trace.csv").read_bytes()).hexdigest() == ref["trace_sha256"]
            )
            for got, expected in zip(s["states"], ref["states"], strict=True):
                assert got["phase"] == expected["phase"]
                for key in ("normal_N", "compression_mm", "command"):
                    np.testing.assert_allclose(got[key], expected[key], atol=1e-5, rtol=1e-6)
            model = mj.MjModel.from_xml_path(str(path / "model.xml"))
            d = mj.MjData(model)
            a = np.load(path / "trajectory.npz")
            assert s["warning_count"] == 0 and s["min_signed_ratio"] > 0
            assert np.allclose(s["dims_mm"], [101.05919, 70.99512, 30.49973])
            assert len(s["states"]) == 5
            for k in (0, len(a["step"]) // 2, len(a["step"]) - 1):
                d.qpos[:] = a["qpos"][k]
                mj.mj_forward(model, d)
                np.testing.assert_allclose(d.flexvert_xpos, a["xyz"][k], atol=1e-9)
            comp = np.array([r["compression_mm"] for r in s["states"]])
            assert np.all(np.diff(comp[:-1]) > 0) and abs(comp[-1]) < 0.05
            assert np.all(np.isfinite(a["xyz"]))
            assert s["states"][-2]["top_range_mm"] > (1 if mode == "local" else 0)
            for row in s["states"][1:-1]:
                if mode == "local":
                    assert abs(row["normal_N"] + row["probe_travel_mm"] * 0.024 - row["command"]) < 0.025
                else:
                    assert abs(row["normal_N"] - row["command"] * np.prod(s["dims_mm"][:2]) * 0.001) < 1e-6
            both.append(s)
        assert np.isclose(both[0]["dt"], 2 * both[1]["dt"])
        for key in ("young_pa", "poisson", "mass_kg", "damping_s"):
            assert both[0][key] == both[1][key]
        pairs = list(zip(both[0]["states"], both[1]["states"]))
        assert all(x["command"] == y["command"] for x, y in pairs)
        err = max(abs(x["compression_mm"] - y["compression_mm"]) for x, y in pairs)
        assert err < 0.01
        report[mode] = {
            "trace_sha256_matches": hashes,
            "max_step_difference_mm": err,
            "min_signed_ratio": min(s["min_signed_ratio"] for s in both),
            "max_recovery_residual_mm": max(abs(s["states"][-1]["compression_mm"]) for s in both),
        }
    return report
