"""Check that the timing policy cannot replace the spatial policy."""

import json
from pathlib import Path

from cooking.retime import retime, search, shortlist, speed_return

BASE = json.loads((Path(__file__).parents[1] / "manifests/cadence26.json").read_text())
REF = {
    "success": True,
    "seconds": 38.9,
    "cuts": 9,
    "mae_mm": 0.135,
    "max_error_mm": 0.375,
    "transfer_mae_mm": 0.19,
    "max_beat_error_s": 0.0,
    "interval_range_s": 0.0,
    "contact": 0.976,
    "max_reverse_mm": 0.015,
}


def test_only_time_parameters_change():
    p = retime(BASE, (68, 40, 181))
    assert p == {**BASE, "down": 68, "up": 40, "period_steps": 314}
    assert BASE["period_steps"] == 375


def test_speed_never_bypasses_support_and_cadence():
    fast = {**REF, "seconds": 33.37}
    assert speed_return(fast, REF) > speed_return(REF, REF)
    assert speed_return({**fast, "mae_mm": 0.5}, REF) < speed_return(fast, REF)
    for change in [
        {"contact": 0.85},
        {"max_reverse_mm": 0.55},
        {"cuts": 6},
        {"success": False},
        {"max_beat_error_s": 0.03},
        {"interval_range_s": 0.03},
    ]:
        trials = [{"policy": BASE, "metrics": {**fast, **change}}]
        assert not shortlist([{"trials": trials}], REF)


def test_search_reacts_to_speed_with_geometry_fixed():
    def batch(policies):
        return [{**REF, "seconds": p["period_steps"] * 0.08 + 7} for p in policies]

    history = search(BASE, REF, batch, iterations=2)
    assert history[1]["probs"] != history[0]["probs"]
    assert all(
        trial["policy"]["landing_mm"] == BASE["landing_mm"]
        for entry in history
        for trial in entry["trials"]
    )
