"""Project-local runtime assets, with the shared model library as a fallback."""

import os
from pathlib import Path

PROJECT = Path(__file__).resolve().parents[1]
LOCAL = PROJECT / "local"
SHARED = PROJECT.parent / "robotic_utils"
ESSENTIAL = LOCAL / "essential"
BASELINE = LOCAL / "baseline"
CUTTING = BASELINE / "cutting_v43"
OUTPUTS = LOCAL / "research" / "experiments"


def resource_root(name):
    override = os.environ.get("ROBOTIC_UTILS")
    if override:
        return Path(override).expanduser().resolve()
    path = PROJECT / name
    return path if path.is_dir() else SHARED


ROOT = resource_root("local/essential/robots")
HANDS = resource_root("local/essential/hands")
VENDOR = resource_root("vendor/essential")
