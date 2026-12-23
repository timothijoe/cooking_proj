"""Project-local runtime assets, with the shared model library as a fallback."""

import os
from pathlib import Path

PROJECT = Path(__file__).resolve().parents[1]
LOCAL = PROJECT / "local"
SHARED = PROJECT.parent / "robotic_utils"
OUTPUTS = LOCAL / "outputs"


def resource_root(name):
    override = os.environ.get("ROBOTIC_UTILS")
    if override:
        return Path(override).expanduser().resolve()
    path = LOCAL / name
    return path if path.is_dir() else SHARED


ROOT = resource_root("assets")
VENDOR = resource_root("vendor")
