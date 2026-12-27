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


ROOT = resource_root("local/essential/core/robots")
HANDS = resource_root("local/essential/core/hands")
VENDOR = resource_root("vendor/essential/core")


def encode_asset_paths(xml):
    """Keep display.xml portable across separate or shared model roots."""
    return xml.replace(f"{ROOT}/", "@ASSETS@/").replace(f"{HANDS}/", "@HANDS@/")


def resolve_asset_paths(xml):
    """Older displays used one @ASSETS@ prefix for both hands and arms."""
    xml = xml.replace("@ASSETS@/wuji-description/", "@HANDS@/wuji-description/")
    return xml.replace("@HANDS@/", f"{HANDS}/").replace("@ASSETS@/", f"{ROOT}/")
